"""URDF kinematic tree + visual meshes (no ROS node, no Qt).

Used to draw the robot with its real URDF shape: link poses come from the joint values (mimic joints resolved), the
shape comes from the <visual> meshes (COLLADA .dae / binary .stl) referenced by package:// URIs.
"""
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROTATING = ('revolute', 'continuous')


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def rotation_rpy(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def rotation_axis(axis, angle):
    """Rodrigues' formula."""
    x, y, z = axis / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def homogeneous(rotation=None, position=None):
    t = np.eye(4)
    if rotation is not None:
        t[:3, :3] = rotation
    if position is not None:
        t[:3, 3] = position
    return t


@dataclass
class Visual:
    link: str
    origin: np.ndarray      # 4x4, visual frame in the link frame
    filename: str
    scale: np.ndarray       # (3,)
    rgba: tuple             # URDF material colour or None


class UrdfRobot:
    def __init__(self, urdf_xml):
        robot = ET.fromstring(urdf_xml)
        self.joints = {}
        self.visuals = []
        for joint in robot.findall('joint'):
            origin = joint.find('origin')
            axis = joint.find('axis')
            mimic = joint.find('mimic')
            limit = joint.find('limit')
            info = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'child': joint.find('child').get('link'),
                'origin': homogeneous(
                    rotation_rpy(*_floats(origin.get('rpy') if origin is not None else None, [0, 0, 0])),
                    _floats(origin.get('xyz') if origin is not None else None, [0, 0, 0])),
                'axis': _floats(axis.get('xyz') if axis is not None else None, [1, 0, 0]),
                'mimic': None if mimic is None else (
                    mimic.get('joint'), float(mimic.get('multiplier', 1.0)), float(mimic.get('offset', 0.0))),
                'limit': None if limit is None or limit.get('lower') is None else (
                    float(limit.get('lower')), float(limit.get('upper'))),
            }
            self.joints[info['name']] = info

        children = {}
        self._child_joint = {}
        for info in self.joints.values():
            children.setdefault(info['parent'], []).append(info)
            self._child_joint[info['child']] = info
        link_names = [link.get('name') for link in robot.findall('link')]
        roots = [name for name in link_names if name not in self._child_joint]
        self.root = roots[0] if roots else None
        # Joints in parent-before-child order, so poses can be accumulated in a single pass.
        self._order = []
        queue = [self.root]
        while queue:
            for info in children.get(queue.pop(0), []):
                self._order.append(info)
                queue.append(info['child'])
        self.links = [self.root] + [info['child'] for info in self._order] if self.root else []

        for link in robot.findall('link'):
            for visual in link.findall('visual'):
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    continue
                origin = visual.find('origin')
                material = visual.find('material/color')
                self.visuals.append(Visual(
                    link=link.get('name'),
                    origin=homogeneous(
                        rotation_rpy(*_floats(origin.get('rpy') if origin is not None else None, [0, 0, 0])),
                        _floats(origin.get('xyz') if origin is not None else None, [0, 0, 0])),
                    filename=mesh.get('filename'),
                    scale=_floats(mesh.get('scale'), [1, 1, 1]),
                    rgba=None if material is None else tuple(float(v) for v in material.get('rgba').split())))

    def limits(self):
        """{joint name: (lower, upper)} for the joints that declare limits (radians / metres)."""
        return {name: info['limit'] for name, info in self.joints.items() if info['limit'] is not None}

    def has_link(self, name):
        return name in self.links

    def parent_link(self, name):
        joint = self._child_joint.get(name)
        return None if joint is None else joint['parent']

    def table_z(self, base_frame):
        """Height of the table in `base_frame` [mm]: the parent link of the base (magician_root_link) sits on it."""
        parent = self.parent_link(base_frame)
        if parent is None or not self.has_link(base_frame):
            return None
        return float(self.link_poses({}, relative_to=base_frame)[parent][2, 3] * 1000.0)

    def descendants(self, link):
        """`link` and every link below it in the tree."""
        found, queue = [], [link]
        while queue:
            current = queue.pop(0)
            found.append(current)
            queue.extend(info['child'] for info in self._order if info['parent'] == current)
        return found

    def _position(self, name, positions):
        joint = self.joints[name]
        if joint['mimic'] is not None:
            master, multiplier, offset = joint['mimic']
            return multiplier * self._position(master, positions) + offset
        return positions.get(name, 0.0)

    def link_poses(self, positions, relative_to=None):
        """{link: 4x4 pose} in metres, expressed in `relative_to` (default: the URDF root link)."""
        poses = {self.root: np.eye(4)}
        for info in self._order:
            t = poses[info['parent']] @ info['origin']
            if info['type'] in ROTATING:
                t = t @ homogeneous(rotation=rotation_axis(info['axis'], self._position(info['name'], positions)))
            elif info['type'] == 'prismatic':
                axis = info['axis'] / np.linalg.norm(info['axis'])
                t = t @ homogeneous(position=axis * self._position(info['name'], positions))
            poses[info['child']] = t
        if relative_to is not None:
            inverse = np.linalg.inv(poses[relative_to])
            poses = {link: inverse @ pose for link, pose in poses.items()}
        return poses


# ----------------------------------------------------------------------------------------------------------------
# Mesh loading
# ----------------------------------------------------------------------------------------------------------------

DEFAULT_RGB = np.array([0.62, 0.64, 0.68])


def resolve_uri(uri):
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        package, relative = uri[len('package://'):].split('/', 1)
        return Path(get_package_share_directory(package)) / relative
    if uri.startswith('file://'):
        return Path(uri[len('file://'):])
    return Path(uri)


def _flat_normals(vertices):
    triangles = vertices.reshape(-1, 3, 3)
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normal, axis=1, keepdims=True)
    normal = normal / np.where(length > 0, length, 1.0)
    return np.repeat(normal, 3, axis=0)


def _node_matrix(node):
    m = np.eye(4)
    for child in node:
        tag = child.tag.split('}')[-1]
        if tag == 'matrix':
            m = m @ np.array([float(v) for v in child.text.split()]).reshape(4, 4)
        elif tag == 'translate':
            m = m @ homogeneous(position=[float(v) for v in child.text.split()])
        elif tag == 'scale':
            m = m @ np.diag([float(v) for v in child.text.split()] + [1.0])
        elif tag == 'rotate':
            x, y, z, deg = (float(v) for v in child.text.split())
            m = m @ homogeneous(rotation=rotation_axis(np.array([x, y, z]), np.radians(deg)))
    return m


def _transform_points(m, points):
    return points @ m[:3, :3].T + m[:3, 3]


def _transform_normals(m, normals):
    out = normals @ np.linalg.inv(m[:3, :3])      # = (inverse-transpose applied to column vectors)
    length = np.linalg.norm(out, axis=1, keepdims=True)
    return out / np.where(length > 0, length, 1.0)


def _parse_geometry(geometry):
    """[(material symbol, positions (3T,3), normals (3T,3) or None)] for one <geometry>."""
    mesh = geometry.find('{*}mesh')
    sources = {}
    for source in mesh.findall('{*}source'):
        array = source.find('{*}float_array')
        accessor = source.find('{*}technique_common/{*}accessor')
        stride = int(accessor.get('stride', 3)) if accessor is not None else 3
        sources[source.get('id')] = np.fromstring(array.text, sep=' ').reshape(-1, stride)[:, :3]
    vertex_source = {v.get('id'): v.find("{*}input[@semantic='POSITION']").get('source')[1:]
                     for v in mesh.findall('{*}vertices')}

    result = []
    for prim in list(mesh):
        tag = prim.tag.split('}')[-1]
        if tag not in ('triangles', 'polylist'):
            continue
        inputs = {i.get('semantic'): (i.get('source')[1:], int(i.get('offset', 0))) for i in prim.findall('{*}input')}
        stride = max(offset for _, offset in inputs.values()) + 1
        index = np.fromstring(prim.find('{*}p').text, dtype=np.int64, sep=' ').reshape(-1, stride)
        if tag == 'polylist':
            counts = np.fromstring(prim.find('{*}vcount').text, dtype=np.int64, sep=' ')
            starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
            if np.all(counts == 3):
                corners = index
            else:
                rows = []
                for start, n in zip(starts, counts):
                    for k in range(1, n - 1):   # fan triangulation
                        rows.extend((start, start + k, start + k + 1))
                corners = index[np.array(rows, dtype=np.int64)]
        else:
            corners = index

        vsrc, voff = inputs['VERTEX']
        positions = sources[vertex_source[vsrc]][corners[:, voff]]
        normals = None
        if 'NORMAL' in inputs:
            nsrc, noff = inputs['NORMAL']
            normals = sources[nsrc][corners[:, noff]]
        result.append((prim.get('material'), positions, normals))
    return result


def load_dae(path):
    """[(positions (3T,3), normals (3T,3), rgb)] in metres, Z-up, with all scene-node transforms applied."""
    root = ET.parse(path).getroot()

    effect_colour = {}
    for effect in root.iterfind('.//{*}library_effects/{*}effect'):
        diffuse = effect.find('.//{*}diffuse/{*}color')
        if diffuse is not None:
            effect_colour[effect.get('id')] = np.array([float(v) for v in diffuse.text.split()[:3]])
    material_colour = {}
    for material in root.iterfind('.//{*}library_materials/{*}material'):
        instance = material.find('{*}instance_effect')
        material_colour[material.get('id')] = effect_colour.get(instance.get('url')[1:])

    geometries = {g.get('id'): _parse_geometry(g) for g in root.iterfind('.//{*}library_geometries/{*}geometry')}

    unit = root.find('{*}asset/{*}unit')
    up = root.find('{*}asset/{*}up_axis')
    base = np.eye(4)
    if unit is not None:
        base = np.diag([float(unit.get('meter', 1.0))] * 3 + [1.0])
    if up is not None and up.text.strip() == 'Y_UP':
        base = base @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])

    parts = []

    def walk(node, parent):
        m = parent @ _node_matrix(node)
        for instance in node.findall('{*}instance_geometry'):
            bindings = {i.get('symbol'): i.get('target')[1:] for i in instance.iterfind('.//{*}instance_material')}
            for symbol, positions, normals in geometries.get(instance.get('url')[1:], []):
                colour = material_colour.get(bindings.get(symbol))
                p = _transform_points(m, positions)
                n = _flat_normals(p) if normals is None else _transform_normals(m, normals)
                parts.append((p, n, DEFAULT_RGB if colour is None else colour))
        for child in node.findall('{*}node'):
            walk(child, m)

    for scene in root.iterfind('.//{*}library_visual_scenes/{*}visual_scene'):
        for node in scene.findall('{*}node'):
            walk(node, base)
    return parts


def load_stl(path):
    data = Path(path).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    if 84 + 50 * count != len(data):
        raise ValueError('only binary STL is supported')
    records = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]),
                            count=count, offset=84)
    positions = records['v'].reshape(-1, 3).astype(float)
    return [(positions, _flat_normals(positions), DEFAULT_RGB)]


def load_link_meshes(robot, links=None):
    """{link: float32 array (N, 9) of [x y z nx ny nz r g b]} with the visual origin/scale baked in (link frame).

    `links` restricts loading to those links (default: all).
    """
    per_link = {}
    cache = {}
    for visual in robot.visuals:
        if links is not None and visual.link not in links:
            continue
        try:
            path = resolve_uri(visual.filename)
            if path not in cache:
                cache[path] = load_dae(path) if path.suffix.lower() == '.dae' else load_stl(path)
        except Exception as exc:    # a missing or unreadable mesh must not stop the monitor
            print(f'[urdf_robot] cannot load {visual.filename}: {exc}')
            continue
        m = visual.origin @ np.diag(list(visual.scale) + [1.0])
        for positions, normals, rgb in cache[path]:
            if visual.rgba is not None and np.allclose(rgb, DEFAULT_RGB):
                rgb = np.array(visual.rgba[:3])
            block = np.hstack([_transform_points(m, positions), _transform_normals(m, normals),
                               np.tile(rgb, (len(positions), 1))])
            per_link.setdefault(visual.link, []).append(block.astype(np.float32))
    return {link: np.ascontiguousarray(np.vstack(blocks)) for link, blocks in per_link.items()}


def tool_tip(robot, meshes, tcp_frame, tolerance_mm=1.0):
    """Lowest point of the tool, measured on its URDF meshes: (x, y, z) in mm in the frame `tcp_frame`.

    The tool is `tcp_frame` and everything below it (for the gripper: the core and both jaws, jaws at their zero
    position). The arm keeps the tool upright (parallelogram), so z is the depth of the tip below the flange; x and y
    are the centre of the lowest points, normally within a fraction of a millimetre of the flange axis.
    """
    poses = robot.link_poses({}, relative_to=tcp_frame)
    points = []
    for link in robot.descendants(tcp_frame):
        if link in meshes:
            vertices = meshes[link][:, :3].astype(float)
            points.append(vertices @ poses[link][:3, :3].T + poses[link][:3, 3])
    if not points:
        return None
    points = np.vstack(points) * 1000.0
    low = points[:, 2].min()
    tip = points[points[:, 2] < low + tolerance_mm]
    return np.array([tip[:, 0].mean(), tip[:, 1].mean(), low])
