"""Reachable region of the TCP as a closed triangle mesh (no ROS, no Qt).

The TCP only depends on (J1, J2, J3), and J1 just rotates the arm plane. In the arm plane the reachable set is the
image of the (J2, J3) limit rectangle under

    rho = L1*sin(J2) + L2*cos(J2 + J3) + dx,      z = H + L1*cos(J2) - L2*sin(J2 + J3) + dz      (J3 relative)

whose Jacobian determinant is -L1*L2*cos(J3). It never vanishes while |J3| < 90 deg, so the map has no folds: the
boundary of the region is exactly the image of the rectangle's boundary.

The region is kept as a 2D triangle mesh (the mapped grid of the rectangle). Optionally it is cut by the table plane
(z >= z_min): the TCP is the lowest point of the gripper, so keeping it above the table keeps the whole gripper
above the table. Cutting makes the region non-convex and possibly disconnected, so the solid is built from the mesh
itself: the two end caps are the 2D triangles at the J1 limits, the side is every boundary edge of the mesh swept
through the J1 range.
"""
import numpy as np

from .kinematics import ArmParams


def _steps(limits, step_deg):
    """Number of samples across a range; rounded first so that 95.0000000001/5 does not become 20 instead of 19."""
    return max(2, int(np.ceil(round(np.degrees(limits[1] - limits[0]) / step_deg, 6))) + 1)


def domain_grid(params, j2_limits, j3_limits, step_deg=3.0):
    """(rho, z) in mm of the TCP over a grid of the (J2, J3 relative) rectangle -> array (n2, n3, 2)."""
    n2 = _steps(j2_limits, step_deg)
    n3 = _steps(j3_limits, step_deg)
    j2 = np.linspace(j2_limits[0], j2_limits[1], n2)[:, None]
    j3 = np.linspace(j3_limits[0], j3_limits[1], n3)[None, :]
    theta3 = j2 + j3
    rho = params.l1 * np.sin(j2) + params.l2 * np.cos(theta3) + params.dx + 0 * j3
    z = params.h + params.l1 * np.cos(j2) - params.l2 * np.sin(theta3) + params.dz + 0 * j3
    return np.stack([rho, z], axis=-1)


def folds(j3_limits):
    """True if the map can fold inside the rectangle (|J3| reaches 90 deg), i.e. the boundary trick is invalid."""
    return max(abs(j3_limits[0]), abs(j3_limits[1])) >= np.pi / 2


def polygon_area_centroid(points):
    """Signed area (>0 for counter-clockwise) and centroid of a closed polygon."""
    x, y = points[:, 0], points[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cross = x * y1 - x1 * y
    area = cross.sum() / 2.0
    return area, np.array([((x + x1) * cross).sum(), ((y + y1) * cross).sum()]) / (6.0 * area)


def contour_from_grid(grid):
    """Closed, counter-clockwise boundary (K, 2) of the mapped rectangle."""
    edge = np.concatenate([
        grid[:, 0],               # J3 = lower, J2 rising
        grid[-1, 1:],             # J2 = upper, J3 rising
        grid[-2::-1, -1],         # J3 = upper, J2 falling
        grid[0, -2:0:-1],         # J2 = lower, J3 falling
    ])
    if polygon_area_centroid(edge)[0] < 0:
        edge = edge[::-1]
    return edge


# ---- 2D triangle mesh of the region ---------------------------------------------------------------------------

def _twice_area(tris):
    b, c = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    return b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0]


def _counter_clockwise(tris):
    tris = tris.copy()
    flip = _twice_area(tris) < 0
    tris[flip] = tris[flip][:, ::-1]
    return tris


def clip_above(tris, z_min):
    """Keep the part of each triangle with z >= z_min (a triangle can become a triangle or a quad -> two triangles).

    Points where an edge crosses the plane are computed with the endpoints in a fixed order, so two triangles that
    share the edge get bit-identical points and the mesh stays watertight.
    """
    kept = []
    for tri in tris:
        d = tri[:, 1] - z_min
        if (d >= 0).all():
            kept.append(tri)
            continue
        if (d <= 0).all():
            continue
        polygon = []
        for k in range(3):
            a, b, da, db = tri[k], tri[(k + 1) % 3], d[k], d[(k + 1) % 3]
            if da >= 0:
                polygon.append(a)
            if (da > 0 > db) or (da < 0 < db):
                if (a[0], a[1]) > (b[0], b[1]):
                    a, b, da, db = b, a, db, da
                polygon.append(a + (da / (da - db)) * (b - a))
        for k in range(1, len(polygon) - 1):
            kept.append(np.array([polygon[0], polygon[k], polygon[k + 1]]))
    if not kept:
        return np.zeros((0, 3, 2))
    kept = np.array(kept)
    return kept[np.abs(_twice_area(kept)) > 1e-9]       # drop slivers


def domain_triangles(params, j2_limits, j3_limits, step_deg=3.0, z_min=None):
    """Counter-clockwise triangles (T, 3, 2) in the (rho, z) plane [mm] covering the region (cut at z >= z_min)."""
    grid = domain_grid(params, j2_limits, j3_limits, step_deg)
    i, j = np.meshgrid(np.arange(grid.shape[0] - 1), np.arange(grid.shape[1] - 1), indexing='ij')
    i, j = i.ravel(), j.ravel()
    p00, p10, p11, p01 = grid[i, j], grid[i + 1, j], grid[i + 1, j + 1], grid[i, j + 1]
    tris = np.concatenate([np.stack([p00, p10, p11], axis=1), np.stack([p00, p11, p01], axis=1)])
    tris = _counter_clockwise(tris)
    return tris if z_min is None else clip_above(tris, z_min)


def _key(point):
    return int(round(point[0] * 1e6)), int(round(point[1] * 1e6))


def boundary_edges(tris):
    """Edges used by one triangle only, as arrays A, B (E, 2); the region lies to the left of A -> B."""
    directed = {}
    for tri in tris:
        for k in range(3):
            a, b = tri[k], tri[(k + 1) % 3]
            directed[(_key(a), _key(b))] = (a, b)
    edges = [(a, b) for (ka, kb), (a, b) in directed.items() if (kb, ka) not in directed]
    if not edges:
        return np.zeros((0, 2)), np.zeros((0, 2))
    return np.array([e[0] for e in edges]), np.array([e[1] for e in edges])


def boundary_loops(tris):
    """Closed outlines of the region as a list of (K, 2) arrays (outer outlines counter-clockwise, holes clockwise)."""
    a, b = boundary_edges(tris)
    starts = {}
    for index, point in enumerate(a):
        starts.setdefault(_key(point), []).append(index)
    used, loops = set(), []
    for first in range(len(a)):
        if first in used:
            continue
        loop, index = [], first
        while index is not None and index not in used:
            used.add(index)
            loop.append(a[index])
            following = [e for e in starts.get(_key(b[index]), []) if e not in used]
            index = following[0] if following else None
        if len(loop) >= 3:
            loops.append(np.array(loop))
    return loops


def radial_intervals(tris):
    """Union of the [rho_min, rho_max] spans of the region: its footprint seen from above."""
    spans = sorted((t[:, 0].min(), t[:, 0].max()) for t in tris)
    merged = []
    for lo, hi in spans:
        if merged and lo <= merged[-1][1] + 1e-6:
            merged[-1][1] = max(merged[-1][1], hi)
        else:
            merged.append([lo, hi])
    return [tuple(m) for m in merged]


# ---- the solid ---------------------------------------------------------------------------------------------------

def _orient(triangles, expected):
    """Flip the triangles whose normal points against `expected` (same shape as triangles[:, 0])."""
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    flip = np.einsum('ij,ij->i', normal, expected) < 0
    triangles = triangles.copy()
    triangles[flip] = triangles[flip][:, ::-1]
    return triangles


def _lift(rz, angle):
    """(rho, z) in mm at the given J1 angle -> (x, y, z) in metres."""
    rz = np.asarray(rz)
    return np.stack([rz[..., 0] * np.cos(angle), rz[..., 0] * np.sin(angle), rz[..., 1]], axis=-1) / 1000.0


def revolve(tris, j1_limits, ring_step_deg=5.0):
    """Closed, outward-facing surface (T, 3, 3) in metres of the 2D mesh swept over the J1 range."""
    full_turn = (j1_limits[1] - j1_limits[0]) >= 2 * np.pi - 1e-9
    phi = np.linspace(j1_limits[0], j1_limits[1], _steps(j1_limits, ring_step_deg))

    a, b = boundary_edges(tris)
    ring_a = np.stack([_lift(a, p) for p in phi])                       # (rings, E, 3)
    ring_b = np.stack([_lift(b, p) for p in phi])
    a0, a1, b0, b1 = ring_a[:-1], ring_a[1:], ring_b[:-1], ring_b[1:]
    lateral = np.concatenate([np.stack([a0, a1, b1], axis=-2).reshape(-1, 3, 3),
                              np.stack([a0, b1, b0], axis=-2).reshape(-1, 3, 3)])
    edge = b - a                                                        # outward normal: (dz, -drho)
    outward = np.stack([edge[:, 1], -edge[:, 0]], axis=-1)
    nx = outward[None, :, 0] * np.cos(phi[:-1, None])
    ny = outward[None, :, 0] * np.sin(phi[:-1, None])
    nz = np.broadcast_to(outward[None, :, 1], nx.shape)
    expected = np.stack([nx, ny, nz], axis=-1).reshape(-1, 3)
    parts = [_orient(lateral, np.concatenate([expected, expected]))]

    if not full_turn:
        for angle, direction in ((phi[0], -1.0), (phi[-1], 1.0)):
            cap = np.stack([_lift(tris[:, k], angle) for k in range(3)], axis=-2)
            tangent = direction * np.array([-np.sin(angle), np.cos(angle), 0.0])
            parts.append(_orient(cap, np.broadcast_to(tangent, (len(cap), 3))))
    return np.concatenate(parts)


def region_triangles(params, j1_limits, j2_limits, j3_limits, step_deg=3.0, ring_step_deg=5.0, z_min=None):
    """Closed surface of the reachable solid: array (T, 3, 3) of triangles in metres, outward-facing.

    z_min [mm, in the same frame and with the same H as the TCP z] cuts the solid at the table plane.
    """
    return revolve(domain_triangles(params, j2_limits, j3_limits, step_deg, z_min), j1_limits, ring_step_deg)


def mesh_volume(triangles):
    """Signed volume of a closed triangle mesh (divergence theorem), same unit^3 as the input."""
    return float(np.einsum('ij,ij->i', triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6.0)


def analytic_volume_2d(tris, j1_limits):
    """Pappus on the 2D mesh: swept angle * sum(area * rho of the centroid), in m^3 (exact for the swept mesh)."""
    area = 0.5 * _twice_area(tris)
    return (j1_limits[1] - j1_limits[0]) * float((area * tris[:, :, 0].mean(axis=1)).sum()) / 1e9


def analytic_volume(params, j1_limits, j2_limits, j3_limits, step_deg=3.0):
    """Pappus on the exact contour of the uncut region, in m^3."""
    contour = contour_from_grid(domain_grid(params, j2_limits, j3_limits, step_deg))
    area, centroid = polygon_area_centroid(contour)
    return (j1_limits[1] - j1_limits[0]) * area * centroid[0] / 1e9


__all__ = ['ArmParams', 'domain_grid', 'contour_from_grid', 'region_triangles', 'mesh_volume', 'analytic_volume',
           'analytic_volume_2d', 'folds', 'polygon_area_centroid', 'domain_triangles', 'clip_above', 'boundary_edges',
           'boundary_loops', 'radial_intervals', 'revolve']
