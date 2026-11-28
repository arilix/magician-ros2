"""The reachable-region mesh must be closed, outward-facing, and cover exactly what the arm can reach."""
import math
from collections import Counter

import numpy as np
import pytest
from matplotlib.path import Path

from dobot_visualization_tools_v2.kinematics import ArmParams, planar_reach
from dobot_visualization_tools_v2.workspace import (
    analytic_volume, analytic_volume_2d, boundary_loops, contour_from_grid, domain_grid, domain_triangles, folds,
    mesh_volume, polygon_area_centroid, radial_intervals, region_triangles)

PARAMS = ArmParams()
J1 = (math.radians(-125), math.radians(125))
J2 = (math.radians(-5), math.radians(90))
J3 = (math.radians(-15), math.radians(70))


def test_no_folds_inside_urdf_limits():
    assert not folds(J3)


def test_mesh_is_closed_and_edges_are_used_twice_in_opposite_directions():
    triangles = region_triangles(PARAMS, J1, J2, J3)
    key = lambda v: tuple(np.round(v * 1e6).astype(np.int64))      # noqa: E731  (micrometres)
    edges = Counter()
    for tri in triangles:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            edges[(key(tri[a]), key(tri[b]))] += 1
    assert all(count == 1 for count in edges.values())
    assert all((b, a) in edges for (a, b) in edges), 'an edge has no opposite partner: surface not watertight'


def test_triangles_face_outward_and_volume_matches_pappus():
    triangles = region_triangles(PARAMS, J1, J2, J3)
    volume = mesh_volume(triangles)
    assert volume > 0                                              # outward orientation
    assert volume == pytest.approx(analytic_volume(PARAMS, J1, J2, J3), rel=0.02)


def test_every_reachable_point_is_inside_the_region_and_vice_versa():
    contour = Path(contour_from_grid(domain_grid(PARAMS, J2, J3, 0.5)))
    rng = np.random.default_rng(3)
    j2 = rng.uniform(*J2, 4000)
    j3 = rng.uniform(*J3, 4000)
    rho, z = np.array([planar_reach(PARAMS, a, a + b) for a, b in zip(j2, j3)]).T
    assert contour.contains_points(np.stack([rho, z], axis=-1), radius=1e-6).all()

    # Points of the bounding box that are inside the contour are reachable (a sample lies within 1 mm of them).
    from scipy.spatial import cKDTree
    gj2, gj3 = np.meshgrid(np.linspace(*J2, 400), np.linspace(*J3, 400), indexing='ij')
    samples = np.stack(planar_reach(PARAMS, gj2.ravel(), gj2.ravel() + gj3.ravel()), axis=-1)
    tree = cKDTree(samples)
    box = contour.get_extents()
    probe = np.stack([rng.uniform(box.x0, box.x1, 3000), rng.uniform(box.y0, box.y1, 3000)], axis=-1)
    inside = contour.contains_points(probe)
    distance, _ = tree.query(probe)
    assert (distance[inside] < 1.0).all()


# ---- region of the gripper tip, cut at the table plane ---------------------------------------------------------------

TIP = ArmParams(dz=-104.8)          # fingertip 104.8 mm below the flange (measured from the URDF meshes)
TABLE = -131.3                      # table plane in the base frame [mm]


def _edge_counter(triangles):
    key = lambda v: tuple(np.round(v * 1e6).astype(np.int64))      # noqa: E731  (micrometres)
    edges = Counter()
    for tri in triangles:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            edges[(key(tri[a]), key(tri[b]))] += 1
    return edges


def test_cut_region_is_closed_outward_and_never_below_the_table():
    triangles = region_triangles(TIP, J1, J2, J3, z_min=TABLE)
    edges = _edge_counter(triangles)
    assert all(count == 1 for count in edges.values())
    assert all((b, a) in edges for (a, b) in edges), 'surface is not watertight'
    assert mesh_volume(triangles) > 0
    z = triangles[..., 2] * 1000.0
    assert z.min() >= TABLE - 1e-6
    assert z.min() == pytest.approx(TABLE, abs=1e-6)               # the cut face exists, at the table


def test_cut_region_volume_matches_an_independent_integration():
    triangles = region_triangles(TIP, J1, J2, J3, z_min=TABLE)
    contour = Path(contour_from_grid(domain_grid(TIP, J2, J3, 0.5)))
    box = contour.get_extents()
    xs = np.linspace(box.x0, box.x1, 700)
    zs = np.linspace(box.y0, box.y1, 700)
    X, Z = np.meshgrid(xs, zs)
    inside = contour.contains_points(np.stack([X.ravel(), Z.ravel()], axis=-1)).reshape(X.shape)
    cell = (xs[1] - xs[0]) * (zs[1] - zs[0])
    sweep = J1[1] - J1[0]
    cut = sweep * (X * (inside & (Z >= TABLE))).sum() * cell / 1e9
    whole = sweep * (X * inside).sum() * cell / 1e9
    assert mesh_volume(triangles) == pytest.approx(cut, rel=0.02)
    assert mesh_volume(triangles) == pytest.approx(analytic_volume_2d(domain_triangles(TIP, J2, J3, 3.0, TABLE), J1),
                                                   rel=0.01)
    assert mesh_volume(region_triangles(TIP, J1, J2, J3)) == pytest.approx(whole, rel=0.02)
    assert 0.4 < cut / whole < 0.7                                  # about half of the tip's volume is below the table


def test_cutting_with_a_plane_above_everything_leaves_nothing_and_below_everything_changes_nothing():
    assert len(domain_triangles(TIP, J2, J3, 3.0, z_min=1e6)) == 0
    assert len(domain_triangles(TIP, J2, J3, 3.0, z_min=-1e6)) == len(domain_triangles(TIP, J2, J3, 3.0))


def test_outlines_and_footprint_of_the_cut_region():
    tris = domain_triangles(TIP, J2, J3, 3.0, TABLE)
    loops = boundary_loops(tris)
    assert len(loops) == 1                                          # one connected region without holes
    area = abs(polygon_area_centroid(loops[0])[0])
    assert area == pytest.approx(0.5 * np.abs(_areas(tris)).sum(), rel=1e-6)
    (lo, hi), = radial_intervals(tris)
    # independent check: dense sampling of the joint rectangle, keeping the poses whose tip is above the table
    gj2, gj3 = np.meshgrid(np.linspace(*J2, 600), np.linspace(*J3, 600), indexing='ij')
    rho, z = planar_reach(TIP, gj2, gj2 + gj3)
    above = z >= TABLE
    assert lo == pytest.approx(rho[above].min(), abs=1.0)
    assert hi == pytest.approx(rho[above].max(), abs=1.0)
    assert lo > planar_reach(TIP, J2[1], J2[1] + J3[1])[0] + 30.0     # the table removes the part close to the base


def _areas(tris):
    b, c = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    return b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0]
