"""Inverse kinematics of the Dobot Magician and its reachable region as a 2D shape (pure numpy: no ROS).

Uses the same closed-form model as dobot_visualization_tools_v2 (verified against the URDF chain there):

    rho = L1*sin(J2) + L2*cos(theta3) + dx,   z = H + L1*cos(J2) - L2*sin(theta3) + dz,   theta3 = J2 + J3 (J3 relative)

With the TCP at the tip of the gripper, dz is the (negative) depth of the tip below the flange.
"""
import math
from dataclasses import dataclass

import numpy as np
from dobot_visualization_tools_v2.kinematics import wrap_pi
from dobot_visualization_tools_v2.workspace import boundary_loops, domain_triangles

TOLERANCE = 1e-3      # rad (0.06 deg), slack when checking a joint limit: the region outline is a 2-degree polygon


@dataclass(frozen=True)
class JointLimits:
    """Ranges in rad; j3 is the relative convention of the URDF (theta3 = J2 + J3)."""
    j1: tuple = (math.radians(-125.0), math.radians(125.0))
    j2: tuple = (math.radians(-5.0), math.radians(90.0))
    j3: tuple = (math.radians(-15.0), math.radians(70.0))
    j4: tuple = (math.radians(-150.0), math.radians(150.0))


@dataclass(frozen=True)
class ArmSolution:
    j1: float
    j2: float
    j3: float       # relative
    j4: float


def _within(value, limits):
    return limits[0] - TOLERANCE <= value <= limits[1] + TOLERANCE


def clamp(value, limits):
    return max(limits[0], min(limits[1], value))


def planar_solutions(params, rho, z):
    """The (J2, theta3) pairs that put the TCP at (rho, z): the two elbow configurations ([] if out of reach)."""
    rw = rho - params.dx                  # forearm tip = TCP minus the tool offset
    zw = z - params.dz - params.h
    reach = math.hypot(rw, zw)
    if reach > params.l1 + params.l2 or reach < abs(params.l1 - params.l2) or reach == 0.0:
        return []
    alpha = math.atan2(rw, zw)            # direction of the forearm tip, from the vertical
    cos_beta = (params.l1 ** 2 + reach ** 2 - params.l2 ** 2) / (2.0 * params.l1 * reach)
    beta = math.acos(max(-1.0, min(1.0, cos_beta)))
    solutions = []
    for sign in (-1.0, 1.0):
        j2 = alpha + sign * beta
        theta3 = math.atan2(params.l1 * math.cos(j2) - zw, rw - params.l1 * math.sin(j2))
        solutions.append((j2, theta3))
    return solutions


def solve_planar(params, limits, rho, z):
    """(J2, J3 relative) inside the limits that reach (rho, z), or None."""
    for j2, theta3 in planar_solutions(params, rho, z):
        j3 = wrap_pi(theta3 - j2)
        if _within(j2, limits.j2) and _within(j3, limits.j3):
            return clamp(j2, limits.j2), clamp(j3, limits.j3)
    return None


def solve(params, limits, x, y, z, yaw):
    """Joints that put the TCP at (x, y, z) [mm] with the tool yaw r = J1 + J4 = yaw [rad]; None if unreachable."""
    j1 = math.atan2(y, x) if math.hypot(x, y) > 1e-9 else 0.0
    if not _within(j1, limits.j1):
        return None
    planar = solve_planar(params, limits, math.hypot(x, y), z)
    if planar is None:
        return None
    return ArmSolution(j1=clamp(j1, limits.j1), j2=planar[0], j3=planar[1],
                       j4=clamp(wrap_pi(yaw - j1), limits.j4))


class Region:
    """Reachable region of the TCP in the arm plane (rho, z) [mm], optionally cut at z >= z_min (the table)."""

    def __init__(self, params, limits, z_min=None, step_deg=2.0):
        self.loops = boundary_loops(domain_triangles(params, limits.j2, limits.j3, step_deg, z_min))
        if not self.loops:
            raise ValueError('the reachable region is empty')

    def contains(self, rho, z):
        """Even-odd rule over all outlines."""
        inside = False
        for loop in self.loops:
            x0, y0 = loop[:, 0], loop[:, 1]
            x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
            crossing = ((y0 > z) != (y1 > z)) & (rho < (x1 - x0) * (z - y0) / (y1 - y0 + 1e-300) + x0)
            inside ^= bool(np.count_nonzero(crossing) % 2)
        return inside

    def nearest_boundary(self, rho, z):
        best, best_d = (rho, z), math.inf
        point = np.array([rho, z])
        for loop in self.loops:
            a, b = loop, np.roll(loop, -1, axis=0)
            ab = b - a
            t = np.clip(np.einsum('ij,ij->i', point - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-12), 0, 1)
            closest = a + t[:, None] * ab
            d = np.linalg.norm(closest - point, axis=1)
            k = int(np.argmin(d))
            if d[k] < best_d:
                best, best_d = (float(closest[k, 0]), float(closest[k, 1])), float(d[k])
        return best

    def project(self, rho, z):
        """(rho, z) itself if it is inside the region, otherwise the nearest point of the boundary."""
        return (rho, z) if self.contains(rho, z) else self.nearest_boundary(rho, z)
