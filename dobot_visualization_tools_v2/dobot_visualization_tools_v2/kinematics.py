"""Closed-form forward kinematics of the Dobot Magician (no ROS, no Qt).

Angles are in radians, lengths in millimetres. Conventions (same as the Dobot API / dobot_kinematics):

  J1   rotation of the base about z
  J2   rear arm, measured from the vertical
  J3   forearm. Two conventions exist:
         absolute  (Dobot API, /dobot_joint_states): theta3 measured from the horizontal, + downward
         relative  (URDF, /joint_states):            J3 = theta3 - J2
  J4   rotation of the tool about the vertical axis

The parallelogram keeps the tool upright, so the pose is a planar problem plus the base rotation:

  rho = L1*sin(J2) + L2*cos(theta3) + dx
  z   = H + L1*cos(J2) - L2*sin(theta3) + dz
  x = rho*cos(J1), y = rho*sin(J1), yaw r = J1 + J4
  T = Rz(J1) . Tx(rho) . Tz(z) . Rz(J4)

Verified against the URDF kinematic chain: with L1=135, L2=147, dx=60, dz=0, H=0 the result equals the pose of
magician_link_gripper_core in magician_base_link (see test/test_kinematics.py).
"""
import math
from dataclasses import dataclass, replace

import numpy as np

J3_RELATIVE = 'relative'
J3_ABSOLUTE = 'absolute'


@dataclass(frozen=True)
class ArmParams:
    l1: float = 135.0   # rear arm [mm]
    l2: float = 147.0   # forearm [mm]
    h: float = 0.0      # height of the J2 axis above the origin of the plotted frame [mm]
    dx: float = 60.0    # TCP offset along the arm plane, measured from the forearm tip [mm]
    dz: float = 0.0     # TCP offset in height [mm]


@dataclass(frozen=True)
class Pose:
    j1: float
    j2: float
    theta3: float   # absolute forearm angle
    j4: float
    rho: float
    x: float
    y: float
    z: float
    yaw: float      # r = J1 + J4, wrapped to (-pi, pi]


def theta3_from_joint(j2, j3, mode):
    """Absolute forearm angle from the J3 value of the given convention."""
    return j2 + j3 if mode == J3_RELATIVE else j3


def wrap_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def planar_reach(p, j2, theta3):
    """(rho, z) of the TCP in the arm plane (works on floats and numpy arrays)."""
    rho = p.l1 * np.sin(j2) + p.l2 * np.cos(theta3) + p.dx
    z = p.h + p.l1 * np.cos(j2) - p.l2 * np.sin(theta3) + p.dz
    return rho, z


def forward(p, j1, j2, theta3, j4):
    rho, z = planar_reach(p, j2, theta3)
    return Pose(j1=j1, j2=j2, theta3=theta3, j4=j4, rho=rho,
                x=rho * math.cos(j1), y=rho * math.sin(j1), z=z, yaw=wrap_pi(j1 + j4))


def homogeneous(pose):
    """T = Rz(J1).Tx(rho).Tz(z).Rz(J4) as a 4x4 matrix, translation in mm."""
    yaw = pose.j1 + pose.j4
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.eye(4)
    t[:2, :2] = [[c, -s], [s, c]]
    t[:3, 3] = [pose.x, pose.y, pose.z]
    return t


def offsets_from_reference(p, j2, theta3, rho_ref, z_ref):
    """ArmParams whose dx, dz make the model reproduce a reference TCP (e.g. the driver's) at this posture."""
    rho0, z0 = planar_reach(replace(p, dx=0.0, dz=0.0), j2, theta3)
    return replace(p, dx=rho_ref - rho0, dz=z_ref - z0)
