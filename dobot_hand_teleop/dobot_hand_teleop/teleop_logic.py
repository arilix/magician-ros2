"""From hand pose to joint commands: mapping, workspace limits, smoothing, gripper (pure: no ROS, no camera).

Hand (in the control box of the camera image)       Robot (frame magician_base_link, x forward, y left, z up)
  to the operator's right   (nx > 0)           ->   y decreases      (the operator looks along +x, so right = -y)
  up                        (ny > 0)           ->   the TCP rises above the table
  towards the camera        (nz > 0)           ->   x increases      (the robot moves away from its base)
  hand roll (clockwise on screen)              ->   tool yaw r = J1 + J4, clockwise seen from above
  thumb tip - index tip distance (pinch)       ->   gripper: pinched = closed, apart = open

The TCP is the tip of the gripper. Targets outside the reachable region (joint limits, table) are replaced by the
nearest point of its boundary, and the commanded TCP moves towards the target at a limited speed, so a new hand or a
jumpy detection never makes the arm jump.
"""
import math
from dataclasses import dataclass

from dobot_visualization_tools_v2.kinematics import forward

from .ik import clamp, solve

# The jaw joint spans 0 (closed) .. 0.0135 m (open). A jaw that sits exactly on one of its joint limits can stick in the
# physics engine (it then ignores later commands until another joint happens to move). The simulated robot has 1 mm of
# extra travel for that (jaw_physics_margin), and the commands here also stay 0.5 mm away from both limits as a second
# layer. Measured in Gazebo: 18 of 18 randomised close/open cycles worked with this margin.
GRIPPER_OPEN = 0.0130        # m, commanded when the thumb and index finger are apart
GRIPPER_CLOSED = 0.0005      # m, commanded when they are pinched (the cube stops the jaws at about 9.4 mm)


@dataclass(frozen=True)
class TeleopConfig:
    center_x: float = 0.20          # m, centre of the box in x (forward)
    half_x: float = 0.06            # m
    center_y: float = 0.0
    half_y: float = 0.10
    height_min: float = 0.004       # m above the table at the bottom of the box (= clearance of the tip)
    height_max: float = 0.100       # m above the table at the top of the box
    yaw_gain: float = 1.0           # tool yaw per hand roll (sign: clockwise hand -> clockwise tool)
    yaw_limit: float = math.radians(90.0)
    pinch_closed: float = 0.25      # pinch ratio at or below which the gripper is closed
    pinch_open: float = 0.90        # pinch ratio at or above which the gripper is open
    max_speed: float = 0.30         # m/s, speed limit of the commanded TCP
    smoothing_time: float = 0.08    # s, time constant of the first-order smoothing
    yaw_speed: float = 3.0          # rad/s
    gripper_speed: float = 0.12     # m/s of the jaw joint


@dataclass(frozen=True)
class Command:
    joints: tuple       # J1, J2, J3 (relative), J4, jaw joint
    tip: tuple          # commanded TCP (x, y, z) in metres
    yaw: float
    reachable: bool     # False: no IK solution this step, the previous joints are repeated


def _toward(current, target, dt, tau, speed):
    """First-order smoothing, limited to `speed` (vector version)."""
    delta = [t - c for c, t in zip(current, target)]
    dist = math.sqrt(sum(d * d for d in delta))
    if dist < 1e-12:
        return tuple(current)
    step = min(dist * (1.0 - math.exp(-dt / tau)), speed * dt)
    return tuple(c + d / dist * step for c, d in zip(current, delta))


class HandTeleop:
    def __init__(self, params, limits, region, table_z, config=TeleopConfig()):
        """params: ArmParams with the tip offset; region: ik.Region of the TCP; table_z: table height in the base frame [m]."""
        self.params, self.limits, self.region, self.table_z, self.cfg = params, limits, region, table_z, config
        self.tip = (config.center_x, config.center_y, table_z + config.height_min)    # commanded TCP [m]
        self.yaw = 0.0
        self.gripper = GRIPPER_OPEN
        self._target = self.tip
        self._target_yaw = 0.0
        self._target_gripper = GRIPPER_OPEN
        self._joints = None

    # ---- inputs ---------------------------------------------------------------------------------------------------
    def reset(self, j1, j2, j3, j4, gripper):
        """Start from the robot's present joints (J3 relative) so that nothing jumps when the hand appears."""
        pose = forward(self.params, j1, j2, j2 + j3, j4)
        self.tip = (pose.x / 1000.0, pose.y / 1000.0, pose.z / 1000.0)
        self.yaw = j1 + j4
        self.gripper = clamp(gripper, (GRIPPER_CLOSED, GRIPPER_OPEN))
        self._target, self._target_yaw, self._target_gripper = self.tip, self.yaw, self.gripper
        self._joints = (j1, j2, j3, j4, self.gripper)

    def workspace_point(self, nx, ny, nz):
        """Position in the control box -> TCP target [m], replaced by the nearest reachable point if outside."""
        c = self.cfg
        x = c.center_x + nz * c.half_x
        y = c.center_y - nx * c.half_y
        z = self.table_z + c.height_min + (ny + 1.0) / 2.0 * (c.height_max - c.height_min)
        return self._reachable(x, y, z)

    def _reachable(self, x, y, z):
        rho = math.hypot(x, y)
        rho_p, z_p = self.region.project(rho * 1000.0, z * 1000.0)
        scale = (rho_p / 1000.0) / rho if rho > 1e-9 else 1.0
        return x * scale, y * scale, z_p / 1000.0

    def pinch_to_gripper(self, pinch):
        c = self.cfg
        opening = max(0.0, min(1.0, (pinch - c.pinch_closed) / (c.pinch_open - c.pinch_closed)))
        return GRIPPER_CLOSED + opening * (GRIPPER_OPEN - GRIPPER_CLOSED)

    def set_hand(self, nx, ny, nz, roll, pinch):
        self._target = self.workspace_point(nx, ny, nz)
        self._target_yaw = clamp(-self.cfg.yaw_gain * roll, (-self.cfg.yaw_limit, self.cfg.yaw_limit))
        self._target_gripper = self.pinch_to_gripper(pinch)

    # ---- one control step -----------------------------------------------------------------------------------------
    def step(self, dt):
        c = self.cfg
        moved = _toward(self.tip, self._target, dt, c.smoothing_time, c.max_speed)
        self.tip = self._reachable(*moved)
        self.yaw = _toward((self.yaw,), (self._target_yaw,), dt, c.smoothing_time, c.yaw_speed)[0]
        self.gripper = _toward((self.gripper,), (self._target_gripper,), dt, 1e-6, c.gripper_speed)[0]

        solution = solve(self.params, self.limits, self.tip[0] * 1000.0, self.tip[1] * 1000.0, self.tip[2] * 1000.0,
                         self.yaw)
        reachable = solution is not None
        if reachable:
            self._joints = (solution.j1, solution.j2, solution.j3, solution.j4, self.gripper)
        elif self._joints is not None:
            self._joints = (*self._joints[:4], self.gripper)
        joints = self._joints if self._joints is not None else (0.0, 0.0, 0.0, 0.0, self.gripper)
        return Command(joints=joints, tip=self.tip, yaw=self.yaw, reachable=reachable)
