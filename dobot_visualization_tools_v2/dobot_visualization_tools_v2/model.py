"""State behind the monitor window: latest joints, reference, speeds, trail, freeze (no ROS, no Qt)."""
import functools
import math
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from .kinematics import (
    ArmParams, J3_ABSOLUTE, J3_RELATIVE, forward, homogeneous, offsets_from_reference, theta3_from_joint, wrap_pi)

# vec = [J1, J2, J3, J4 (deg), x, y, z (mm), r (deg)]
ANGLE_ENTRIES = (0, 1, 2, 3, 7)
SPEED_WINDOW = 0.25         # seconds over which speeds are averaged
DRIVER_MAX_AGE = 1.5        # seconds after which the driver TCP counts as missing
CANONICAL_NAMES = ('magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4')
_NAME_PATTERNS = [re.compile(rf'(^|_)joint_?{i}$') for i in range(1, 5)]

# Presets for the "position within limits" bars, in degrees; the flag tells in which convention J3 is given.
URDF_LIMITS_DEG = ((-125.0, 125.0), (-5.0, 90.0), (-15.0, 70.0), (-150.0, 150.0))
MANUAL_LIMITS_DEG = ((-90.0, 90.0), (0.0, 85.0), (-10.0, 95.0), (-90.0, 90.0))
LIMIT_PRESETS = {
    'urdf': ('URDF (from /robot_description)', J3_RELATIVE),
    'manual': ('Dobot manual (J1 ±90°, J2 0–85°, J3 −10–95° absolute, J4 ±90°)', J3_ABSOLUTE),
}


@dataclass
class Snapshot:
    t: float
    j: tuple                # J1, J2, J3 (in the selected convention), J4 [rad]
    theta3: float           # absolute forearm angle [rad]
    pose: object            # kinematics.Pose
    matrix: np.ndarray      # 4x4, mm
    vec: np.ndarray
    delta: np.ndarray       # vec - reference
    speed: np.ndarray       # d(vec)/dt
    positions: dict         # joint values keyed by URDF joint name (J3 relative), for the robot drawing
    driver: tuple           # (x, y, z) mm from the driver topic, or None


def _wrapped_difference(a, b):
    d = np.asarray(a, dtype=float) - np.asarray(b, dtype=float)
    d[list(ANGLE_ENTRIES)] = (d[list(ANGLE_ENTRIES)] + 180.0) % 360.0 - 180.0
    return d


def _locked(method):
    """The ROS callbacks run in an executor thread while the window reads the model in the GUI thread."""
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self.lock:
            return method(self, *args, **kwargs)
    return wrapper


class MonitorModel:
    def __init__(self, params=None, j3_mode=J3_RELATIVE, units='rad'):
        self.lock = threading.RLock()
        self.params = params or ArmParams()
        self.j3_mode = j3_mode
        self.units = units
        self.joint_names = []           # four explicit names; empty = detect from the message
        self.positions = {}
        self.q = None                   # (J1, J2, theta3, J4) [rad]
        self.stamps = deque(maxlen=4000)
        self.history = deque()
        self.reference_q = None
        self.frozen = False
        self._frozen_snapshot = None
        self.trail = deque(maxlen=800)
        self.driver = None              # (x, y, z mm, time)

    # ---- input -----------------------------------------------------------------------------------------------
    def _pick(self, names):
        if len(self.joint_names) == 4:
            if all(n in names for n in self.joint_names):
                return [names.index(n) for n in self.joint_names]
            return None
        picks = []
        for pattern in _NAME_PATTERNS:
            found = [i for i, n in enumerate(names) if pattern.search(n)]
            if not found:
                break
            picks.append(found[0])
        if len(picks) == 4:
            return picks
        return list(range(4)) if len(names) >= 4 else None

    @_locked
    def count_message(self, now=None):
        """Counts an arriving joint-state message for the rate shown in the badge (see on_joint_state(count=False))."""
        self.stamps.append(time.monotonic() if now is None else now)

    @_locked
    def on_joint_state(self, names, values, now=None, count=True):
        """count=False: the caller already counted this message with count_message (it may process only some of them)."""
        now = time.monotonic() if now is None else now
        names, values = list(names), list(values)
        picks = self._pick(names)
        if picks is None or len(values) != len(names):
            return False
        j1, j2, j3, j4 = (values[i] for i in picks)
        if self.units == 'deg':
            j1, j2, j3, j4 = (math.radians(v) for v in (j1, j2, j3, j4))
        theta3 = theta3_from_joint(j2, j3, self.j3_mode)

        positions = dict(zip(names, values))
        for name, value in zip(CANONICAL_NAMES, (j1, j2, theta3 - j2, j4)):    # the URDF always uses relative J3
            positions[name] = value
        for i, value in zip(picks, (j1, j2, theta3 - j2, j4)):
            positions[names[i]] = value
        self.positions = positions
        self.q = (j1, j2, theta3, j4)
        if count:
            self.stamps.append(now)
        if self.reference_q is None:
            self.reference_q = self.q

        vec = self._vec(self.q)
        self.history.append((now, vec))
        while self.history and now - self.history[0][0] > 2 * SPEED_WINDOW:
            self.history.popleft()
        if not self.trail or np.linalg.norm(np.asarray(vec[4:7]) - self.trail[-1]) > 1.0:
            self.trail.append(np.asarray(vec[4:7]))
        return True

    @_locked
    def on_driver_tcp(self, x_m, y_m, z_m, now=None):
        self.driver = (x_m * 1000.0, y_m * 1000.0, z_m * 1000.0, time.monotonic() if now is None else now)

    # ---- settings --------------------------------------------------------------------------------------------
    def _reset_derived(self):
        self.history.clear()
        self.trail.clear()

    @_locked
    def set_params(self, params):
        if params != self.params:
            self.params = params
            self._reset_derived()

    @_locked
    def set_j3_mode(self, mode):
        if mode != self.j3_mode:
            self.j3_mode = mode
            self.q = None           # the incoming values mean something else now; wait for the next message
            self.reference_q = None
            self._reset_derived()

    @_locked
    def set_units(self, units):
        if units != self.units:
            self.units = units
            self.q = None
            self.reference_q = None
            self._reset_derived()

    @_locked
    def set_joint_names(self, names):
        self.joint_names = [n for n in names if n]
        self.q = None
        self.reference_q = None

    @_locked
    def set_frozen(self, frozen, now=None):
        if frozen and not self.frozen:
            self._frozen_snapshot = self.snapshot(now)
        self.frozen = frozen and self._frozen_snapshot is not None

    @_locked
    def set_reference(self):
        self.reference_q = self.q

    @_locked
    def clear_trail(self):
        self.trail.clear()

    @_locked
    def align_to_driver(self):
        """Fit dx, dz so that the model reproduces the driver's TCP at the current posture."""
        if self.q is None or self.driver is None:
            return False
        j1, j2, theta3, _ = self.q
        x, y, z, _ = self.driver
        rho = x * math.cos(j1) + y * math.sin(j1)
        self.set_params(offsets_from_reference(self.params, j2, theta3, rho, z))
        return True

    # ---- output ----------------------------------------------------------------------------------------------
    def _vec(self, q):
        j1, j2, theta3, j4 = q
        pose = forward(self.params, j1, j2, theta3, j4)
        j3 = theta3 - j2 if self.j3_mode == J3_RELATIVE else theta3
        return np.array([math.degrees(j1), math.degrees(j2), math.degrees(j3), math.degrees(j4),
                         pose.x, pose.y, pose.z, math.degrees(pose.yaw)])

    @_locked
    def rate(self, now=None):
        now = time.monotonic() if now is None else now
        recent = [t for t in self.stamps if now - t <= 1.0]
        if len(recent) < 2 or recent[-1] == recent[0]:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0])

    @_locked
    def age(self, now=None):
        """Seconds since the last joint message, or None if there has been none."""
        now = time.monotonic() if now is None else now
        return None if not self.stamps else now - self.stamps[-1]

    @_locked
    def snapshot(self, now=None):
        if self.frozen:
            return self._frozen_snapshot
        if self.q is None:
            return None
        now = time.monotonic() if now is None else now
        j1, j2, theta3, j4 = self.q
        pose = forward(self.params, j1, j2, theta3, j4)
        vec = self._vec(self.q)
        reference = self._vec(self.reference_q if self.reference_q is not None else self.q)

        speed = np.zeros(8)
        if len(self.history) >= 2:
            t_last, v_last = self.history[-1]
            t_first, v_first = next((t, v) for t, v in self.history if t_last - t <= SPEED_WINDOW)
            if t_last - t_first >= 0.04:
                speed = _wrapped_difference(v_last, v_first) / (t_last - t_first)

        driver = None
        if self.driver is not None and now - self.driver[3] <= DRIVER_MAX_AGE:
            driver = self.driver[:3]
        j3 = theta3 - j2 if self.j3_mode == J3_RELATIVE else theta3
        return Snapshot(t=now, j=(j1, j2, j3, j4), theta3=theta3, pose=pose, matrix=homogeneous(pose), vec=vec,
                        delta=_wrapped_difference(vec, reference), speed=speed, positions=dict(self.positions),
                        driver=driver)

    @_locked
    def trail_points(self):
        return list(self.trail)

    def with_params(self, **changes):
        return replace(self.params, **changes)
