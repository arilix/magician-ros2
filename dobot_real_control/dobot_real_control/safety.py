"""Protection for slider commands to the real Dobot Magician (pure numpy/math: no ROS, no robot).

Joint conventions: a command is q = (J1, J2, J3, J4) in radians with J3 *relative* to the rear arm (URDF, /joint_states);
the robot's own API uses theta3 = J2 + J3 measured from the horizontal, in degrees.

Two sets of ranges:
  * hard ranges  (`limits_deg`, `theta3_abs_deg`): what the stack's trajectory validator accepts. The arm being outside
    them is a reason not to move at all (e.g. the folded rest pose after power-up).
  * safe ranges  (`safe_limits_deg`, `safe_theta3_deg`, shrunk by `margin_deg`): what the safety mode lets a command
    reach. They keep every joint, the base above all, away from its mechanical stop: a servo driven into its stop can
    strip the gear. Published ranges of the Magician differ between sources (base 90 to 135 deg, rear arm 0..85 or -5..90,
    end rotation 90 to 140 deg), so the defaults are the narrowest of them. They are meant to be widened by the user
    (config/safety.yaml) once the stops of the actual unit are known.

What it protects against, and why it is needed:
  * The stack's validator only compares the target with ranges, with wide ranges, and its collision check is commented
    out in the code. -> clamp() keeps every moved joint inside the safe ranges; limit_path() stops a joint-space move
    at the last point where the gripper tip is `clearance` above the table.
  * A joint that is already outside the safe range (dragged there by hand) may only move back in: clamp(present=...)
    never lets a joint go further out.
"""
import math
from dataclasses import dataclass

from dobot_visualization_tools_v2.kinematics import ArmParams, forward

HARD_LIMITS_DEG = ((-125.0, 125.0), (-5.0, 90.0), (-15.0, 70.0), (-150.0, 150.0))      # config/axis_limits.yaml of the stack
HARD_THETA3_DEG = (-15.0, 70.0)
SAFE_LIMITS_DEG = ((-90.0, 90.0), (0.0, 85.0), (-15.0, 70.0), (-90.0, 90.0))           # J1, J2, J3 (relative), J4
SAFE_THETA3_DEG = (-10.0, 70.0)


@dataclass(frozen=True)
class Safety:
    params: ArmParams                                   # TCP = the gripper tip (dz = depth of the tip below the flange)
    table_z: float                                      # height of the table in the base frame [mm] (negative)
    clearance: float = 15.0                             # mm the tip must stay above the table
    limits_deg: tuple = HARD_LIMITS_DEG                 # hard ranges
    theta3_abs_deg: tuple = HARD_THETA3_DEG
    safe_limits_deg: tuple = SAFE_LIMITS_DEG            # safe ranges (before the margin)
    safe_theta3_deg: tuple = SAFE_THETA3_DEG
    margin_deg: float = 2.0                             # extra distance kept to the ends of the safe ranges
    samples: int = 60                                   # points checked along a move


def pairs(flat):
    """[a0, b0, a1, b1, ...] -> ((a0, b0), (a1, b1), ...): the flat form is what a ROS parameter array holds."""
    values = [float(v) for v in flat]
    if len(values) % 2:
        raise ValueError(f'expected pairs of numbers, got {len(values)} values')
    return tuple((values[i], values[i + 1]) for i in range(0, len(values), 2))


def theta3_abs(q):
    return q[1] + q[2]


def safe_bounds_deg(safety):
    """Ranges of J1..J4 (J3 relative) a command may reach, in degrees: the safe ranges inside the hard ones, minus the margin."""
    out = []
    for (hlo, hhi), (slo, shi) in zip(safety.limits_deg, safety.safe_limits_deg):
        lo, hi = max(hlo, slo) + safety.margin_deg, min(hhi, shi) - safety.margin_deg
        if lo >= hi:
            raise ValueError(f'empty safe range {lo:g}..{hi:g}: check the limits and the margin')
        out.append((lo, hi))
    return tuple(out)


def safe_theta3_bounds_deg(safety):
    lo = max(safety.theta3_abs_deg[0], safety.safe_theta3_deg[0]) + safety.margin_deg
    hi = min(safety.theta3_abs_deg[1], safety.safe_theta3_deg[1]) - safety.margin_deg
    if lo >= hi:
        raise ValueError(f'empty safe range for theta3 {lo:g}..{hi:g}')
    return lo, hi


def violations(safety, q, safe=False):
    """Human-readable list of the ranges the pose q (radians) is outside of (empty = inside everything).

    By default against the hard ranges (what the stack accepts); safe=True against the safe ranges including the margin.
    """
    if safe:
        ranges, theta_range = safe_bounds_deg(safety), safe_theta3_bounds_deg(safety)
    else:
        ranges, theta_range = safety.limits_deg, safety.theta3_abs_deg
    # hard ranges are strict, like the validator's comparisons; the safe ones include their end (clamp() lands on it)
    def inside(value, lo, hi):
        return lo - 1e-6 <= value <= hi + 1e-6 if safe else lo < value < hi

    names = ('J1', 'J2', 'J3 (relative)', 'J4')
    problems = []
    for name, value, (lo, hi) in zip(names, q, ranges):
        degrees = math.degrees(value)
        if not inside(degrees, lo, hi):
            problems.append(f'{name} = {degrees:.1f} deg (allowed {lo:g} .. {hi:g})')
    theta = math.degrees(theta3_abs(q))
    if not inside(theta, *theta_range):
        problems.append(f'theta3 = J2 + J3 = {theta:.1f} deg (allowed {theta_range[0]:g} .. {theta_range[1]:g})')
    return problems


def clamp(safety, q, moved=(True, True, True, True), present=None):
    """q with the joints flagged in `moved` brought inside the safe ranges; the others are left untouched.

    The ranges are J1, J4 and the box J2 x J3 (relative) cut by the strip theta3 = J2 + J3; the strip and the box interact
    (J2 = 89 would need J3 >= -15 and so theta3 >= 74), so J2 and J3 are projected alternately onto the box and the strip
    until both hold. Joints that were not moved stay exactly as they are, so that a slider the operator did not touch
    never causes motion.

    present: the present pose. A joint that already is outside its safe range may stay where it is or move back in, but
    not go further out (the range is widened to include the present value).
    """
    bounds = [list(b) for b in safe_bounds_deg(safety)]
    t_lo, t_hi = safe_theta3_bounds_deg(safety)
    t_lo, t_hi = math.radians(t_lo), math.radians(t_hi)
    if present is not None:
        for i, value in enumerate(present):
            degrees = math.degrees(value)
            bounds[i][0], bounds[i][1] = min(bounds[i][0], degrees), max(bounds[i][1], degrees)
        theta = theta3_abs(present)
        t_lo, t_hi = min(t_lo, theta), max(t_hi, theta)
    out = list(q)
    for i in (0, 3):
        if moved[i]:
            out[i] = min(max(out[i], math.radians(bounds[i][0])), math.radians(bounds[i][1]))
    weights = (1.0 if moved[1] else 0.0, 1.0 if moved[2] else 0.0)
    if sum(weights) == 0.0:
        return tuple(out)
    for _ in range(60):
        for i in (1, 2):
            if moved[i]:
                out[i] = min(max(out[i], math.radians(bounds[i][0])), math.radians(bounds[i][1]))
        theta = out[1] + out[2]
        excess = min(max(theta, t_lo), t_hi) - theta
        if abs(excess) < 1e-12:
            break
        out[1] += excess * weights[0] / sum(weights)
        out[2] += excess * weights[1] / sum(weights)
    return tuple(out)


def tip_z(safety, q):
    """Height of the gripper tip in the base frame [mm]."""
    return forward(safety.params, q[0], q[1], theta3_abs(q), q[3]).z


def floor_z(safety, q_from):
    """Lowest height the tip may reach: table + clearance, or the present height when the arm is already lower
    (it may then still move up or sideways, never further down)."""
    return min(safety.table_z + safety.clearance, tip_z(safety, q_from))


def limit_path(safety, q_from, q_to):
    """Stops the straight joint-space move q_from -> q_to where the tip would go below the floor.

    Returns (q, fraction): the last safe point (q_to itself when the whole move is safe) and its fraction of the move.
    """
    floor = floor_z(safety, q_from) - 1e-6

    def safe(s):
        return tip_z(safety, [a + s * (b - a) for a, b in zip(q_from, q_to)]) >= floor

    n = safety.samples
    for k in range(1, n + 1):
        if not safe(k / n):
            lo, hi = (k - 1) / n, k / n                    # the last safe sample and the first unsafe one
            for _ in range(12):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if safe(mid) else (lo, mid)
            return tuple(a + lo * (b - a) for a, b in zip(q_from, q_to)), lo
    return tuple(q_to), 1.0


def to_api_degrees(q):
    """Target of the PTP action (motion type MOVJ_ANGLE): theta1, theta2, theta3 (absolute), theta4 in degrees."""
    return [math.degrees(q[0]), math.degrees(q[1]), math.degrees(theta3_abs(q)), math.degrees(q[3])]
