import math

import pytest
from dobot_visualization_tools_v2.kinematics import ArmParams, forward

from dobot_real_control import safety as sf

TIP = -104.84
S = sf.Safety(ArmParams(dz=TIP), table_z=-131.305, clearance=15.0)
rad = math.radians


def q_deg(a, b, c, d=0.0):
    return (rad(a), rad(b), rad(c), rad(d))


def test_tip_height_matches_forward_kinematics():
    q = q_deg(10, 30, 20, 5)
    assert sf.tip_z(S, q) == pytest.approx(forward(ArmParams(dz=TIP), rad(10), rad(30), rad(50), rad(5)).z)


def test_to_api_degrees_converts_j3_to_absolute():
    api = sf.to_api_degrees(q_deg(10, 30, 20, -5))
    assert api == pytest.approx([10.0, 30.0, 50.0, -5.0])


def test_violations_empty_inside_and_rest_pose_reported():
    assert sf.violations(S, q_deg(0, 30, 20, 0)) == []
    rest = sf.violations(S, q_deg(0, -4.76, 99.1, 0))           # folded pose after power-up (theta3 = 94.3 deg)
    assert any('J3' in p for p in rest) and any('theta3' in p for p in rest)


def test_violations_theta3_sum_limit():
    # every single joint inside its range, but theta3 = J2 + J3 = 80 > 70
    problems = sf.violations(S, q_deg(0, 60, 20, 0))
    assert problems and all('theta3' in p for p in problems)


def test_clamp_keeps_moved_joints_strictly_inside_and_others_untouched():
    q = (rad(200), rad(100), rad(0.123), rad(-200))
    out = sf.clamp(S, q, moved=(True, True, False, True))
    assert not sf.violations(S, out) or all('J3' in p or 'theta3' in p for p in sf.violations(S, out))
    assert math.degrees(out[0]) < 125 and math.degrees(out[1]) < 90 and math.degrees(out[3]) > -150
    full = sf.clamp(S, (rad(200), rad(100), rad(100), rad(-200)))
    assert sf.violations(S, full) == []
    keep = sf.clamp(S, (rad(10), rad(20), rad(30), rad(40)), moved=(False,) * 4)
    assert keep == (rad(10), rad(20), rad(30), rad(40))


def test_clamp_theta3_sum():
    out = sf.clamp(S, q_deg(0, 60, 20, 0))
    assert sf.violations(S, out) == []
    assert math.degrees(out[1] + out[2]) < 70


def test_limit_path_passes_a_safe_move_unchanged():
    a, b = q_deg(0, 30, 10), q_deg(40, 35, 15)
    assert sf.tip_z(S, a) > -131.305 + 15 and sf.tip_z(S, b) > -131.305 + 15
    out, fraction = sf.limit_path(S, a, b)
    assert fraction == 1.0 and out == tuple(b)


def test_limit_path_stops_before_the_table():
    a, b = q_deg(0, 20, 10), q_deg(0, 85, 60)
    assert sf.tip_z(S, b) < -131.305 + 15              # the target itself is too low
    out, fraction = sf.limit_path(S, a, b)
    assert 0.0 < fraction < 1.0
    assert sf.tip_z(S, out) >= -131.305 + 15 - 0.5
    assert sf.tip_z(S, out) <= -131.305 + 15 + 3.0     # it goes as far as it may, not much shorter


def test_limit_path_allows_moving_up_from_below_the_floor_but_not_further_down():
    low = q_deg(0, 80, 40)
    assert sf.tip_z(S, low) < -131.305 + 15
    up = q_deg(0, 40, 20)
    out, fraction = sf.limit_path(S, low, up)
    assert fraction == 1.0
    down = q_deg(0, 85, 45)
    out, fraction = sf.limit_path(S, low, down)
    assert sf.tip_z(S, out) >= sf.tip_z(S, low) - 1e-3


def test_clamp_random_targets_always_end_up_inside_every_range():
    import random
    rng = random.Random(7)
    for _ in range(2000):
        q = tuple(rad(rng.uniform(-300, 300)) for _ in range(4))
        assert sf.violations(S, sf.clamp(S, q), safe=True) == [], q


def test_clamp_with_only_j2_moved_never_changes_the_other_joints():
    q = (rad(10), rad(95), rad(30), rad(-20))
    out = sf.clamp(S, q, moved=(False, True, False, False))
    assert out[0] == q[0] and out[2] == q[2] and out[3] == q[3]
    assert sf.violations(S, out) == []


def test_default_safe_ranges_are_inside_the_hard_ones_with_a_margin():
    bounds = sf.safe_bounds_deg(S)
    assert bounds[0] == (-88.0, 88.0) and bounds[1] == (2.0, 83.0) and bounds[3] == (-88.0, 88.0)
    assert bounds[2] == (-13.0, 68.0)
    assert sf.safe_theta3_bounds_deg(S) == (-8.0, 68.0)


def test_base_never_reaches_the_stop():
    for target in (95, 110, 125, 300, -95, -125):
        out = sf.clamp(S, (rad(target), rad(30), rad(20), 0.0), moved=(True, False, False, False))
        assert abs(math.degrees(out[0])) <= 88.0 + 1e-9, target


def test_safe_violations_are_stricter_than_hard_ones():
    q = q_deg(100, 30, 20, 0)                         # inside the validator's range, beyond the safe range of the base
    assert sf.violations(S, q) == []
    assert sf.violations(S, q, safe=True) and 'J1' in sf.violations(S, q, safe=True)[0]


def test_a_joint_outside_the_safe_range_may_only_move_back_in():
    present = q_deg(100, 30, 20, 0)                   # the base was dragged by hand beyond the safe range
    further = sf.clamp(S, q_deg(120, 30, 20, 0), moved=(True, False, False, False), present=present)
    assert math.degrees(further[0]) == pytest.approx(100.0)
    back = sf.clamp(S, q_deg(40, 30, 20, 0), moved=(True, False, False, False), present=present)
    assert math.degrees(back[0]) == pytest.approx(40.0)
    toward = sf.clamp(S, q_deg(95, 30, 20, 0), moved=(True, False, False, False), present=present)
    assert math.degrees(toward[0]) == pytest.approx(95.0)


def test_wider_safe_ranges_can_be_configured():
    wide = sf.Safety(ArmParams(dz=TIP), table_z=-131.305, safe_limits_deg=((-120, 120), (-5, 90), (-15, 70), (-150, 150)))
    out = sf.clamp(wide, (rad(130), rad(30), rad(20), 0.0), moved=(True, False, False, False))
    assert math.degrees(out[0]) == pytest.approx(118.0)


def test_empty_safe_range_is_an_error():
    bad = sf.Safety(ArmParams(dz=TIP), table_z=-131.305, safe_limits_deg=((-1, 1), (0, 85), (-15, 70), (-90, 90)))
    with pytest.raises(ValueError):
        sf.safe_bounds_deg(bad)
