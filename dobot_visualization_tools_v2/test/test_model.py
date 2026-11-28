"""Behaviour of the monitor state: joint picking, conventions, reference, speed, freeze, TCP alignment."""
import math

import numpy as np
import pytest

from dobot_visualization_tools_v2.kinematics import ArmParams, J3_ABSOLUTE, J3_RELATIVE, forward
from dobot_visualization_tools_v2.model import MonitorModel

NAMES = ['magician_joint_1', 'magician_joint_2', 'magician_joint_3', 'magician_joint_4', 'magician_joint_prismatic_l']
Q = (0.4, 0.8, 0.3, -0.5)     # J1, J2, J3 relative, J4 [rad]


def feed(model, q=Q, names=NAMES, t=0.0, extra=(0.0,)):
    return model.on_joint_state(names, [*q, *extra], now=t)


def test_relative_and_absolute_conventions_give_the_same_pose():
    relative = MonitorModel(j3_mode=J3_RELATIVE)
    feed(relative)
    absolute = MonitorModel(j3_mode=J3_ABSOLUTE)
    feed(absolute, (Q[0], Q[1], Q[1] + Q[2], Q[3]))               # the Dobot API reports theta3 from the horizontal
    a, b = relative.snapshot(0.0), absolute.snapshot(0.0)
    assert np.allclose(a.matrix, b.matrix)
    assert a.vec[2] == pytest.approx(math.degrees(Q[2]))           # displayed in its own convention
    assert b.vec[2] == pytest.approx(math.degrees(Q[1] + Q[2]))
    assert b.positions['magician_joint_3'] == pytest.approx(Q[2])  # the URDF drawing always gets the relative value


def test_degrees_are_converted():
    model = MonitorModel(units='deg')
    feed(model, tuple(math.degrees(v) for v in Q))
    assert model.snapshot(0.0).vec[0] == pytest.approx(math.degrees(Q[0]))


def test_joint_names_are_found_among_mimic_and_foreign_joints():
    names = ['magician_joint_mimic_1', 'magician_joint_prismatic_l', 'magician_joint_4', 'magician_joint_3',
             'magician_joint_2', 'magician_joint_1', 'magician_joint_mimic_1_mimic']
    model = MonitorModel()
    assert model.on_joint_state(names, [9.0, 9.0, Q[3], Q[2], Q[1], Q[0], 9.0], now=0.0)
    assert model.q[0] == pytest.approx(Q[0]) and model.q[3] == pytest.approx(Q[3])


def test_explicit_joint_names_and_missing_names():
    model = MonitorModel()
    model.set_joint_names(['a', 'b', 'c', 'd'])
    assert not model.on_joint_state(NAMES, [0.0] * 5)              # not in the message: ignored
    assert model.on_joint_state(['d', 'c', 'b', 'a'], [4.0, 3.0, 2.0, 1.0], now=0.0)
    assert model.q[0] == 1.0 and model.q[3] == 4.0


def test_reference_delta_and_wrapping():
    model = MonitorModel()
    feed(model, (3.0, 0.5, 0.2, 0.0), t=0.0)                       # reference = first sample
    feed(model, (-3.0, 0.5, 0.2, 0.0), t=0.1)                      # J1 crosses +-pi
    delta = model.snapshot(0.1).delta
    assert delta[0] == pytest.approx(math.degrees(-6.0 + 2 * math.pi))     # shortest way round, not -343 deg
    model.set_reference()
    assert np.allclose(model.snapshot(0.1).delta, 0.0)


def test_speed_is_the_derivative_over_a_short_window():
    model = MonitorModel()
    for i in range(30):                                            # J1 moves at 0.5 rad/s, 100 Hz
        feed(model, (0.5 * i * 0.01, 0.5, 0.2, 0.0), t=i * 0.01)
    assert model.snapshot(0.3).speed[0] == pytest.approx(math.degrees(0.5), rel=0.02)
    assert model.rate(0.3) == pytest.approx(100.0, rel=0.02)


def test_freeze_keeps_the_numbers_while_data_goes_on():
    model = MonitorModel()
    feed(model, t=0.0)
    model.set_frozen(True, now=0.0)
    feed(model, (1.0, 1.0, 1.0, 1.0), t=0.5)
    assert model.snapshot(1.0).vec[0] == pytest.approx(math.degrees(Q[0]))
    model.set_frozen(False)
    assert model.snapshot(1.0).vec[0] == pytest.approx(math.degrees(1.0))


def test_cannot_freeze_before_any_data():
    model = MonitorModel()
    model.set_frozen(True)
    assert not model.frozen


def test_align_to_driver_fits_dx_dz_and_cross_check_goes_to_zero():
    model = MonitorModel()
    feed(model, t=0.0)
    truth = forward(ArmParams(dx=59.7, dz=-3.0), Q[0], Q[1], Q[1] + Q[2], Q[3])
    model.on_driver_tcp(truth.x / 1000, truth.y / 1000, truth.z / 1000, now=0.0)
    snap = model.snapshot(0.0)
    assert np.linalg.norm(np.array(snap.driver) - snap.vec[4:7]) > 1.0          # model is off before aligning
    assert model.align_to_driver()
    assert model.params.dx == pytest.approx(59.7) and model.params.dz == pytest.approx(-3.0)
    snap = model.snapshot(0.0)
    assert np.allclose(snap.driver, snap.vec[4:7], atol=1e-9)


def test_driver_tcp_expires():
    model = MonitorModel()
    feed(model, t=0.0)
    model.on_driver_tcp(0.1, 0.0, 0.0, now=0.0)
    assert model.snapshot(0.5).driver is not None
    assert model.snapshot(5.0).driver is None


def test_trail_collects_moving_points_only():
    model = MonitorModel()
    for i in range(20):
        feed(model, (0.0, 0.5, 0.2, 0.0), t=i * 0.01)               # standing still
    assert len(model.trail) == 1
    for i in range(20):
        feed(model, (0.05 * i, 0.5, 0.2, 0.0), t=1 + i * 0.01)
    assert len(model.trail) > 5
    model.clear_trail()
    assert len(model.trail) == 0


def test_changing_the_mode_waits_for_fresh_data():
    model = MonitorModel()
    feed(model)
    model.set_j3_mode(J3_ABSOLUTE)
    assert model.snapshot(0.0) is None


def test_a_fast_stream_can_be_counted_but_processed_less_often():
    model = MonitorModel()
    for i in range(1000):                                          # 1 kHz for one second
        model.count_message(i * 0.001)
        if i % 10 == 0:
            feed_counted = model.on_joint_state(NAMES, [*Q, 0.0], now=i * 0.001, count=False)
            assert feed_counted
    assert model.rate(0.999) == pytest.approx(1000.0, rel=0.01)    # the badge sees every message
    assert len(model.history) <= 2 * 50 + 2                        # only the processed ones feed the history
