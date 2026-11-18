import numpy as np
import pytest
import mujoco

from kuka_table_sim.circular_reference import CircleConfig, make_circle_sim
from kuka_table_sim.recover_reference import (
    C2ForceRamp, CircleRecoveryReference, RecoverCircularForceController,
    RecoveryConfig, circle_state, tcp_kinematics,
)


def reference(**kwargs):
    return CircleRecoveryReference(np.array([.4, -.1, .7]), CircleConfig(orientation_rad=.3),
        2., .8, np.array([.38, -.11, .72]), np.array([.003, -.002, -.001]),
        np.array([.01, -.02, .03]), 2.5, phase_start=1.8, **kwargs)


def test_cartesian_connector_starts_at_measured_state_and_meets_exact_circle():
    r = reference()
    start = r.sample(r.t0)
    np.testing.assert_allclose(start.position, [.38, -.11, .72], atol=1e-14)
    np.testing.assert_allclose(start.velocity, [.003, -.002, -.001], atol=1e-14)
    np.testing.assert_allclose(start.acceleration, [.01, -.02, .03], atol=1e-14)
    endpoint = r.sample(r.t_end)
    expected = circle_state(r.origin, r.circle, 2.5, 2*np.pi/r.circle.period_s, 0.)
    for value, exact in zip((endpoint.position, endpoint.velocity, endpoint.acceleration), expected):
        np.testing.assert_allclose(value, exact, atol=1e-14)
    left = r.sample(r.t_end-1e-8)
    for name in ("position", "velocity", "acceleration"):
        np.testing.assert_allclose(getattr(left, name), getattr(endpoint, name), atol=1e-7)
    assert start.mode == "Connector" and endpoint.mode == "Track"


def test_phase_clock_inherits_rate_and_acceleration_without_legacy_restart():
    r = reference(rate_end=.7, accel_end=.2)
    endpoint, after = r.sample(r.t_end), r.sample(r.t_end+.3)
    assert endpoint.phase == pytest.approx(2.5)
    assert endpoint.phase_rate == pytest.approx(.7)
    assert endpoint.phase_accel == pytest.approx(.2)
    assert after.phase == pytest.approx(2.5+.7*.3+.5*.2*.3**2)
    assert after.phase_rate == pytest.approx(.7+.2*.3)
    assert after.phase_accel == pytest.approx(.2)
    before = r.sample(r.t_end-1e-8)
    assert before.phase_rate == pytest.approx(endpoint.phase_rate, abs=1e-7)
    assert before.phase_accel == pytest.approx(endpoint.phase_accel, abs=1e-6)


def test_circle_chain_rule_for_nonzero_phase_acceleration():
    origin, c, p, rate, accel = np.array([.5, 0., .7]), CircleConfig(), 1.2, .8, -.3
    x, v, a = circle_state(origin, c, p, rate, accel)
    h = 1e-4
    xp = circle_state(origin, c, p+rate*h+.5*accel*h*h, rate+accel*h, accel)[0]
    xm = circle_state(origin, c, p-rate*h+.5*accel*h*h, rate-accel*h, accel)[0]
    np.testing.assert_allclose((xp-xm)/(2*h), v, atol=1e-10)
    np.testing.assert_allclose((xp-2*x+xm)/(h*h), a, atol=1e-8)


def test_c2_force_target_matches_moving_nominal_value_and_derivatives():
    r = reference(rate_end=.7, accel_end=.2)
    f = C2ForceRamp(r, 10., .3, 1.1, 1.2, start_rate=.04, start_accel=-.03)
    np.testing.assert_allclose(f.sample(r.t0), [1.2, .04, -.03], atol=1e-14)
    end = r.t0+1.1
    np.testing.assert_allclose(f.sample(end), f.nominal(end), atol=1e-14)
    np.testing.assert_allclose(f.sample(end-1e-8), f.sample(end), atol=1e-5)
    h = 1e-4
    p, v, a = f.sample(end+.2)
    assert (f.sample(end+.2+h)[0]-f.sample(end+.2-h)[0])/(2*h) == pytest.approx(v, abs=1e-8)
    assert (f.sample(end+.2+h)[0]-2*p+f.sample(end+.2-h)[0])/(h*h) == pytest.approx(a, abs=1e-6)


@pytest.mark.parametrize("kwargs", [dict(connector_duration_s=0.), dict(force_ramp_s=-1.),
                                         dict(normal_blend_s=float("nan"))])
def test_invalid_recovery_times_rejected(kwargs):
    with pytest.raises(ValueError):
        RecoveryConfig(**kwargs)


def test_adapter_is_opt_in_and_does_not_reset_physical_or_legacy_state():
    sim = make_circle_sim(record=False)
    previous = sim.controller
    previous.f_int, previous.tan_int[0], previous.rot_int[0] = 1., .001, .002
    before = [sim.data.qpos.copy(), sim.data.qvel.copy(), sim.data.ctrl.copy()]
    time = float(sim.data.time)
    actual = tcp_kinematics(sim.model, sim.data, previous.tcp)
    adapter = RecoverCircularForceController.from_controller(previous, sim.data, contact_present=False)
    assert type(previous).__name__ == "CircularForceController"
    assert previous.f_int == 1. and previous.tan_int[0] == .001 and previous.rot_int[0] == .002
    assert adapter.f_int == 0. and not np.any(adapter.tan_int) and not np.any(adapter.rot_int)
    for old, current in zip(before, [sim.data.qpos, sim.data.qvel, sim.data.ctrl]):
        np.testing.assert_array_equal(old, current)
    assert sim.data.time == time
    for expected, measured in zip(actual, adapter.recovery_entry):
        np.testing.assert_array_equal(expected, measured)
    assert adapter.recovery_status == "NormalApproach"
    torque = adapter.compute(sim.data)
    assert np.all(np.isfinite(torque)) and np.all(abs(torque) <= previous.torque_limit)
    np.testing.assert_allclose(adapter.x_d, actual[0], atol=1e-13)
    np.testing.assert_allclose(adapter.v_d, actual[1], atol=1e-13)
    np.testing.assert_allclose(adapter.a_d, actual[2], atol=1e-13)
    assert adapter.circle_phase_rate == 0.


def test_contact_connector_uses_supplied_actual_state_and_continuous_normal_blend():
    # Contact flag is an explicit reference-unit-test input, not simulated contact evidence.
    sim = make_circle_sim(record=False)
    actual = tcp_kinematics(sim.model, sim.data, sim.controller.tcp)
    adapter = RecoverCircularForceController.from_controller(sim.controller, sim.data,
        contact_present=True, entry_kinematics=actual, config=RecoveryConfig(normal_blend_s=.2))
    adapter.compute(sim.data)
    assert adapter.w_blend == pytest.approx(1.)
    np.testing.assert_allclose(adapter.x_d, actual[0], atol=1e-13)
    np.testing.assert_allclose(adapter.v_d, actual[1], atol=1e-13)
    np.testing.assert_allclose(adapter.a_d, actual[2], atol=1e-13)
    assert adapter.force_reference.sample(sim.data.time)[1:] == pytest.approx((0., 0.))


def test_contact_connector_carries_evaluated_previous_actual_command_acceleration():
    # Isolated native acceleration evaluation, not an integrated study case.
    # A previous held torque is evaluated BEFORE choosing the recovery torque.
    sim = make_circle_sim(record=False)
    sim.data.ctrl[sim.arm.actuator_ids] += np.array([.1, -.1, .03, .02, 0., 0., 0.])
    mujoco.mj_forward(sim.model, sim.data)
    held_actual = sim.data.qfrc_actuator[sim.arm.dof_adr].copy()
    x, v, actual_a = tcp_kinematics(sim.model, sim.data, sim.controller.tcp)
    assert np.linalg.norm(actual_a) > .001
    adapter = RecoverCircularForceController.from_controller(sim.controller, sim.data,
        contact_present=True)
    start = adapter.recovery_reference.sample(sim.data.time)
    np.testing.assert_array_equal(start.position, x)
    np.testing.assert_array_equal(start.velocity, v)
    np.testing.assert_array_equal(start.acceleration, actual_a)
    np.testing.assert_array_equal(sim.data.qfrc_actuator[sim.arm.dof_adr], held_actual)
    # mj_step1 on newly cloned data cannot provide the above acceleration:
    # qacc is an acceleration-stage quantity, not part of kinematic restoration.
    assert not np.allclose(start.acceleration, np.zeros(3))


def test_reference_supports_saved_true_touchdown_jet_not_only_jdot_v():
    # Correct native jet at 14.120 s in the preserved probe2 kinematics; its
    # old reference start_a omitted J*qacc and is intentionally NOT copied.
    x = np.array([.5061944173624564, .001248894336794207, .1589937204054755])
    v = np.array([-.023130688022388022, -.0037109662205224215, -.0023813574220436272])
    a = np.array([.053012960296109815, -.07929117965580586, .0900407455049762])
    r = CircleRecoveryReference([.5486063531982613, 0., x[2]], CircleConfig(),
        14.12, 1.2, x, v, a, 4.18460141457356, phase_start=2.927964353137643)
    start, end = r.sample(r.t0), r.sample(r.t_end)
    for observed, saved in zip((start.position, start.velocity, start.acceleration), (x, v, a)):
        np.testing.assert_allclose(observed, saved, atol=1e-14)
    left = r.cartesian.sample(r.t_end)
    for polynomial, circle in zip(left, (end.position, end.velocity, end.acceleration)):
        np.testing.assert_allclose(polynomial, circle, atol=1e-13)
