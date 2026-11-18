"""Stage 1 physical ports and bookkeeping; no filter or hybrid-policy claim."""

import hashlib

import mujoco
import numpy as np
import pytest

from kuka_table_sim import Simulation, TimingConfig, load_model
from kuka_table_sim.dual_ledger import (
    DualLedger,
    DualLedgerObserver,
    KnownHumanForce,
    LedgerConfig,
)
from kuka_table_sim.holding import HoldingController
from kuka_table_sim.scenarios import make_force_sim
from kuka_table_sim.scene import ArmIndex


def _balances(ledger):
    return np.array([ledger.state.E_c, ledger.state.B_H, ledger.state.b_E])


def test_dual_ledger_actual_power_and_credit_identity():
    ledger = DualLedger(LedgerConfig(E_c0=3.0, E_min=1.0, B_H0=0.1, H_cap=None))
    ledger.settle(0.2, P_a=1.0, p_H=0.2, c_T=0.2, c_R=0.1,
                  D_T_lower=0.2, D_R=0.1)
    assert ledger.state.E_c == pytest.approx(3.0 + 0.2 * (0.2 + 0.1 - 1.0))
    assert ledger.state.B_H == pytest.approx(0.1 - 0.2 * 0.2)
    assert ledger.state.b_E == pytest.approx(ledger.state.E_c - 1.0)
    np.testing.assert_allclose(ledger.closure(), [0.0, 0.0], atol=1e-14, rtol=0)


@pytest.mark.parametrize("p_H", [0.3, -0.3])
def test_human_work_sign_is_outgoing_positive(p_H):
    ledger = DualLedger(LedgerConfig(B_H0=0.5, H_cap=None))
    before = ledger.state.B_H
    ledger.settle(0.1, P_a=0.0, p_H=p_H)
    assert ledger.state.B_H - before == pytest.approx(-0.1 * p_H)
    assert (ledger.state.B_H < before) == (p_H > 0)


def test_optional_upper_spill_is_physical_accounting_not_floor_clipping():
    ledger = DualLedger(LedgerConfig(E_c0=4.0, E_min=1.0, E_cap=5.0,
                                     B_H0=0.05, H_cap=0.1))
    row = ledger.settle(1.0, P_a=-2.0, p_H=-0.08)
    assert ledger.state.E_c == pytest.approx(5.0)
    assert ledger.state.B_H == pytest.approx(0.1)
    assert row["spill_E_J"] == pytest.approx(1.0)
    assert row["spill_H_J"] == pytest.approx(0.03)
    assert ledger.state.E_c - 4.0 + row["spill_E_J"] == pytest.approx(2.0)
    assert ledger.state.B_H - 0.05 + row["spill_H_J"] == pytest.approx(0.08)
    np.testing.assert_allclose(ledger.closure(), [0.0, 0.0], atol=1e-14, rtol=0)


def test_bottom_is_never_clipped_or_reset():
    ledger = DualLedger(LedgerConfig(E_c0=1.1, E_min=1.0, B_H0=0.01, H_cap=None))
    ledger.settle(1.0, P_a=0.2, p_H=0.02)
    assert ledger.state.E_c == pytest.approx(0.9)
    assert ledger.state.b_E == pytest.approx(-0.1)
    assert ledger.state.B_H == pytest.approx(-0.01)


@pytest.mark.parametrize("credit", [
    {"c_T": -0.01, "D_T_lower": 1.0},
    {"c_T": 0.11, "D_T_lower": 0.1},
    {"c_R": -0.01, "D_R": 1.0},
    {"c_R": 0.11, "D_R": 0.1},
])
def test_invalid_dissipation_credit_is_rejected_atomically(credit):
    ledger = DualLedger(LedgerConfig())
    before = _balances(ledger)
    with pytest.raises(ValueError):
        ledger.settle(0.1, P_a=0.0, p_H=0.0, **credit)
    np.testing.assert_array_equal(_balances(ledger), before)


def test_paid_refill_conserves_total_budget_and_respects_reserve_and_cap():
    ledger = DualLedger(LedgerConfig(E_c0=1.2, E_min=1.0, B_H0=0.01, H_cap=0.1))
    initial_sum = ledger.state.b_E + ledger.state.B_H
    ledger.paid_refill(0.04, termination_reserve_J=0.1)
    assert ledger.state.E_c == pytest.approx(1.16)
    assert ledger.state.B_H == pytest.approx(0.05)
    assert ledger.state.b_E + ledger.state.B_H == pytest.approx(initial_sum)
    np.testing.assert_allclose(ledger.closure(), [0.0, 0.0], atol=1e-14, rtol=0)
    for amount, reserve in [(0.03, 0.14), (0.06, 0.0), (-0.01, 0.0)]:
        before = _balances(ledger)
        with pytest.raises(ValueError):
            ledger.paid_refill(amount, termination_reserve_J=reserve)
        np.testing.assert_array_equal(_balances(ledger), before)


def _moving_sim():
    sim = make_force_sim(record=False)
    sim.data.qvel[:] = [0.12, -0.09, 0.08, 0.04, -0.03, 0.06, 0.02]
    mujoco.mj_forward(sim.model, sim.data)
    return sim


def test_known_non_ee_point_uses_current_body_pose_and_generalized_work():
    sim = _moving_sim()
    body, local = "link5", np.array([0.0, 0.04, 0.12])
    force = np.array([1.25, -0.75, 0.5])
    seen = {}

    def prescribed(t, point, velocity):
        seen.update(t=t, point=point.copy(), velocity=velocity.copy())
        return force.copy()

    channel = KnownHumanForce(sim, prescribed, body=body, local=local)
    baseline = sim.data.qfrc_applied.copy()
    channel.apply(0.125, sim.data)
    bid = sim.model.body(body).id
    expected_point = sim.data.xpos[bid] + sim.data.xmat[bid].reshape(3, 3) @ local
    jac = np.zeros((3, sim.model.nv))
    mujoco.mj_jac(sim.model, sim.data, jac, None, expected_point, bid)
    expected_velocity = jac @ sim.data.qvel
    np.testing.assert_allclose(seen["point"], expected_point, atol=1e-14, rtol=0)
    np.testing.assert_allclose(seen["velocity"], expected_velocity, atol=1e-14, rtol=0)
    np.testing.assert_allclose(sim.data.qfrc_applied - baseline, jac.T @ force,
                               atol=1e-14, rtol=0)
    assert np.linalg.norm(expected_point - sim.data.site_xpos[sim.model.site("tcp").id]) > 0.05
    assert force @ expected_velocity == pytest.approx(
        (sim.data.qfrc_applied - baseline) @ sim.data.qvel, abs=1e-14)
    assert seen["t"] == 0.125


@pytest.mark.parametrize("opposing", [True, False])
def test_prescribed_known_link_force_settles_signed_human_work(opposing):
    sim = _moving_sim()
    body, local = "link5", np.array([0.0, 0.04, 0.12])
    bid = sim.model.body(body).id
    point = sim.data.xpos[bid] + sim.data.xmat[bid].reshape(3, 3) @ local
    jac = np.zeros((3, sim.model.nv))
    mujoco.mj_jac(sim.model, sim.data, jac, None, point, bid)
    velocity = jac @ sim.data.qvel
    assert np.linalg.norm(velocity) > 1e-3
    force = (-1.0 if opposing else 1.0) * 2.0 * velocity / np.linalg.norm(velocity)
    human = KnownHumanForce(sim, lambda t, point, velocity: force.copy(), body=body, local=local)
    observer = DualLedgerObserver(sim, config=LedgerConfig(B_H0=0.05, H_cap=None), human=human)
    sim.power_observer = observer
    sim.disturbance = human.apply
    observer.on_reset(sim)
    sim.advance(4)
    rows = observer.arrays()
    assert np.all(rows["p_H"] > 0) if opposing else np.all(rows["p_H"] < 0)
    assert rows["B_H"][-1] == pytest.approx(
        0.05 - np.sum(rows["p_H"]) * sim.timing.timestep, abs=1e-14)
    assert np.max(np.abs(rows["power_identity_error"])) < 1e-12


def test_observer_preserves_nominal_contact_trajectory_bitwise_and_human_is_inactive():
    final = []
    observed = None
    for enabled in [False, True]:
        sim = make_force_sim(record=False)
        if enabled:
            observed = DualLedgerObserver(sim, config=LedgerConfig())
            sim.power_observer = observed
            observed.on_reset(sim)
        sim.advance(sim.steps_for(12.0))
        final.append((sim.data.qpos.copy(), sim.data.qvel.copy(), sim.data.ctrl.copy(),
                      float(sim.data.time), int(sim.data.ncon)))
    for a, b in zip(final[0], final[1]):
        np.testing.assert_array_equal(a, b)
    assert final[1][-1] > 0, "untouched nominal smoke must exercise real task contact"
    rows = observed.arrays()
    np.testing.assert_array_equal(rows["p_H"], np.zeros_like(rows["p_H"]))
    np.testing.assert_array_equal(rows["B_H"], np.full_like(rows["B_H"], 0.05))
    np.testing.assert_allclose(rows["P_a"], np.sum(rows["tau_a"] * rows["qvel"], axis=1),
                               atol=1e-12, rtol=0)
    assert np.max(np.abs(rows["ledger_error"])) < 1e-10
    assert np.max(np.abs(rows["dynamic_power_residual"])) < 1e-9
    # Native-contact storage/dissipation is unverified. This checks the ROBOT
    # mechanical energy balance with measured signed contact work, not contact
    # passivity. The 5 mJ envelope is a discrete dt=0.25 ms integration limit.
    assert np.max(np.abs(rows["robot_balance_residual"])) < 0.005


def test_actual_actuator_power_uses_mujoco_clipping_not_requested_torque():
    timing = TimingConfig()
    model = load_model(timing)
    arm = ArmIndex.from_model(model)

    class RawTorqueController(HoldingController):
        def compute(self, data):
            self.tau_cmd = np.full(7, 1e6)
            return self.tau_cmd.copy()

    controller = RawTorqueController(arm, np.zeros(7), np.zeros(7))
    sim = Simulation(model, timing, controller)
    sim.data.qvel[:] = [0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, sim.data)
    observer = DualLedgerObserver(sim, config=LedgerConfig())
    sim.power_observer = observer
    observer.on_reset(sim)
    sim.step()
    rows = observer.arrays()
    assert np.max(np.abs(rows["tau_requested"] - rows["tau_a"])) > 1e5
    np.testing.assert_allclose(rows["tau_a"][0], arm.torque_limit, atol=1e-12, rtol=0)
    assert rows["P_a"][0] == pytest.approx(arm.torque_limit[0] * 0.01, abs=1e-12)
    assert rows["P_a"][0] != pytest.approx(np.dot(rows["tau_requested"][0], rows["qvel"][0]))


def test_normal_contact_predictor_offset_is_isolated_and_hashes_actual_parameters():
    sim = make_force_sim(record=False)
    pair = sim.model.pair("tip_tabletop").id
    plant_solref = sim.model.pair_solref.copy()
    plant_friction = sim.model.pair_friction.copy()
    plant_solreffriction = sim.model.pair_solreffriction.copy()
    matched = DualLedgerObserver(sim, predictor_normal_time_scale=1.0)
    mismatch = DualLedgerObserver(sim, predictor_normal_time_scale=1.05)
    expected_mismatch = plant_solref.copy()
    expected_mismatch[pair, 0] *= 1.05
    np.testing.assert_array_equal(matched.predictor.model.pair_solref, plant_solref)
    np.testing.assert_array_equal(mismatch.predictor.model.pair_solref, expected_mismatch)
    np.testing.assert_array_equal(sim.model.pair_solref, plant_solref)
    np.testing.assert_array_equal(sim.model.pair_friction, plant_friction)
    np.testing.assert_array_equal(sim.model.pair_solreffriction, plant_solreffriction)
    assert matched.predictor.model is not sim.model
    assert mismatch.predictor.model is not sim.model
    expected_hashes = [hashlib.sha256(
        plant_friction[pair].tobytes() + solref.tobytes() + plant_solreffriction.tobytes()
    ).hexdigest() for solref in [plant_solref, expected_mismatch]]
    assert matched.predictor.parameter_hash == expected_hashes[0]
    assert mismatch.predictor.parameter_hash == expected_hashes[1]
    assert expected_hashes[0] != expected_hashes[1]
