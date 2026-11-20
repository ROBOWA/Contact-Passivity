"""Original native Brake certificates for hypothetical PSD hand damping.

Offline input-design diagnostic at an unmodified actual augmented snapshot.
No Track control experiment, dispatch, budget alteration or controller change.
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / 'results/track-compliance/outputs/force_field_v1/advisor_three_pushes'
sys.path.insert(0, str(STUDY / 'execution'))
import mujoco
import numpy as np
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_runtime import RuntimeContactLedger, controller_state_hash
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery, RecoveryConfig
from kuka_table_sim.dual_fast_step import FastSnapshot, snapshot_signature, model_signature
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.force_field import ForceFieldConfig
from kuka_table_sim.continuous_demo import ContinuationCache, state
from kuka_table_sim.spring_hand import SmoothHandAnchor, QuinticAnchor
from kuka_table_sim.oracle_physics import HumanPort


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--profile-phase', choices=['onset', 'actual_plateau'], default='onset')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    source = args.source_root
    meta = json.loads((source / 'preinput_snapshot.json').read_text())
    raw = meta['config'].copy()
    raw['force_field'] = ForceFieldConfig(**raw['force_field'])
    cfg = GridConfig(**raw)
    snap = HybridSnapshot.load(source / 'preinput_snapshot.npz')
    sim = snap.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:] = snap.previous
    with np.load(source / 'preinput_snapshot.npz') as archive:
        ec, bh, emin, ecap, hcap = [float(archive[key]) for key in
                                  ['energy', 'B_H', 'E_min', 'E_cap', 'H_cap']]
    known = CompositeHand.from_dict(meta['hand'])
    paid = PaidRecovery(RecoveryConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,
        target_B_H_J=cfg.B_target_J, no_contact_dwell_s=cfg.no_contact_dwell_s,
        max_contact_gap_s=.0003, eta_E_J=cfg.eta_E_J, eta_H_J=cfg.eta_H_J))
    observer = RuntimeContactLedger(sim, LedgerConfig(ec, emin, bh, ecap, hcap,
        cfg.controller_accounting, cfg.gravity_reference_z,
        native_force_upper_advisory=cfg.native_force_upper_advisory,
        task_dissipation_credit=cfg.task_dissipation_credit,
        task_credit_in_run=cfg.task_credit_in_run), paid, known, carry_previous_known=True)
    sim.power_observer = observer
    sim.disturbance = observer.human.apply
    original = snapshot_signature(state(sim))
    assert original == meta['snapshot_sha256']
    assert controller_state_hash(sim.controller) == meta['controller_sha256']
    assert model_signature(sim.model) == model_signature(
        mujoco.MjModel.from_binary_path(str(source / 'native_model.mjb')))
    now = float(sim.data.time)
    # HybridSnapshot restores integration coordinates, not derived body poses.
    mujoco.mj_kinematics(sim.model, sim.data)
    mujoco.mj_comPos(sim.model, sim.data)
    point, velocity, *_ = HumanPort(sim.model, cfg.human_body, cfg.human_local).sample(
        sim.data, np.zeros(3))
    assert np.linalg.norm(velocity) > 1e-6, 'This probe requires a moving actual source'
    axis = np.array([-.8880214048809864, .036722473075146866, -.45833333333333326])
    baseline = 30 * np.outer(axis, axis)
    active = None
    if args.profile_phase == 'actual_plateau':
        matches = [episode for episode in known.episodes if episode.start <= now < episode.end]
        assert len(matches) == 1
        active = matches[0]
        assert now >= active.start + active.ramp and now < active.start + active.ramp + active.hold
        assert np.array_equal(active.K0, np.zeros((3, 3)))
        assert np.array_equal(active.anchor_fn.initial, active.anchor_fn.final)
        baseline = active.D0.copy()
    results = []

    def evaluate(name, damping):
        # Same smooth future onset as a genuine install, not an instantaneous
        # change to the original snapshot's previous force/torque/history.
        start, ramp, hold = ((active.start, active.ramp, active.hold) if active is not None
                             else (now + .001, .3, 6.))
        anchor_point = active.anchor_fn.initial if active is not None else point
        hand = SmoothHandAnchor(QuinticAnchor(anchor_point, anchor_point, start, 2*ramp+hold),
            np.zeros((3, 3)), damping, start=start, ramp=ramp, hold=hold,
            body=cfg.human_body, local=cfg.human_local)
        program = (CompositeHand(tuple(episode for episode in known.episodes if episode is not active)
                                  + (hand,), body=known.body, local=known.local)
                   if active is not None else known.with_episode(hand))
        cache = ContinuationCache()
        built, failure = cache.build(sim, program, np.empty((0, 7)), cfg)
        row = dict(name=name, D_Ns_m=damping,
            hypothetical_fully_active_same_state_force_N=-damping @ velocity,
            hypothetical_fully_active_same_state_pH_W=float(velocity @ damping @ velocity),
            accepted=built is not None, failure=failure)
        if built is not None:
            cert = built['cert']
            assert np.array_equal(velocity, cert.trace['human_v'][0])
            assert np.array_equal(point, cert.trace['human_point'][0])
            row.update(reserves_J=cert.remaining_reserves(0),
                selected_brake_duration_s=built['selected_brake_duration_s'],
                trials=built['brake_candidate_trials'],
                configuration_sha256=cert.identity.configuration_sha256,
                native_rows=len(cert.trace['t']),
                max_Fn_N=float(np.max(cert.trace['Fn'])),
                min_H_J=float(np.min(cert.trace['balances'][:, 1])))
            np.savez_compressed(args.out / (name + '_predicted_Brake.npz'), **cert.trace)
        results.append(row)
        assert snapshot_signature(state(sim)) == original
        assert controller_state_hash(sim.controller) == meta['controller_sha256']
        (args.out / 'PROGRESS.json').write_text(json.dumps(row, indent=2, default=plain) + '\n')
        print(json.dumps({k: row.get(k) for k in ['name', 'accepted', 'reserves_J',
            'hypothetical_fully_active_same_state_pH_W']}, default=plain), flush=True)
        return built

    first = evaluate('baseline_D30_rank', baseline)
    if first is not None:
        vb = first['cert'].trace['human_v']
        track_unit = velocity / np.linalg.norm(velocity)
        projection = np.eye(3) - np.outer(track_unit, track_unit)
        covariance = projection @ (vb.T @ vb * sim.model.opt.timestep) @ projection
        _, vectors = np.linalg.eigh(covariance)
        transverse = vectors[:, -1]
        assert abs(transverse @ velocity) < 1e-12
        for amount in [50., 150., 300.]:
            evaluate('D30_plus_transverse_D' + str(int(amount)),
                     baseline + amount * np.outer(transverse, transverse))
        evaluate('D30_full3D', 30 * np.eye(3))
    report = dict(scope=__doc__, source_root=str(source.resolve()), source_time_s=now,
        profile_phase=args.profile_phase,
        source_snapshot_sha256=original, source_controller_sha256=meta['controller_sha256'],
        actual_H_J=bh, actual_material_velocity_world_m_s=velocity,
        diagnostic_transverse_axis_world=transverse if first is not None else None,
        results=results, source_unchanged=True,
        limitations='Original deterministic native Brake/terminal certificates at one actual state only. '
            'New input programs and predicted traces are hypothetical; no actual ON trajectory or '
            'future Track/guard/controller-history guarantee. Plateau force/power are algebraic '
            'same-state diagnostics. Actual-plateau mode retains the real window/anchor, '
            'replacing only the hypothetical PSD damping. No budget or row was relaxed.',
        hashes={str(p): sha(p) for p in [source/'preinput_snapshot.npz',
            source/'preinput_snapshot.json', STUDY/'SOURCE.json', Path(__file__)]})
    (args.out / 'RESERVE_SCREEN.json').write_text(json.dumps(report, indent=2, default=plain) + '\n')


if __name__ == '__main__':
    main()
