"""Small repeatable finite common-Brake probe; no supervisor/QP or hardware.

    python -m kuka_table_sim.common_brake_probe --out results/brake-PROBE

The source circle warms once without a hand. One isolated, actual-dynamics
Brake -> fixed-Yield trajectory then settles BOTH ledgers, with an already
active opposing hand, an extra anchor movement and release/quiet settling.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform
import subprocess
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import make_circular_sim
from .common_brake import AugmentedBrakeState, BrakeConfig, CommonBrakeRollout
from .compliant_yield import FixedYieldConfig
from .dual_ledger import DualLedgerObserver, LedgerConfig
from .spring_hand import QuinticAnchor, SmoothHandAnchor


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [jsonable(v) for v in value]
    return value


def write_json(path, value):
    path.write_text(json.dumps(jsonable(value), indent=2, allow_nan=False) + '\n')


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(out):
    # Refuse an existing folder: no accidental replacement of prior evidence.
    out.mkdir(parents=True, exist_ok=False)
    total_started = perf_counter()
    sim = make_circular_sim(record=False)
    config = LedgerConfig(20., 1., .05, 20., .1)
    observer = DualLedgerObserver(sim, config)
    sim.power_observer = observer
    warm_started = perf_counter()
    sim.advance(sim.steps_for(12.))
    warm_seconds = perf_counter() - warm_started
    entry = AugmentedBrakeState.capture(sim, observer.ledger,
        human_anchor_phase='active opposing; extra move then release')
    _, point, velocity, _ = CommonBrakeRollout(sim)._evaluate(entry.snapshot)
    speed = float(np.linalg.norm(velocity))
    if speed <= 1e-6:
        raise RuntimeError('circle material point lacks a defined opposing direction')
    direction = velocity / speed
    t0 = entry.captured_time_s
    anchor = QuinticAnchor(point - .005 * direction, point - .015 * direction,
        start=t0 + .4, duration=.4)
    hand = SmoothHandAnchor(anchor, 40., 5., start=t0 - 1., ramp=.2,
        hold=2.4, body='link5', local=(0., .04, .12))
    brake = BrakeConfig(yield_duration_s=2.5)
    rollout = CommonBrakeRollout(sim, hand=hand, config=brake,
        yield_config=FixedYieldConfig(), normal_time_scale=1., sim_truth=True)
    plan = rollout.plan(entry)
    a = plan.trace
    np.savez_compressed(out / 'entry.npz', state=entry.snapshot.state,
        previous_actual_torque_Nm=entry.snapshot.previous,
        initial_balances_J=entry.snapshot.balances, point_world_m=point,
        point_velocity_m_s=velocity, opposing_direction=direction)
    np.savez_compressed(out / 'trace.npz', **a)
    np.savez_compressed(out / 'commands.npz', actual_torque_Nm=plan.commands,
        requested_torque_Nm=plan.requested_commands,
        phases=np.asarray(plan.phases),
        snapshots=np.asarray([s.state for s in plan.snapshots]),
        balances_J=np.asarray([s.balances for s in plan.snapshots]))
    dt = float(sim.model.opt.timestep)
    tf = float(sim.timing.control_period)
    summary = dict(case='opposing_5_to_15mm_common_brake_long_yield',
        feasible=plan.feasible, first_failure=plan.first_failure,
        stage2_accepted_base_sha='10ad57b2334b0bcfa1e5066a0814c69f3cb92321',
        source_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'],
            text=True).strip(),
        versions=dict(python=platform.python_version(), numpy=np.__version__,
            mujoco=mujoco.__version__),
        setup=dict(ledger=asdict(config), brake=asdict(brake),
            fixed_yield=asdict(FixedYieldConfig()), circle_warmup_s=12.,
            t0_s=t0, native_step_s=dt, fast_step_s=tf,
            hand_body='link5', hand_local_m=[0., .04, .12],
            initial_point_world_m=point, initial_velocity_world_m_s=velocity,
            anchor_direction=direction, anchor_start_world_m=anchor.initial,
            anchor_end_world_m=anchor.final, K_N_m=40., D_Ns_m=5.,
            hand_start_s=hand.start, hand_ramp_s=hand.ramp, hand_hold_s=hand.hold,
            hand_release_start_s=hand.start+hand.ramp+hand.hold,
            hand_end_s=hand.end, extra_anchor_move_start_s=anchor.start,
            extra_anchor_move_end_s=anchor.start+anchor.duration),
        entry_E_c_J=entry.snapshot.E_c, entry_B_H_J=entry.snapshot.B_H,
        reserves_J=plan.reserves_J, command_count=len(plan.commands),
        native_samples=len(a.get('t', [])), metadata=plan.metadata,
        timing_s=dict(circle_warmup=warm_seconds, common_plan=plan.seconds),
        evidence_scope='discrete finite deterministic sim-truth rollout; no uniform or indefinite proof',
        source_file_sha256={name: file_hash(Path(__file__).parent / name) for name in
            ['common_brake_probe.py', 'common_brake.py', 'compliant_yield.py',
             'dual_fast_step.py', 'spring_hand.py', 'dual_ledger.py',
             'circular_reference.py']})
    if len(a.get('t', [])):
        y = a['phase'] == 'Yield'
        previous = np.vstack((entry.snapshot.previous, plan.commands[:-1]))
        summary.update(final_E_c_J=float(a['balances'][-1, 0]+entry.snapshot.E_min),
            final_B_H_J=float(a['balances'][-1, 1]),
            minimum_E_c_J=float(a['balances'][:, 0].min()+entry.snapshot.E_min),
            minimum_B_H_J=float(a['balances'][:, 1].min()),
            motor_work_J=float(a['Pa'].sum()*dt),
            human_outgoing_net_work_J=float(a['pH'].sum()*dt),
            upper_spill_J=a['spill'].sum(axis=0),
            actual_torque_peak_Nm=float(abs(plan.commands).max()),
            maximum_actual_slew_Nm_s=float((abs(plan.commands-previous)/tf).max()),
            maximum_force_N=float(np.linalg.norm(a['human_force'], axis=1).max()),
            normal_force_range_N=[float(min(a['Fn'].min(), a['Fn_end'].min())),
                                  float(max(a['Fn'].max(), a['Fn_end'].max()))],
            last_human_force_N=a['human_force'][-1],
            end_time_s=float(a['t_end'][-1]))
        if y.any():
            yp = a['human_point'][y]
            summary['sampled_Yield_deflection_from_first_Yield_point_m'] = float(
                np.linalg.norm(yp-yp[0], axis=1).max())
            after_release = a['pH'][(a['t'] >= hand.end) & y]
            summary['sampled_max_positive_pH_after_hand_release_W'] = (
                float(max(0., after_release.max())) if len(after_release) else None)
    summary['timing_s']['total_before_writing_summary'] = perf_counter()-total_started
    write_json(out / 'summary.json', summary)
    write_json(out / 'artifacts.json', {p.name: dict(bytes=p.stat().st_size,
        sha256=file_hash(p)) for p in sorted(out.iterdir()) if p.is_file()})
    print(json.dumps(jsonable(dict(output=str(out.resolve()), feasible=plan.feasible,
        first_failure=plan.first_failure, reserves_J=plan.reserves_J,
        terminal_net_debits_J=plan.metadata['terminal_net_debits_J'],
        max_positive_p_H_Yield_W=plan.metadata.get('max_positive_p_H_Yield_W'),
        positive_human_work_Yield_J=plan.metadata.get('positive_human_work_Yield_J'),
        common_plan_wall_s=plan.seconds, command_count=len(plan.commands))), allow_nan=False))
    return 0 if plan.feasible else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path,
        help='new local output folder; existing folder is refused')
    args = parser.parse_args()
    raise SystemExit(run(args.out))


if __name__ == '__main__':
    main()
