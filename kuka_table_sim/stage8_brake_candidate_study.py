"""Exact archived successor: legacy 80 ms versus bounded same-family duration.

This is a component replay, not a rerun of the 25 mm continuous demo. The causal
anchor/ten candidate commands were independently reproduced with bitwise past
q/v and zero nominal-request error by stage8_backup_diagnostic. Here each new
candidate checks the complete reactive force program and joint certificate.
"""
import argparse,hashlib,json
from dataclasses import replace,asdict
from pathlib import Path
from time import perf_counter
import numpy as np


def run(source,diagnostic,out,durations=(.08,.12,.16,.24,.32)):
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .demo_hands import CompositeHand
    from .common_brake import CommonBrakeRollout,BrakeConfig,AugmentedBrakeState
    from .dual_fast_step import FastReplay,FastSnapshot,snapshot_signature
    from .verified_brake_candidates import brake_candidate_configs,select_common_brake,FAMILY_ID
    from .spring_hand import SmoothHandAnchor,QuinticAnchor
    from .recovery_certificate import RouteIdentity,certify_route
    from .continuous_demo import DemoConfig,write
    source,diagnostic,out=Path(source),Path(diagnostic),Path(out)
    out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    cfg=DemoConfig(**json.loads((source/'config.json').read_text())['config'])
    causal=json.loads((diagnostic/'summary.json').read_text())
    if not (causal['native_q_v_bitwise_match'] and causal['requested_torque_max_error_Nm']==0 and causal['exact_failure_matches']):
        raise ValueError('validated causal source required')
    anchor=HybridSnapshot.load(diagnostic/'actual_source_anchor.npz')
    sim=anchor.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=anchor.previous
    base=CompositeHand.from_dict(json.loads((source/'entry_Yield.json').read_text())['without_secondary'])
    with np.load(diagnostic/'actual_source_anchor.npz') as z:
        initial=FastSnapshot(anchor.plant,float(anchor.energy),float(z['B_H']),1.,1.+cfg.b_E0_J,cfg.H_cap_J,anchor.previous)
    with np.load(diagnostic/'candidate_commands.npz') as z:queue=z['commands'].copy()
    whole_before=snapshot_signature(initial)
    replay=FastReplay(sim,hand=base,sim_truth=True,limits=BrakeConfig().limits);successor=initial
    for tau in queue:
        result=replay.replay(successor,tau)
        if not result.accepted:raise RuntimeError('archived candidate prefix no longer valid')
        b=result.trace['balances'][-1]
        successor=replace(successor,state=result.final_state,E_c=float(b[0]+successor.E_min),B_H=float(b[1]),previous=result.trace['tau_a'][-1])
    aug=AugmentedBrakeState(successor,float(successor.state[0]),task_mode='Track',task_phase_rad=float(sim.controller.circle_phase))
    choice=select_common_brake(sim,aug,hand=base,config=BrakeConfig(yield_duration_s=cfg.yield_s),durations_s=durations)
    known=dict(feasible=choice.feasible,selected_duration_s=choice.selected_duration_s,
        trials=choice.trials,seconds=choice.seconds,scope='known three main pushes only, before additional reactive Yield push')
    write(out/'known_main_only_selection.json',known)
    attempts=[];accepted=None;chosen=None;program=None
    for bc in brake_candidate_configs(BrakeConfig(yield_duration_s=cfg.yield_s),durations,
                                     fast_period_s=sim.timing.control_period):
        t=float(successor.state[0]);entry=t+bc.initial_delay_steps*sim.timing.control_period+bc.brake_duration_s
        last_end=max(e.end for e in base.episodes);up_start=max(entry+.5,last_end+.2)
        preview_duration=max(.501,np.ceil((up_start-entry+.001)/.001)*.001)
        preview=CommonBrakeRollout(sim,hand=base,config=replace(bc,yield_duration_s=preview_duration))
        p=preview.plan(aug)
        trial=dict(brake_duration_s=bc.brake_duration_s,predicted_yield_entry_s=entry,
            preview_valid=p.feasible,preview_first_failure=p.first_failure,
            preview_seconds=p.seconds,full_reactive_program_valid=False)
        attempts.append(trial)
        if not p.feasible:continue
        j=int(np.argmin(abs(p.trace['t']-up_start)));point=p.trace['human_point'][j]
        up=SmoothHandAnchor(QuinticAnchor(point+[0,0,.005],point+[0,0,cfg.continued_push_final_m],up_start+.3,.2),
            40.,5.,start=up_start,ramp=.15,hold=.45)
        full=base.with_episode(up);common=CommonBrakeRollout(sim,hand=full,config=bc)
        identity=RouteIdentity.capture(common,hand_trace_id=full.fingerprint(),reference_id='archived-25mm-successor-duration-test',
            pending_id=hashlib.sha256(queue.tobytes()).hexdigest())
        cert=certify_route(common,initial,queue,identity=identity,prefix_phase='Track',ledger_independent_policy=True)
        trial.update(full_reactive_program_valid=cert.feasible,full_certificate_first_failure=cert.first_failure,
            full_certificate_seconds=cert.seconds,secondary_start_s=up_start,
            secondary_end_s=up.end,original_physical_limits=asdict(bc.limits),
            stopped_entry_limit_rad_s=bc.joint_stop_speed_rad_s)
        if cert.feasible:
            accepted=cert;chosen=bc;program=full;break
    write(out/'full_program_trials.json',attempts)
    if accepted is not None:
        np.savez_compressed(out/'selected_certificate_native_trace.npz',**accepted.trace)
        np.savez_compressed(out/'selected_certificate_commands.npz',commands=accepted.commands,requested=accepted.requested_commands)
        write(out/'selected_force_program.json',program.to_dict())
        write(out/'selected_brake_config.json',asdict(chosen))
    summary=dict(family_id=FAMILY_ID,source=str(source),causal_diagnostic=str(diagnostic),
        causal_anchor_sha256=hashlib.sha256((diagnostic/'actual_source_anchor.npz').read_bytes()).hexdigest(),
        source_time_s=float(initial.state[0]),candidate_successor_time_s=float(successor.state[0]),
        pending_candidate_steps=len(queue),declared_durations_s=durations,known_main_only=known,
        legacy_fixed80_preserved=True,full_reactive_program_feasible=accepted is not None,
        trials=attempts,selected_duration_s=None if chosen is None else chosen.brake_duration_s,
        source_unchanged=snapshot_signature(initial)==whole_before,
        scope='isolated original archived candidate prefix plus same joint-quintic family and exact shared fixed piY; finite native samples',
        seconds=perf_counter()-started)
    if accepted is not None:
        trace=accepted.trace;y=trace['phase']=='Yield';terminal=accepted.terminal
        summary.update(prefix_and_terminal_paired_reserves_J=accepted.remaining_reserves(0),
            terminal_paired_reserves_J=terminal.reserves_J,minimum_balances_J=trace['balances'].min(axis=0),
            force_peak_N=float(trace['Fn'].max()),force_endpoint_peak_N=float(trace['Fn_end'].max()),
            stopped_entry_joint_speed_rad_s=terminal.metadata['handoff_joint_speed_max_rad_s'],
            strict_yield_entry_s=terminal.metadata['yield_entry_time_s'],
            actual_delay_s=terminal.metadata['actual_delay_s'],
            max_positive_yield_pH_W=float(max(0,trace['pH'][y].max())),
            positive_yield_work_J=float(np.maximum(trace['pH'][y],0).sum()*.00025),
            ledger_closure_max_J=float(abs(trace['ledger_error']).max()),
            native_steps=len(trace['t']),end_time_s=float(accepted.snapshots[-1].state[0]),
            max_fast_slew_Nm_s=np.max(abs(np.diff(np.vstack([initial.previous,accepted.commands]),axis=0))/.001,axis=0),
            all_hard_floors_clipped=False)
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',default='results/stage8_recovery_circle_20261118/continuous_enlarged_1p25_attempt2')
    p.add_argument('--diagnostic',default='results/stage8_recovery_circle_20261118/backup_diagnostic_1p25_verified')
    p.add_argument('--out',required=True);a=p.parse_args(argv);r=run(a.source,a.diagnostic,a.out)
    print(json.dumps({k:r.get(k) for k in ('full_reactive_program_feasible','selected_duration_s','strict_yield_entry_s',
        'stopped_entry_joint_speed_rad_s','minimum_balances_J','force_peak_N','max_positive_yield_pH_W',
        'positive_yield_work_J','ledger_closure_max_J','source_unchanged','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
