"""Durable exact87.700s actuator-realization regression, without full replay.

Requires the previously causal-audited local source anchor. The pending paired
reserve is regenerated from the same exact native backup boundary. Candidate
planning, whole joint continuation certification and strict physical dispatch
then run independently, with unchanged geometry, budgets, rows and tolerances.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from time import perf_counter

import numpy as np


def run(source,anchor,packet_evidence,out):
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .stage9_study import RoundsConfig,candidate_dispatch_mode
    from .stage9_candidate import realized_candidate
    from .continuous_demo import plan_prefix,ContinuationCache,state,write,private_clone
    from .dual_fast_step import snapshot_signature
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger,controller_state_hash,batch_commit
    from .paid_recovery import PaidRecovery
    from .dual_candidate_qp import advance_shaping

    source,anchor,packet_evidence,out=map(Path,(source,anchor,packet_evidence,out))
    out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    read=lambda name:json.loads((source/name).read_text())
    config_file=source/'config.json';cfg=RoundsConfig(**read('config.json')['config'])
    prior=json.loads(packet_evidence.read_text());entry=HybridSnapshot.load(anchor)
    with np.load(anchor) as z:BH=float(z['B_H']);Ecap=float(z['E_cap']);Hcap=float(z['H_cap'])
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    hand=CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    obs=RuntimeContactLedger(sim,LedgerConfig(float(entry.energy),1.,BH,Ecap,Hcap),
        PaidRecovery(),hand,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    initial=state(sim);now=float(sim.data.time)
    if snapshot_signature(initial)!=prior['source_snapshot_sha256']:
        raise ValueError('source differs from causal-audited actual late snapshot')
    initial_controller_hash=controller_state_hash(sim.controller)
    if initial_controller_hash!=prior['source_controller_sha256']:
        raise ValueError('source controller differs from causal-audited late controller')
    events=read('events.json')
    shaping=next(e for e in reversed(events) if e['kind']=='shaping_step' and abs(e['time']-now)<1e-8)
    raw=np.asarray(shaping['raw_J']);theta=np.asarray(shaping['bounded_J'])
    rebuilt,error=ContinuationCache().build(sim,hand,np.empty((0,7)),cfg)
    if error:raise RuntimeError('same native backup boundary regeneration failed: '+str(error))
    R=rebuilt['cert'].remaining_reserves(0)
    np.testing.assert_array_equal(R,prior['packet']['R_J'])
    newraw=R+np.array([cfg.eta_E_J,cfg.eta_H_J])
    np.testing.assert_array_equal(newraw,prior['packet']['raw_J'])
    packet_at=prior['packet']['available_at'];thetas=[];raws=[]
    for k in range(10):
        if now+.001*k>=packet_at-1e-9:raw=newraw
        if k:theta=advance_shaping(theta,raw,np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001)
        thetas.append(theta.copy());raws.append(raw.copy())
    planned,error=plan_prefix(sim,hand,10,thetas,cfg,raw_thresholds=raws,candidate_fn=realized_candidate)
    if error:raise RuntimeError('realized candidate prefix rejected: '+str(error))
    if len(planned['commands'])!=10:raise RuntimeError('expected exact ten-command prefix')
    write(out/'qp_rows.json',planned['rows'])
    built,error=ContinuationCache().build(sim,hand,planned['commands'],cfg)
    if error:raise RuntimeError('realized full joint certificate rejected: '+str(error))
    cert=built['cert'];plan_equal=np.array_equal(planned['commands'],cert.commands[:10])
    if not plan_equal:raise RuntimeError('realized plan differs from strict certified actuation')
    actual=private_clone(sim,built['program'])
    result=batch_commit(actual,cert,0,10,policy_modes=[candidate_dispatch_mode(r) for r in planned['rows']],
        pending_commands=cert.commands[:10])
    final_equal=snapshot_signature(state(actual))==snapshot_signature(cert.snapshots[10])
    trace={key:values[:40].copy() for key,values in cert.trace.items()}
    if not final_equal:raise RuntimeError('actual physical successor differs from certificate')
    expected_banks=trace['balances']
    actual_banks=np.array([[r['b_E'],r['B_H']] for r in result.native_rows])
    np.testing.assert_array_equal(actual_banks,expected_banks)
    residual,names,tolerances,raw_residual=cert._prefix_replay.hard_values(initial,trace)
    if np.max(residual)>0:raise RuntimeError('actual native hard row violation')
    raw_solver=np.array([r['qp'].get('raw_solver_point',{}).get('torque_Nm',r['qp']['torque_Nm']) for r in planned['rows']])
    projections=[dict(index=k,time_s=row['t_s'],**row['qp']['actuator_realization'])
        for k,row in enumerate(planned['rows']) if 'actuator_realization' in row['qp']]
    if not projections or not all(p['accepted'] and all(p['checks'].values()) for p in projections):
        raise RuntimeError('missing/invalid original-tolerance realization proof')
    tau=trace['tau_a'];fast=tau[::4]
    slew=abs(np.diff(np.vstack([initial.previous,fast]),axis=0))/.001
    lo=actual.model.jnt_range[:,0]+cert._prefix_replay.limits.joint_margin_rad
    hi=actual.model.jnt_range[:,1]-cert._prefix_replay.limits.joint_margin_rad
    maxima=dict(native_force_N=float(trace['Fn'].max()),native_force_min_N=float(trace['Fn'].min()),
        endpoint_force_max_N=float(trace['Fn_end'].max()),endpoint_force_min_N=float(trace['Fn_end'].min()),
        tool_speed_m_s=float(np.linalg.norm(trace['tool_v'],axis=1).max()),
        joint_speed_rad_s=float(abs(trace['v']).max()),
        joint_position_margin_rad=float(min((trace['q']-lo).min(),(hi-trace['q']).min())),
        torque_utilization=float((abs(tau)/actual.arm.torque_limit).max()),
        slew_by_joint_Nm_s=slew.max(axis=0),
        minimum_banks_J=trace['balances'].min(axis=0),maximum_banks_J=trace['balances'].max(axis=0),
        human_power_abs_W=float(abs(trace['pH']).max()),
        ledger_closure_max_J=float(abs(trace['ledger_error']).max()),
        maximum_hard_residual_after_original_tolerance=float(residual.max()))
    np.savez_compressed(out/'commands_and_native_prefix.npz',planned=planned['commands'],
        certified=cert.commands[:10],raw_solver=raw_solver,actual_tau=tau,
        **{k:trace[k] for k in ('t','t_end','q','v','Fn','Fn_end','tool','tool_v','balances','Pa','pH','spill','ledger_error')})
    source_files=[anchor,packet_evidence,config_file,source/'entry_Yield.json',
        Path(__file__),Path(__file__).with_name('stage9_candidate.py'),
        Path(__file__).with_name('continuous_demo.py')]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
    command=[sys.executable,'-m','kuka_table_sim.stage9_realization_probe','--source',str(source),
        '--anchor',str(anchor),'--packet-evidence',str(packet_evidence),'--out',str(out)]
    summary=dict(passed=True,source_run=str(source),source_anchor=str(anchor),source_time_s=now,
        source_snapshot_sha256=snapshot_signature(initial),source_controller_sha256=initial_controller_hash,
        source_controller_type=type(sim.controller).__name__,source_banks_J=initial.balances,
        source_git_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        source_sha256=hashes,command=command,
        reference='constant10N Track, actual recovered controller retained',
        packet=dict(order=prior['packet']['order'],available_at=packet_at,R_J=R,raw_J=newraw,
            payload_regenerated_same_exact_native_backup=True),
        plan_commands_bitwise_equal_strict_certificate=plan_equal,
        strict_batch_native_steps=result.native_steps,native_banks_bitwise_equal=True,
        final_actual_state_bitwise_equal_certificate=final_equal,
        all_native_prefixes_bit_identical=result.metadata['all_native_prefixes_bit_identical'],
        no_actual_source_mutation=snapshot_signature(state(sim))==snapshot_signature(initial),
        applied_native_extrema=maxima,
        full_joint_certificate_minimum_banks_J=cert.trace['balances'].min(axis=0),
        full_joint_certificate_pair_reserves_J=cert.remaining_reserves(0),
        projection_count=len(projections),projection_details=projections,
        rows=[dict(index=k,time_s=r['t_s'],status=r['qp_status'],mode='Track',
            certified_phase=cert.phases[k],delta_peak_Nm=r['qp_delta_peak_Nm'],
            dispatch=candidate_dispatch_mode(r)) for k,r in enumerate(planned['rows'])],
        wall_seconds=perf_counter()-began,
        scope='finite actual native regression of archived late boundary; unchanged solver objective/slacks/constraints/tolerances; actuator realization before private advance; not a full demonstration or realtime result')
    write(out/'summary.json',summary)
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True)
    p.add_argument('--anchor',type=Path,required=True);p.add_argument('--packet-evidence',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    r=run(a.source,a.anchor,a.packet_evidence,a.out)
    print(json.dumps({k:r[k] for k in ('passed','source_time_s','projection_count',
        'plan_commands_bitwise_equal_strict_certificate','strict_batch_native_steps',
        'final_actual_state_bitwise_equal_certificate','applied_native_extrema','wall_seconds')},
        default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),flush=True)


if __name__=='__main__':main()
