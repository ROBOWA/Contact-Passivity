"""Recover prospective rejected tails omitted from returned certificate.trace.

Uses the saved exact source snapshot, queued commands, original native model
and known input. New outputs only. These are rejected hypothetical trajectories,
never relabeled as executed robot motion. No acceptance rule is changed here.
"""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

import numpy as np

from .continuous_demo import configured_fast_limits,write
from .common_brake import BrakeConfig,AugmentedBrakeState
from .dual_fast_step import FastSnapshot
from .dual_ledger import LedgerConfig
from .stage5_applied import observer
from .stage5_wrench import DirectSmoothWrench,DirectFastReplay,DirectCommonBrakeRollout
from .stage10_stress_core import load_source,stress_config


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(source,out):
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False)
    invocation=json.loads((source/'invocation.json').read_text())
    config=type(stress_config())(**invocation['config'])
    metadata=json.loads((source/'run/config.json').read_text())
    hand=DirectSmoothWrench.from_dict(metadata['force_profile'])
    sim=load_source(invocation['source_record'])
    initial_ledger=metadata['ledger_initial'];ledger_cfg=LedgerConfig(**initial_ledger)
    observer(sim,ledger_cfg,hand)
    with np.load(source/'first_rejected_root.npz',allow_pickle=False) as z:
        root=FastSnapshot(z['state'].copy(),float(ledger_cfg.E_min+z['balances'][0]),float(z['balances'][1]),
            ledger_cfg.E_min,ledger_cfg.E_cap,ledger_cfg.H_cap,z['previous'].copy(),
            ledger_cfg.controller_accounting,ledger_cfg.gravity_reference_z)
        commands=z['commands'].copy()
    replay=DirectFastReplay(sim,hand=hand,sim_truth=True,
        limits=configured_fast_limits(config,force_low_N=config.Track_force_low_N))
    current=root;prefix_parts=[];source_states=[root.state];source_previous=[root.previous]
    for i,torque in enumerate(commands):
        result=replay.replay(current,torque)
        if not result.accepted:raise RuntimeError(('saved queue rejected before terminal',i,result.reasons))
        prefix_parts.append(dict(result.trace,phase=np.full(len(result.trace['t']),'Track')))
        b=result.trace['balances'][-1]
        current=FastSnapshot(result.final_state.copy(),float(b[0]+current.E_min),float(b[1]),current.E_min,
            current.E_cap,current.H_cap,result.trace['tau_a'][-1].copy(),current.controller_accounting,current.gravity_reference_z)
        source_states.append(current.state);source_previous.append(current.previous)
    prefix={k:np.concatenate([p[k] for p in prefix_parts]) for k in prefix_parts[0]}
    # Certificate.trace rebases all per-step debits to its original root.
    prefix['debit']=root.balances-prefix['balances']
    returned=np.load(source/'first_rejected_tail.npz',allow_pickle=False)
    prefix_parity={k:returned[k].tobytes()==prefix[k].tobytes() for k in returned.files if k in prefix}
    if not all(prefix_parity.values()):raise RuntimeError(('saved returned prefix differs',prefix_parity))
    np.savez_compressed(out/'queued_prefix.npz',**prefix,root_state=root.state,root_previous=root.previous,
        source_states=np.stack(source_states),source_previous=np.stack(source_previous),commands=commands)
    trials=[]
    for i,duration in enumerate(config.brake_durations_s):
        bc=BrakeConfig(brake_duration_s=duration,yield_duration_s=config.yield_s,strategy=config.brake_strategy,
            limits=configured_fast_limits(config))
        common=DirectCommonBrakeRollout(sim,hand=hand,config=bc)
        plan=common.plan(AugmentedBrakeState(current,float(current.state[0]),task_mode='Track'))
        name=f'trial_{i:02d}_{round(duration*1000):04d}ms'
        arrays=dict(plan.trace)
        arrays.update(states=np.stack([s.state for s in plan.snapshots]),commands=plan.commands,
            requested_commands=plan.requested_commands)
        np.savez_compressed(out/(name+'.npz'),**arrays)
        speeds=np.linalg.norm(plan.trace['tool_v'],axis=1) if plan.trace else np.array([])
        row=dict(duration_s=duration,feasible=plan.feasible,first_failure=plan.first_failure,
            peak_saved_hypothetical_speed_m_s=float(speeds.max()) if len(speeds) else None,
            trace_native_nodes=len(speeds),trace_last_time_s=float(plan.trace['t_end'][-1]) if len(speeds) else None,
            minimum_balances_J=plan.trace['balances'].min(axis=0).tolist() if len(speeds) else None,
            max_joint_velocity_rad_s=float(abs(plan.trace['v']).max()) if len(speeds) else None,
            files=dict(npz=str((out/(name+'.npz')).resolve())),metadata=plan.metadata,
            scope='rejected prospective original-native-model continuation; never executed')
        write(out/(name+'.json'),row);trials.append(row)
    # The first enabled gate and first newly exposed disabled-gate constraint
    # must match the parent scenario's actual recorded rejection.
    first=trials[0]['first_failure'];time=float(first['time_s'])
    expected=16.314499999986886 if config.tool_speed_m_s is not None else 16.316749999986897
    if source.name.startswith('speed2_') and abs(time-expected)>1e-9:
        raise RuntimeError(('wrong reconstructed first-failure time',time,expected,first))
    result=dict(schema='exact-rejected-tail-reconstruction-v1',source=str(source.resolve()),
        root_actual_dispatch_s=float(root.state[0]),predicted_successor_time_s=float(current.state[0]),
        queued_steps=len(commands),configured_TCP_speed_gate_m_s=config.tool_speed_m_s,
        Track_force_low_N=config.Track_force_low_N,prefix_byte_parity=prefix_parity,
        all_prefix_arrays_byte_exact=all(prefix_parity.values()),trials=trials,
        prefix_speed_peak_m_s=float(np.linalg.norm(prefix['tool_v'],axis=1).max()),
        rejected_tail_peak_saved_speed_m_s=max(t['peak_saved_hypothetical_speed_m_s'] for t in trials),
        physical_scope='independent finite native replay of an uncommitted planned queue followed by same fixed-piY Brake/Yield family; not actual applied run',
        hashes={n:sha(source/n) for n in ('invocation.json','first_rejected_root.npz','first_rejected_tail.npz','run/config.json')},
        code_sha256={n:sha(Path(__file__).parent/n) for n in ('qp_rejected_tail_replay.py','dual_fast_step.py','stage5_wrench.py','common_brake.py','continuous_demo.py')})
    write(out/'summary.json',result)
    print(json.dumps(dict(source=str(source),out=str(out),prefix_parity=True,first_failure=first,
        prefix_speed_peak=result['prefix_speed_peak_m_s'],tail_speed_peak=result['rejected_tail_peak_saved_speed_m_s'])))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    run(a.source,a.out)
