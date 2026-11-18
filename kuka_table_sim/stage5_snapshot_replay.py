"""Save actual causal controller/plant seeds from accepted recorded history.

One isolated recorded-command pass; no historical QP or backup solve. Future
episodes in the forensic final program are NOT asserted committed at a seed.
The scenario owner must explicitly filter/replace those future inputs.
"""
import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .stage5_reconstruct import history_computes_nominal


def seed_name(requested_time):
    return 'snapshot_'+str(float(requested_time)).replace('.','p')


def replay_snapshots(source,out,times=(27.85,28.15,29.4,30.)):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastSnapshot
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .recover_reference import RecoverCircularForceController,RecoveryConfig
    from .continuous_demo import DemoConfig,physical_nominal
    from .demo_hands import CompositeHand
    source=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    read=lambda name:json.loads((source/name).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    program=CompositeHand.from_dict(read('entry_TerminalYield.json')['actual_program'])
    (out/'global_hand_program.json').write_text(json.dumps(program.to_dict(),indent=2)+'\n')
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    indices={int(np.argmin(abs(log['t']-t))):float(t) for t in times}
    if len(indices)!=len(tuple(times)):raise ValueError('distinct requested native times required')
    if any(abs(float(log['t'][i])-t)>1e-8 for i,t in indices.items()):raise ValueError('requested times are not recorded native boundaries')
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    recover_at=next(e['time'] for e in events if e['kind']=='verified_recover_started')
    source_yield=next(e['time'] for e in events if e['kind']=='strict_fixed_yield_entry')
    cursor=0;max_request=0.;recovered=False;request_checks=0
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal recovered,max_request,request_checks
            k=cursor;row=rows[k//4];previous=entry.previous if k==0 else log['tau_a'][k-1]
            s=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][k]),
                float(log['B_H_start'][k]),1.,1.+config.b_E0_J,config.H_cap_J,previous.copy())
            if not recovered and abs(float(data.time)-recover_at)<1e-8:
                d,*_=common._evaluate(s)
                self.original=RecoverCircularForceController.from_controller(self.original,d,
                    config=RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2));recovered=True
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,s,common)
                finally:sim.controller=held
                self.original=controller
                if row.get('requested_Nm') is None:raise RuntimeError('missing actual causal request')
                error=float(abs(request-np.asarray(row['requested_Nm'])).max())
                max_request=max(max_request,error);request_checks+=1
                if error>1e-10:raise RuntimeError(f'causal request mismatch at {data.time}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][k]-request))>1e-10)
            self.tau_cmd=log['ctrl'][k].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):
            observe=getattr(self.original,'observe',None)
            if observe is not None:observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    started=perf_counter();saved=[];failure=None
    try:
        for cursor in range(max(indices)+1):
            if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
                raise RuntimeError(f'bitwise q/v mismatch at {sim.data.time}')
            if cursor in indices:
                requested=indices[cursor];now=float(sim.data.time);name=seed_name(requested)
                previous=entry.previous if cursor==0 else log['tau_a'][cursor-1]
                sim.controller=held.original
                try:snapshot=HybridSnapshot.capture(sim,float(log['E_c_start'][cursor]),previous,np.zeros(sim.model.nv))
                finally:sim.controller=held
                snapshot.save(out/(name+'.npz'),B_H=float(log['B_H_start'][cursor]),
                    E_min=1.,E_cap=1.+config.b_E0_J,H_cap=config.H_cap_J)
                past=[e.end for e in program.episodes if e.end<now]
                last_end=max(past) if past else None
                clear_since=None
                if not program.contact_active(now) and last_end is not None:
                    clear_since=float(log['t'][np.searchsorted(log['t'],last_end,side='right')])
                metadata=dict(requested_time_s=requested,actual_time_s=now,native_index=cursor,
                    source_handoff_mode=rows[cursor//4]['mode'],strict_Yield_entry_s=source_yield,
                    controller_type=type(held.original).__name__,
                    controller_recovery_status=getattr(held.original,'recovery_status',None),
                    E_c_J=float(log['E_c_start'][cursor]),B_H_J=float(log['B_H_start'][cursor]),
                    account_source='recorded E_c_start/B_H_start before this native integration',
                    n_steps=snapshot.n_steps,n_control_updates=snapshot.n_updates,
                    known_contact_active=program.contact_active(now),known_no_contact_since_s=clear_since,
                    known_no_contact_duration_s=None if clear_since is None else now-clear_since,
                    global_program_file='global_hand_program.json',
                    program_scope='forensic final realized history; future-relative episodes require explicit scenario filtering, not a future oracle',
                    source_config=config.__dict__,no_QP_or_backup_solves=True)
                (out/(name+'.json')).write_text(json.dumps(metadata,indent=2)+'\n')
                saved.append(dict(file=name+'.npz',metadata=name+'.json',requested_time_s=requested,
                    actual_time_s=now,source_mode=metadata['source_handoff_mode'],
                    sha256=hashlib.sha256((out/(name+'.npz')).read_bytes()).hexdigest()))
            if cursor==max(indices):break
            sim.advance(1)
    except Exception as exc:failure=str(exc)
    result=dict(source=str(source),snapshots=saved,q_v_bitwise_match=failure is None,
        requested_torque_max_error_Nm=max_request,requested_torque_tolerance_Nm=1e-10,
        checked_native_boundaries=cursor+1,checked_nominal_requests=request_checks,
        first_failure=failure,no_QP_or_backup_solves=True,
        driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        late_driver_not_modified=True,wall_seconds=perf_counter()-started)
    (out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n');return result


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('--source',default='results/stage4b-continuous-attempt6-20261118')
    p.add_argument('--out',required=True);p.add_argument('--times',type=float,nargs='+',default=[27.85,28.15,29.4,30.])
    a=p.parse_args(argv);print(json.dumps(replay_snapshots(a.source,a.out,a.times)))


if __name__=='__main__':main()
