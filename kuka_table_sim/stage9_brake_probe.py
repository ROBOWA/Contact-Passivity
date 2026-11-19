"""Private causal reconstruction of Stage9's first queued-stop boundary.

Recorded PAST native commands and forces reconstruct the actual state.  The
ten UNISSUED QP commands are then recalculated from that state and the exact
already-queued packet stream.  Only the fixed piY Brake duration is varied;
all native floors, stopped-entry, physical and common continuation gates stay
unchanged.  This driver never resumes or changes the main demonstration.
"""
import argparse
from dataclasses import replace
import hashlib
import io
import json
from pathlib import Path
from time import perf_counter

import numpy as np


def run(source,out):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastSnapshot,snapshot_signature
    from .dual_ledger import DualLedger,LedgerConfig
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger,controller_state_hash
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .continuous_demo import physical_nominal,plan_prefix,ContinuationCache,state,write,controller_energy_cap
    from .stage9_study import RoundsConfig
    from .stage7_failure_probe import history_computes_nominal
    from .dual_candidate_qp import advance_shaping

    source,out=Path(source),Path(out)
    out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    # Freeze each live append-only archive once, before reconstruction work.
    # Exact pre-target alignment below rejects a torn/inconsistent snapshot.
    names=('config.json','ticks.json','events.json','attempts.json','transfers.json',
           'entry_Yield.json','initial.npz','physical_log.npz')
    frozen={name:(source/name).read_bytes() for name in names}
    hashes={name:hashlib.sha256(value).hexdigest() for name,value in frozen.items()}
    read=lambda name:json.loads(frozen[name])
    cfg=RoundsConfig(**read('config.json')['config'])
    rows=read('ticks.json');events=read('events.json');transfers=read('transfers.json')
    attempt=next(r for r in read('attempts.json') if r.get('reason')=='proposal_rejected_stored_fallback')
    target=float(attempt['time_s']);expected=attempt['detail']
    program=CompositeHand.from_dict(read('entry_Yield.json')['without_secondary'])
    with np.load(io.BytesIO(frozen['physical_log.npz'])) as z:
        times=z['t'];ix=int(np.argmin(abs(times-target)))
        if abs(times[ix]-target)>1e-9:raise ValueError('actual target not archived')
        keys=('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start','E_c','B_H','P_a','p_H')
        log={k:z[k][:ix+1].copy() for k in keys}
    del frozen['physical_log.npz']
    if len(rows)<=ix//4:raise ValueError('native/tick snapshot not aligned')
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    for name in ('config.json','initial.npz'):(out/name).write_bytes(frozen[name])
    write(out/'known_main_program.json',program.to_dict())
    write(out/'source_archive_hashes.json',hashes)
    write(out/'archived_first_rejection.json',attempt)
    entry=HybridSnapshot.load(out/'initial.npz')
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    sim.power_observer=None
    with np.load(io.BytesIO(frozen['initial.npz'])) as z:initial_H=float(z['B_H'])
    ledger=DualLedger(LedgerConfig(float(entry.energy),1.,initial_H,controller_energy_cap(cfg),cfg.H_cap_J))
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=cfg.yield_s))
    cursor=0;transfer_index=0;max_request=0.;max_energy_error=0.;max_actuator_error=0.;max_power_error=0.
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request
            row=rows[cursor//4]
            previous=entry.previous if cursor==0 else log['tau_a'][cursor-1]
            snap=FastSnapshot(integration_state(sim.model,data),ledger.state.E_c,ledger.state.B_H,
                1.,controller_energy_cap(cfg),cfg.H_cap_J,previous.copy())
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snap,common)
                finally:sim.controller=held
                self.original=controller
                error=float(abs(request-np.asarray(row['requested_Nm'])).max())
                max_request=max(max_request,error)
                if error>1e-10:raise RuntimeError(f'causal request mismatch at {data.time}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][cursor]-request))>1e-10)
            self.tau_cmd=log['ctrl'][cursor].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):self.original.observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    for cursor in range(ix+1):
        now=float(sim.data.time)
        while transfer_index<len(transfers) and transfers[transfer_index]['time_s']<=now+1e-9:
            jump=transfers[transfer_index]
            if jump['time_s']<now-1e-9:raise RuntimeError('paid transfer timestamp skipped')
            np.testing.assert_array_equal(ledger.state.b_E, jump['before_J'][0])
            np.testing.assert_array_equal(ledger.state.B_H, jump['before_J'][1])
            ledger.paid_refill(float(jump['delta_J']))
            transfer_index+=1
        if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
            raise RuntimeError(f'native q/v bitwise mismatch at {now}')
        error=max(abs(ledger.state.E_c-log['E_c_start'][cursor]),abs(ledger.state.B_H-log['B_H_start'][cursor]))
        max_energy_error=max(max_energy_error,error)
        # *_start fields are recovered by reverse floating arithmetic in the
        # observer and may differ by one ulp.  Direct POST-settlement fields
        # below, not that reconstruction, certify the ledger bitwise.
        if error>1e-12:raise RuntimeError(f'reverse logged start balance differs at {now}: {error}')
        if cursor==ix:break
        sim.advance(1)
        torque_error=float(abs(sim.data.qfrc_actuator-log['tau_a'][cursor]).max())
        max_actuator_error=max(max_actuator_error,torque_error)
        if torque_error!=0.:raise RuntimeError('actual actuator replay mismatch')
        power_error=abs(float(sim.data.qfrc_actuator@log['qvel'][cursor])-log['P_a'][cursor])
        max_power_error=max(max_power_error,power_error)
        if power_error>1e-12:
            raise RuntimeError('actual actuator work channel differs: '+str(power_error))
        ledger.settle(sim.model.opt.timestep,P_a=float(log['P_a'][cursor]),p_H=float(log['p_H'][cursor]))
        if ledger.state.E_c!=log['E_c'][cursor] or ledger.state.B_H!=log['B_H'][cursor]:
            raise RuntimeError(f'direct post-settlement ledger not bitwise at {now}')
        if cursor and cursor%40000==0:print('CAUSAL_REPLAY_NATIVE',cursor,flush=True)
    sim.controller=held.original
    previous=entry.previous if ix==0 else log['tau_a'][ix-1]
    initial=FastSnapshot(integration_state(sim.model,sim.data),ledger.state.E_c,ledger.state.B_H,
        1.,controller_energy_cap(cfg),cfg.H_cap_J,previous.copy())
    HybridSnapshot.capture(sim,initial.E_c,initial.previous,np.zeros(sim.model.nv)).save(
        out/'actual_source_anchor.npz',B_H=initial.B_H,E_min=1.,E_cap=initial.E_cap,H_cap=initial.H_cap)
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,
        no_contact_dwell_s=cfg.no_contact_dwell_s,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(initial.E_c,1.,initial.B_H,initial.E_cap,initial.H_cap),
        paid,program,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    row=rows[ix//4];raw=np.asarray(row['raw_theta_J']);theta=np.asarray(row['theta_qp_J'])
    order=row['reserve_order'];queued=[]
    for ev in events:
        if ev['kind']!='reserve_scheduled' or ev['time']>target+1e-9 or ev['available_at']<=target+1e-9:continue
        receipt=next((e for e in events if e['kind']=='reserve_received' and e['order']==ev['order']),None)
        if receipt is None:raise ValueError('queued packet lacks matching receipt')
        queued.append(dict(order=ev['order'],available_at=ev['available_at'],raw=receipt['theta_sw_J']))
    thetas=[];raws=[];count=10
    for k in range(count):
        t=target+.001*k
        for packet in sorted(queued,key=lambda x:(x['available_at'],x['order'])):
            if packet['available_at']<=t+1e-9 and packet['order']>order:
                raw=np.asarray(packet['raw']);order=packet['order']
        if k:theta=advance_shaping(theta,raw,np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001)
        thetas.append(theta.copy());raws.append(raw.copy())
    planned,error=plan_prefix(sim,program,count,thetas,cfg,raw_thresholds=raws)
    if error:raise RuntimeError('rejected proposal reconstruction failed: '+str(error))
    np.savez_compressed(out/'candidate_commands.npz',commands=planned['commands'])
    write(out/'candidate_rows.json',planned['rows'])
    successor=state(planned['branch'])
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows))
    trials=[]
    for duration in (.40,.48,.64):
        candidate_cfg=replace(cfg,brake_durations_s=(duration,))
        built,error=ContinuationCache().build(sim,program,planned['commands'],candidate_cfg)
        trial=dict(duration_s=duration,feasible=built is not None,first_failure=error)
        if built:
            c=built['cert'];y=c.trace['phase']=='Yield'
            np.savez_compressed(out/f'T{round(duration*1000):03d}_native_trace.npz',**c.trace)
            np.savez_compressed(out/f'T{round(duration*1000):03d}_commands.npz',commands=c.commands,requested=c.requested_commands)
            write(out/f'T{round(duration*1000):03d}_known_program.json',built['program'].to_dict())
            trial.update(minimum_banks_J=c.trace['balances'].min(axis=0),paired_reserves_J=c.remaining_reserves(0),
                maximum_force_N=float(c.trace['Fn'].max()),maximum_tool_speed_m_s=float(np.linalg.norm(c.trace['tool_v'],axis=1).max()),
                joint_stop_speed_max_rad_s=c.terminal.metadata['handoff_joint_speed_max_rad_s'],
                strict_Yield_entry_s=c.terminal.metadata['yield_entry_time_s'],
                max_positive_Yield_pH_W=float(max(0,c.trace['pH'][y].max())),
                positive_Yield_work_J=float(np.maximum(c.trace['pH'][y],0).sum()*.00025),
                ledger_closure_max_J=float(abs(c.trace['ledger_error']).max()))
        trials.append(trial);write(out/'trials.json',trials)
        print('BRAKE_DURATION',duration,'feasible',built is not None,'failure',error,flush=True)
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows))
    summary=dict(source=str(source),source_archive_sha256=hashes,actual_source_time_s=target,
        source_snapshot_sha256=snapshot_signature(initial),source_controller_sha256=before[1],
        native_history_steps=ix,native_q_v_bitwise_match=True,
        requested_torque_max_error_Nm=max_request,actual_actuator_max_error_Nm=max_actuator_error,
        actuator_power_crosscheck_max_error_W=max_power_error,actuator_power_crosscheck_tolerance_W=1e-12,
        chronological_post_settlement_ledger_bitwise_match=True,
        reverse_logged_start_balance_max_roundoff_J=max_energy_error,
        chronological_ledger_max_error_J=0.,paid_jumps_replayed=transfer_index,
        causal_ledger_closure_J=ledger.closure(),queued_packets=queued,
        reconstructed_private_prefix_steps=len(planned['commands']),unissued_successor_time_s=float(successor.state[0]),
        unissued_successor_snapshot_sha256=snapshot_signature(successor),initial_actual_banks_J=initial.balances,
        original_rejection=expected,new_duration_trials=trials,actual_source_unchanged=before==after,
        seconds=perf_counter()-started,
        scope='private unissued-candidate reconstruction; no actual full-run reset, no control law/gain/guard/limit/input/bank changes; only duration candidates differ')
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True,type=Path)
    p.add_argument('--out',required=True,type=Path);a=p.parse_args(argv)
    r=run(a.source,a.out)
    print(json.dumps({k:r[k] for k in ('actual_source_time_s','source_snapshot_sha256',
        'native_q_v_bitwise_match','requested_torque_max_error_Nm','chronological_ledger_max_error_J',
        'unissued_successor_time_s','new_duration_trials','actual_source_unchanged','seconds')},
        default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)),flush=True)


if __name__=='__main__':main()
