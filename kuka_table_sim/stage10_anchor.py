"""Causal Stage9 Track anchor: recorded past physical inputs, no future oracle."""
import argparse, hashlib, json
from pathlib import Path
from time import perf_counter
import numpy as np


def build(source,out,target_s=56.879):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastSnapshot,snapshot_signature
    from .dual_ledger import DualLedger,LedgerConfig
    from .demo_hands import CompositeHand
    from .demo_runtime import controller_state_hash
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .continuous_demo import physical_nominal,write,controller_energy_cap
    from .stage9_study import RoundsConfig
    from .stage7_failure_probe import history_computes_nominal
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False);start=perf_counter()
    cfg=RoundsConfig(**json.loads((source/'config.json').read_text())['config'])
    rows=json.loads((source/'ticks.json').read_text());transfers=json.loads((source/'transfers.json').read_text())
    program=CompositeHand.from_dict(json.loads((source/'entry_Yield.json').read_text())['without_secondary'])
    with np.load(source/'physical_log.npz') as z:
        ix=int(np.argmin(abs(z['t']-target_s)))
        if abs(z['t'][ix]-target_s)>1e-9:raise ValueError('target must be an actual archived native node')
        a={k:z[k][:ix+1].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','P_a','p_H','E_c','B_H')}
    if ix%4:raise ValueError('fast boundary required')
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    with np.load(source/'initial.npz') as z:BH0=float(z['B_H'])
    ledger=DualLedger(LedgerConfig(float(entry.energy),1.,BH0,controller_energy_cap(cfg),cfg.H_cap_J))
    port=HumanPort(sim.model,program.body,program.local);common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=cfg.yield_s))
    cursor=0;pay=0;max_request=0.
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request
            row=rows[cursor//4];previous=entry.previous if cursor==0 else a['tau_a'][cursor-1]
            snap=FastSnapshot(integration_state(sim.model,data),ledger.state.E_c,ledger.state.B_H,1.,controller_energy_cap(cfg),cfg.H_cap_J,previous.copy())
            if not history_computes_nominal(row):raise ValueError('Track-only causal anchor; no mode teleport/recovery initialization')
            held=sim.controller;sim.controller=self.original
            try:request,controller=physical_nominal(sim,snap,common)
            finally:sim.controller=held
            self.original=controller;err=float(abs(request-np.asarray(row['requested_Nm'])).max());max_request=max(max_request,err)
            if err>1e-10:raise RuntimeError(f'causal request mismatch {data.time}: {err}')
            self.original.filter_intervened=bool(np.max(abs(a['tau_a'][cursor]-request))>1e-10)
            self.tau_cmd=a['ctrl'][cursor].copy();return self.tau_cmd.copy()
        def observe(self,m,d,t):self.original.observe(m,d,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held;sim.disturbance=lambda t,d:port.apply(d,a['human_force'][cursor],np.zeros(sim.model.nv))
    for cursor in range(ix+1):
        now=float(sim.data.time)
        while pay<len(transfers) and transfers[pay]['time_s']<=now+1e-9:
            p=transfers[pay]
            if p['time_s']<now-1e-9:raise RuntimeError('skipped payment')
            np.testing.assert_array_equal(ledger.state.b_E,p['before_J'][0]);np.testing.assert_array_equal(ledger.state.B_H,p['before_J'][1]);ledger.paid_refill(float(p['delta_J']));pay+=1
        np.testing.assert_array_equal(sim.data.qpos,a['q'][cursor]);np.testing.assert_array_equal(sim.data.qvel,a['qvel'][cursor])
        if cursor==ix:break
        sim.advance(1);np.testing.assert_array_equal(sim.data.qfrc_actuator,a['tau_a'][cursor])
        ledger.settle(sim.model.opt.timestep,P_a=float(a['P_a'][cursor]),p_H=float(a['p_H'][cursor]))
        np.testing.assert_array_equal([ledger.state.E_c,ledger.state.B_H],[a['E_c'][cursor],a['B_H'][cursor]])
    sim.controller=held.original;previous=a['tau_a'][ix-1].copy()
    snap=FastSnapshot(integration_state(sim.model,sim.data),ledger.state.E_c,ledger.state.B_H,1.,controller_energy_cap(cfg),cfg.H_cap_J,previous)
    HybridSnapshot.capture(sim,snap.E_c,previous,np.zeros(sim.model.nv)).save(out/'anchor.npz',B_H=snap.B_H,E_min=1.,E_cap=snap.E_cap,H_cap=snap.H_cap)
    meta=dict(source=str(source.resolve()),target_s=float(sim.data.time),native_steps_reconstructed=ix,payments_replayed=pay,
        snapshot_sha256=snapshot_signature(snap),controller_sha256=controller_state_hash(sim.controller),
        q_v_torque_and_post_settlement_bitwise=True,nominal_requested_max_error_Nm=max_request,balances_J=snap.balances,
        circle=vars(sim.controller.circle),reference_origin_m=sim.controller.x_ref,seconds=perf_counter()-start,
        source_files={n:hashlib.sha256((source/n).read_bytes()).hexdigest() for n in ('initial.npz','config.json','physical_log.npz','ticks.json','transfers.json')},
        scope='actual baseline Track/fullH physical/controller/accounts; component readmission uses fresh common continuation/timers, no original supervisor snapshot claim; past forces only')
    write(out/'source.json',meta);return meta

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--source',required=True,type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--time',type=float,default=56.879);a=p.parse_args();r=build(a.source,a.out,a.time);print(json.dumps({k:r[k] for k in ('target_s','snapshot_sha256','native_steps_reconstructed','balances_J','nominal_requested_max_error_Nm','seconds')},default=lambda x:x.tolist()))
