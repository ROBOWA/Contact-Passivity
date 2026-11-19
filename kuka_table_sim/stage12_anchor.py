"""Causal native reconstruction of the saved Stage11 pre-third Track state.

This rebuild is provenance, not a newly applied experimental outcome. New
Stage12 components subsequently get fresh certificates and contact dwell.
"""
import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np


def build(source,out,target_s=60.879):
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastSnapshot,snapshot_signature
    from .dual_ledger import DualLedger,LedgerConfig,gravity_potential_at_q
    from .demo_hands import CompositeHand
    from .demo_runtime import controller_state_hash
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .continuous_demo import physical_nominal,write,controller_energy_cap
    from .stage11_study import GravityProximalConfig
    from .stage7_failure_probe import history_computes_nominal
    source,out=Path(source),Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    cfg=GravityProximalConfig(**json.loads((source/'config.json').read_text())['config'])
    if cfg.controller_accounting!='gravity_settled':raise ValueError('actual Stage11 gravity-settled source required')
    rows=json.loads((source/'ticks.json').read_text());payments=json.loads((source/'transfers.json').read_text())
    original=CompositeHand.from_dict(json.loads((source/'entry_Yield.json').read_text())['without_secondary'])
    program=CompositeHand(tuple(e for e in original.episodes if e.start<target_s),body=original.body,local=original.local)
    with np.load(source/'physical_log.npz',allow_pickle=False) as z:
        ix=int(np.argmin(abs(z['t']-target_s)))
        if abs(z['t'][ix]-target_s)>1e-9 or ix%4:raise ValueError('actual archived fast boundary required')
        names=('t','q','qvel','q_end','tau_a','ctrl','human_force','P_a','p_H','E_c','B_H','delta_U_g_J')
        a={k:z[k][:ix+1].copy() for k in names}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    with np.load(source/'initial.npz') as z:BH0=float(z['B_H'])
    ledger=DualLedger(LedgerConfig(float(entry.energy),1.,BH0,controller_energy_cap(cfg),cfg.H_cap_J,
        cfg.controller_accounting,cfg.gravity_reference_z))
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=cfg.yield_s))
    cursor=0;pay=0;max_request=0.;max_du=0.;scratch=mujoco.MjData(sim.model)
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request
            row=rows[cursor//4];previous=entry.previous if cursor==0 else a['tau_a'][cursor-1]
            if not history_computes_nominal(row):raise ValueError('Track-only causal source required')
            snap=FastSnapshot(integration_state(sim.model,data),ledger.state.E_c,ledger.state.B_H,1.,
                controller_energy_cap(cfg),cfg.H_cap_J,previous.copy(),cfg.controller_accounting,cfg.gravity_reference_z)
            held=sim.controller;sim.controller=self.original
            try:request,controller=physical_nominal(sim,snap,common)
            finally:sim.controller=held
            self.original=controller;error=float(abs(request-np.asarray(row['requested_Nm'])).max())
            max_request=max(max_request,error)
            if error>1e-10:raise RuntimeError(f'causal request mismatch {data.time}: {error}')
            self.original.filter_intervened=bool(np.max(abs(a['tau_a'][cursor]-request))>1e-10)
            self.tau_cmd=a['ctrl'][cursor].copy();return self.tau_cmd.copy()
        def observe(self,m,d,t):self.original.observe(m,d,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,a['human_force'][cursor],np.zeros(sim.model.nv))
    for cursor in range(ix+1):
        now=float(sim.data.time)
        while pay<len(payments) and payments[pay]['time_s']<=now+1e-9:
            payment=payments[pay]
            if payment['time_s']<now-1e-9:raise RuntimeError('skipped archived payment')
            np.testing.assert_array_equal(ledger.state.b_E,payment['before_J'][0])
            np.testing.assert_array_equal(ledger.state.B_H,payment['before_J'][1])
            ledger.paid_refill(float(payment['delta_J']));pay+=1
        np.testing.assert_array_equal(sim.data.qpos,a['q'][cursor]);np.testing.assert_array_equal(sim.data.qvel,a['qvel'][cursor])
        if cursor==ix:break
        ug0=gravity_potential_at_q(sim.model,sim.data.qpos,cfg.gravity_reference_z,scratch)
        sim.advance(1);np.testing.assert_array_equal(sim.data.qfrc_actuator,a['tau_a'][cursor])
        np.testing.assert_array_equal(sim.data.qpos,a['q_end'][cursor])
        du=gravity_potential_at_q(sim.model,sim.data.qpos,cfg.gravity_reference_z,scratch)-ug0
        max_du=max(max_du,abs(du-a['delta_U_g_J'][cursor]))
        np.testing.assert_array_equal(du,a['delta_U_g_J'][cursor])
        ledger.settle(sim.model.opt.timestep,P_a=float(a['P_a'][cursor]),p_H=float(a['p_H'][cursor]),delta_U_g_J=du)
        np.testing.assert_array_equal([ledger.state.E_c,ledger.state.B_H],[a['E_c'][cursor],a['B_H'][cursor]])
    sim.controller=held.original;previous=a['tau_a'][ix-1].copy()
    snapshot=FastSnapshot(integration_state(sim.model,sim.data),ledger.state.E_c,ledger.state.B_H,1.,
        controller_energy_cap(cfg),cfg.H_cap_J,previous,cfg.controller_accounting,cfg.gravity_reference_z)
    HybridSnapshot.capture(sim,snapshot.E_c,previous,np.zeros(sim.model.nv)).save(out/'anchor.npz',
        B_H=snapshot.B_H,E_min=1.,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
    last_end=max((e.end for e in program.episodes),default=float(
        json.loads((source/'config.json').read_text())['initial_time_s']))
    meta=dict(schema='stage12-stage11-causal-anchor-v1',source=str(source.resolve()),target_s=float(sim.data.time),
        native_steps_reconstructed=ix,payments_replayed=pay,snapshot_sha256=snapshot_signature(snapshot),
        controller_sha256=controller_state_hash(sim.controller),q_v_torque_accounts_bitwise=True,
        nominal_requested_max_error_Nm=max_request,native_deltaUg_max_error_J=max_du,balances_J=snapshot.balances,
        actual_source_no_contact_since_s=last_end,source_no_contact_elapsed_s=float(sim.data.time)-last_end,
        circle=vars(sim.controller.circle),reference_origin_m=sim.controller.x_ref,wall_seconds=perf_counter()-began,
        source_files={n:hashlib.sha256((source/n).read_bytes()).hexdigest() for n in
            ('initial.npz','config.json','physical_log.npz','ticks.json','transfers.json')},
        scope='causally reconstructed archived physical/controller/applied-torque and settled accounts; new component readmission uses same values and fresh supervisor/dwell/joint certificate; no archived result relabeled as Stage12 execution')
    write(out/'source.json',meta);return meta


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--time',type=float,default=60.879);args=p.parse_args();result=build(args.source,args.out,args.time)
    print(json.dumps({k:result[k] for k in ('target_s','native_steps_reconstructed','balances_J','nominal_requested_max_error_Nm','native_deltaUg_max_error_J','wall_seconds')},default=lambda x:x.tolist()))
