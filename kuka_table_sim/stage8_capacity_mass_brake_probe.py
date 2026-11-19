"""Isolated fixed mass-damping Brake experiment; no production policy override.

The deceleration request is EXACTLY the existing requested_yield_torque law.
Its commands remain Brake until the original stopped-entry and outgoing-power
checks pass at a declared horizon. The complete original-model reactive force
program and fixed-piY suffix must then pass. Every real native debit is retained.
"""
from dataclasses import replace
import argparse,json
from pathlib import Path
from time import perf_counter
import numpy as np

POLICY='diagnostic-fixed-shared-piY-mass-damping-Brake-v1'


def mass_damped_plan(self,augmented):
    """Worker-local alternate finite piB using unchanged native checker paths."""
    from .common_brake import AugmentedBrakeState
    from .dual_fast_step import FastSnapshot
    from .compliant_yield import requested_yield_torque
    if isinstance(augmented,FastSnapshot):
        d,*_=self._evaluate(augmented)
        augmented=AugmentedBrakeState(augmented,float(d.time))
    started=perf_counter();initial=augmented.snapshot;current=initial
    snapshots=[initial];commands=[];requests=[];phases=[];parts=[]
    pending=augmented.pending_commands
    if pending is None:pending=np.tile(initial.previous,(self.config.initial_delay_steps,1))
    metadata=dict(policy=POLICY,decay_torque='EXACT existing requested_yield_torque; no gain or torque-channel change',
        captured_time_s=augmented.captured_time_s,task_mode=augmented.task_mode,
        contact_mode=augmented.contact_mode,task_phase_rad=augmented.task_phase_rad,
        frozen_task_phase=True,human_anchor_phase=augmented.human_anchor_phase,
        brake_duration_s=self.config.brake_duration_s,yield_duration_s=self.config.yield_duration_s,
        yield_entry_time_s=None,pending_commands_count=len(pending))
    if np.any(initial.balances<0):
        failure=dict(kind='initial_floor_crossing',phase=augmented.task_mode,time_s=augmented.captured_time_s,
            balances_J=initial.balances.tolist(),beyond_tolerance=bool(np.any(initial.balances < -self.config.limits.energy_tolerance_J)))
        return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    d,*_=self._evaluate(initial)
    if abs(float(d.time)-augmented.captured_time_s)>1e-8:raise ValueError('actual captured clock differs')
    for request in pending:
        current,failure=self._advance(current,request,'Delay',snapshots,commands,requests,phases,parts)
        if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    for _ in range(round(self.config.brake_duration_s/self.Tf)):
        d,*_=self._evaluate(current)
        request=requested_yield_torque(self.model,d,self.replay.arm,self.yield_config)
        current,failure=self._advance(current,request,'Brake',snapshots,commands,requests,phases,parts)
        if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    d,point,vh,force=self._evaluate(current)
    power=-float(force@vh)
    metadata.update(brake_end_time_s=float(d.time),handoff_joint_speed_max_rad_s=float(abs(d.qvel).max()),
        handoff_point_speed_m_s=float(np.linalg.norm(vh)),handoff_point_velocity_m_s=vh.tolist(),
        handoff_human_force_N=force.tolist(),handoff_p_H_W=power,
        active_point_scope='current independently known force/point velocity and nonpositive outgoing power; original 1 mm/s quintic target was a reference, not an added hard speed bound')
    if abs(d.qvel).max()>self.config.joint_stop_speed_rad_s:
        failure=dict(kind='brake_handoff_not_stopped',phase='Brake',time_s=float(d.time),joint_speed_max_rad_s=float(abs(d.qvel).max()))
        return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    if power>self.config.yield_pH_tolerance_W:
        failure=dict(kind='brake_handoff_positive_human_power',phase='Brake',time_s=float(d.time),p_H_W=power,tolerance_W=self.config.yield_pH_tolerance_W)
        return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    metadata['yield_entry_time_s']=float(d.time)
    for _ in range(round(self.config.yield_duration_s/self.Tf)):
        d,*_=self._evaluate(current)
        request=requested_yield_torque(self.model,d,self.replay.arm,self.yield_config)
        current,failure=self._advance(current,request,'Yield',snapshots,commands,requests,phases,parts)
        if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,started,metadata)
    return self._finish(initial,snapshots,commands,requests,phases,parts,None,started,metadata)


def run(anchor,out):
    from .energy_state import HybridSnapshot
    from .circular_reference import make_circle_sim
    from .demo_hands import CompositeHand
    from .continuous_demo import DemoConfig,ContinuationCache,state,write,controller_energy_cap
    from .demo_runtime import RuntimeContactLedger,controller_state_hash
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .dual_fast_step import snapshot_signature
    from .common_brake import CommonBrakeRollout
    anchor,out=Path(anchor),Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    prior=json.loads((anchor/'summary.json').read_text())
    assert prior['native_q_v_bitwise_match'] and prior['requested_torque_max_error_Nm']==0
    cfg=DemoConfig(**json.loads((anchor/'config.json').read_text())['config'])
    cfg=replace(cfg,brake_durations_s=(.08,.12,.16,.24,.32))
    saved=HybridSnapshot.load(anchor/'actual_source_anchor.npz');sim=saved.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=saved.previous
    base=CompositeHand.from_dict(json.loads((anchor/'known_main_program.json').read_text()))
    with np.load(anchor/'actual_source_anchor.npz') as z:BH=float(z['B_H'])
    obs=RuntimeContactLedger(sim,LedgerConfig(float(saved.energy),1.,BH,controller_energy_cap(cfg),cfg.H_cap_J),
        PaidRecovery(PaidConfig()),base,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    with np.load(anchor/'candidate_commands.npz') as z:commands=z['commands'].copy()
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows),repr(vars(obs.paid)))
    original=CommonBrakeRollout.plan;captures=[]
    def isolated(checker,*args,**kwargs):
        r=mass_damped_plan(checker,*args,**kwargs);captures.append((checker,r));return r
    CommonBrakeRollout.plan=isolated
    try:built,error=ContinuationCache().build(sim,base,commands,cfg,reference='Track-'+POLICY)
    finally:CommonBrakeRollout.plan=original
    rows=[]
    for j,(checker,r) in enumerate(captures):
        T=checker.config.brake_duration_s
        np.savez_compressed(out/f'trial_{j:02d}_T{round(T*1000):03d}_trace.npz',**r.trace)
        np.savez_compressed(out/f'trial_{j:02d}_T{round(T*1000):03d}_commands.npz',commands=r.commands,requested=r.requested_commands)
        rows.append(dict(index=j,T_s=T,feasible=r.feasible,first_failure=r.first_failure,metadata=r.metadata,
            maximum_tool_speed_m_s=float(np.linalg.norm(r.trace['tool_v'],axis=1).max()),
            maximum_force_N=float(r.trace['Fn'].max()),minimum_banks_J=r.trace['balances'].min(axis=0),
            paired_reserves_J=r.reserves_J,seconds=r.seconds))
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,len(obs.rows),repr(vars(obs.paid)))
    summary=dict(policy=POLICY,source=str(anchor),source_time_s=float(sim.data.time),source_E_cap_J=controller_energy_cap(cfg),
        brake_durations_s=cfg.brake_durations_s,feasible=built is not None,first_failure=error,
        actual_source_unchanged=before==after,trial_results=rows,
        scope='worker-local isolated plan override; exact original pending/actuator/native/account/physical gates; no production strategy change',seconds=perf_counter()-started)
    if built:
        c=built['cert'];y=c.trace['phase']=='Yield'
        np.savez_compressed(out/'selected_full_certificate_trace.npz',**c.trace)
        np.savez_compressed(out/'selected_full_certificate_commands.npz',commands=c.commands,requested=c.requested_commands)
        write(out/'selected_force_program.json',built['program'].to_dict())
        summary.update(selected_duration_s=built['selected_brake_duration_s'],brake_candidate_trials=built['brake_candidate_trials'],
            minimum_banks_J=c.trace['balances'].min(axis=0),paired_reserves_J=c.remaining_reserves(0),
            maximum_tool_speed_m_s=float(np.linalg.norm(c.trace['tool_v'],axis=1).max()),maximum_force_N=float(c.trace['Fn'].max()),
            max_positive_Yield_pH_W=float(max(0,c.trace['pH'][y].max())),positive_Yield_work_J=float(np.maximum(c.trace['pH'][y],0).sum()*.00025),
            strict_Yield_entry_s=c.terminal.metadata['yield_entry_time_s'],handoff_joint_speed_max_rad_s=c.terminal.metadata['handoff_joint_speed_max_rad_s'],
            ledger_closure_max_J=float(abs(c.trace['ledger_error']).max()))
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--anchor',required=True);p.add_argument('--out',required=True);a=p.parse_args(argv)
    r=run(a.anchor,a.out)
    print(json.dumps({k:r.get(k) for k in ('feasible','selected_duration_s','first_failure','minimum_banks_J','maximum_tool_speed_m_s','maximum_force_N','max_positive_Yield_pH_W','handoff_joint_speed_max_rad_s','actual_source_unchanged','seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
