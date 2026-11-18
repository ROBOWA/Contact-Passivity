"""Causal replay of the actual ordinary-Yield endpoint, then unchanged Recover proposal.
No recovered state is inserted into a full run. All historical commands/forces
are past records; the private future uses only the declared known input model.
"""
import argparse,json,hashlib
from pathlib import Path
from time import perf_counter
import numpy as np
from .stage7_failure_probe import history_computes_nominal

def probe_recovery(source,out):
    # Imports are lazy: the analytical Stage5 diagnostic module has no native
    # dependency or callbacks. This separate driver is explicitly opt-in.
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastReplay,FastSnapshot,snapshot_signature
    from .compliant_yield import apply_torque_limits
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .recover_reference import RecoverCircularForceController,RecoveryConfig
    from .continuous_demo import DemoConfig,physical_nominal,private_clone,advance_private,Predictor,state
    from .demo_runtime import RuntimeContactLedger
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from . import demo_qp
    from .stage5_feasibility import HardProblem,save_problem,diagnose_hard_rows,load_problem
    source=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    read=lambda name:json.loads((source/name).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    source_summary=read('summary.json');target=source_summary['end_time_s'];expected=source_summary['first_failure']['detail'];future=expected['time_s']
    program=CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    recover_at=next((e['time'] for e in events if e['kind']=='verified_recover_started'),None)
    target_index=len(log['t']);cursor=0;max_request=0.;recovered=False
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request,recovered
            k=cursor;row=rows[k//4];now=float(data.time)
            previous=entry.previous if k==0 else log['tau_a'][k-1]
            snapshot=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][k]),
                float(log['B_H_start'][k]),1.,1.+config.b_E0_J,config.H_cap_J,previous.copy())
            if recover_at is not None and not recovered and abs(now-recover_at)<1e-8:
                d,*_=common._evaluate(snapshot)
                self.original=RecoverCircularForceController.from_controller(self.original,d,
                    config=RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2));recovered=True
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snapshot,common)
                finally:sim.controller=held
                self.original=controller
                if row.get('requested_Nm') is None:raise RuntimeError('missing actual causal request record')
                error=float(abs(request-np.asarray(row['requested_Nm'])).max());max_request=max(max_request,error)
                if error>1e-10:raise RuntimeError(f'causal nominal request mismatch at {now}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][k]-request))>1e-10)
            self.tau_cmd=log['ctrl'][k].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):
            observe=getattr(self.original,'observe',None)
            if observe is not None:observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    started=perf_counter();failure=None
    try:
        for cursor in range(target_index):
            if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
                raise RuntimeError(f'native q/v bitwise mismatch at {sim.data.time}')
            sim.advance(1)
        if abs(float(sim.data.time)-target)>1e-8:raise RuntimeError('actual end clock mismatch')
    except Exception as exc:failure=str(exc)
    sim.controller=held.original
    record=dict(actual_source_time_s=target,prospective_failure_time_s=future,native_steps=target_index,
        q_v_bitwise_match=failure is None,requested_torque_max_error_Nm=max_request,
        requested_torque_existing_tolerance_Nm=1e-10,controller_recovery_reconstructed=recovered,
        reconstruction_seconds=perf_counter()-started,first_failure=failure,
        driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        history='recorded actual commands/past known forces; no past QP or backup solve',
        prospective='current sampled state/candidate input/known force program; no realized future force oracle')
    if failure:
        (out/'reconstruction.json').write_text(json.dumps(record,indent=2)+'\n');return record
    from . import continuous_demo as cont
    from . import demo_recovery
    from .dual_supervisor import SupervisorConfig,Mode
    from .recovery_supervisor import RecoverySupervisor
    from .recover_reference import tcp_kinematics
    from .oracle_physics import restore_state
    import mujoco
    final=np.asarray(source_summary['final_balances_J']);snapshot=FastSnapshot(integration_state(sim.model,sim.data),float(1.+final[0]),float(final[1]),1.,1.+config.b_E0_J,config.H_cap_J,log['tau_a'][-1].copy())
    HybridSnapshot.capture(sim,snapshot.E_c,snapshot.previous,np.zeros(sim.model.nv)).save(out/'actual_end_anchor.npz',B_H=snapshot.B_H,E_min=1.,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    for t in log['t']:paid.observe_contact(float(t),program.contact_active(float(t)))
    paid.observe_contact(float(sim.data.time),program.contact_active(float(sim.data.time)))
    obs=RuntimeContactLedger(sim,LedgerConfig(snapshot.E_c,1.,snapshot.B_H,snapshot.E_cap,snapshot.H_cap),paid,program,carry_previous_known=True);sim.power_observer=obs;sim.disturbance=obs.human.apply
    manager=RecoverySupervisor(SupervisorConfig(eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J,gamma_E_J_s=config.gamma_E_J_s,gamma_H_J_s=config.gamma_H_J_s,yield_power_tolerance_W=1e-7))
    assert rows[-1]['mode']=='Yield';manager.mode=Mode.YIELD;manager.theta_qp=np.asarray(rows[-1]['theta_qp_J']);manager.theta_sw=np.asarray(rows[-1]['raw_theta_J'])
    record.update(actual_source_mode='Yield',contact_observation=vars(paid.contact),manager_scope='fresh component-only ordinary-Yield mode/config/thresholds from actual source; no full packet queue or supervisor clone claimed',financial_source='actual endpoint banks; no reset')
    holder={};captures=[];original_clone=cont.private_clone;original_nominal=cont.physical_nominal;original_replay=FastReplay.replay;original_candidate=cont.candidate
    def clone(*args,**kw):
        b=original_clone(*args,**kw);holder['branch']=b;return b
    def nominal(*args,**kw):
        request,controller=original_nominal(*args,**kw);holder.update(request=request.copy(),computed_controller=controller);return request,controller
    calls=dict(candidate=0)
    def candidate(*args,**kw):calls['candidate']+=1;return original_candidate(*args,**kw)
    def replay(checker,s,tau):
        result=original_replay(checker,s,tau)
        if result.accepted:return result
        label='truth' if checker.sim_truth else 'predictor';folder=out/label;folder.mkdir(exist_ok=True)
        np.savez_compressed(folder/'failed_native_trace.npz',**result.trace);np.savez_compressed(folder/'failed_snapshot.npz',state=s.state,previous=s.previous,E_c=s.E_c,B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap,tau=tau)
        branch=holder['branch'];HybridSnapshot.capture(branch,s.E_c,s.previous,np.zeros(branch.model.nv)).save(folder/'private_before_step.npz',B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap)
        m=checker.model;d=mujoco.MjData(m);restore_state(m,d,s.state);d.ctrl[checker.arm.actuator_ids]=tau;mujoco.mj_step1(m,d);point,vh,*_=checker.port.sample(d,np.zeros(3));force=program(float(d.time),point,vh);checker.port.apply(d,force,np.zeros(m.nv));mujoco.mj_forward(m,d)
        tip=m.geom('tool_tip').id;table=m.geom('tabletop').id;normal=d.geom_xmat[table].reshape(3,3)[:,2];top=d.geom_xpos[table]+normal*m.geom_size[table,2];radius=float(m.geom_size[tip,0]);gap=float((d.geom_xpos[tip]-top)@normal-radius)
        measured=checker.task.sample(d);ctrl=holder['computed_controller'];reference=ctrl.normal_traj(float(d.time));residual,names,tol,raw=checker.hard_values(s,result.trace);ix=int(np.argmax(residual))
        info=dict(label=label,time_s=float(s.state[0]),snapshot_sha256=snapshot_signature(s),accepted=result.accepted,reasons=result.reasons,limiting_row=dict(name=names[ix],raw_residual=float(raw[ix]),tolerance=float(tol[ix]),violation_after_tolerance=float(residual[ix])),force_samples_N=result.trace['Fn'].tolist(),force_endpoint_N=result.trace['Fn_end'].tolist(),pre_step_sphere_plane_gap_m=gap,pre_step_normal_velocity_m_s=float(measured['vc']@normal),sphere_radius_m=radius,normal_reference_position_velocity_acceleration=np.asarray(reference).tolist(),actual_tcp=tcp_kinematics(m,d,checker.tcp),computed_controller_status=ctrl.recovery_status,Recovery_created_s=ctrl.recovery_created_at,banks_before_J=s.balances.tolist(),minimum_banks_J=result.trace['balances'].min(axis=0).tolist(),human_force_peak_N=float(np.linalg.norm(result.trace['human_force'],axis=1).max()),torque_processing_peak_Nm=float(abs(np.asarray(tau)-holder['request']).max()))
        (folder/'diagnostic.json').write_text(json.dumps(info,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');captures.append(info);return result
    cont.private_clone=clone;cont.physical_nominal=nominal;cont.candidate=candidate;FastReplay.replay=replay
    try:prepared,error=demo_recovery.prepare_recovery(sim,program,manager,config,cont.ContinuationCache())
    finally:cont.private_clone=original_clone;cont.physical_nominal=original_nominal;cont.candidate=original_candidate;FastReplay.replay=original_replay
    truth=next((c for c in captures if c['label']=='truth'),None)
    record.update(reproduced_error=error,prepared=prepared is not None,failure_snapshot_hash_matches=truth is not None and truth['snapshot_sha256']==expected['sample_snapshot_sha256'],failure_time_matches=truth is not None and abs(truth['time_s']-future)<1e-8,truth_peak_matches=truth is not None and max(truth['force_samples_N'])==expected['truth_force_range_N'][1],candidate_calls=calls['candidate'],captures=captures,actual_source_unchanged=np.array_equal(integration_state(sim.model,sim.data),snapshot.state) and np.array_equal(state(sim).balances,snapshot.balances),scope='causal past then private unchanged NormalApproach proposal; no physical failed step or late anchor inserted into full run',total_seconds=perf_counter()-started)
    (out/'summary.json').write_text(json.dumps(record,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');return record


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',default='results/stage7_conformance_20261118/continuous_guard_ordered');p.add_argument('--out',required=True);a=p.parse_args(argv);r=probe_recovery(a.source,a.out);print(json.dumps({k:r.get(k) for k in ('q_v_bitwise_match','requested_torque_max_error_Nm','failure_snapshot_hash_matches','failure_time_matches','truth_peak_matches','candidate_calls','actual_source_unchanged','first_failure','reproduced_error','total_seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
