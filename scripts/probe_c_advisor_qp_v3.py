"""Offline current-state affine/native one-step input probes. No dispatch/mission.

The augmented source is actual. Alternate plateau spring forces are hypothetical
exogenous inputs at that SAME physical/controller/bank state, not logged forces.
No source state, guard, hard row, Level1 budget, fallback or accounting is changed.
"""
import argparse,json,hashlib,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];STUDY=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes';sys.path.insert(0,str(STUDY/'execution'))
import numpy as np,mujoco
from dataclasses import replace
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot,configured_fast_limits,snapshot_signature,model_signature
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.force_field import ForceFieldConfig,tracking_objective
from kuka_table_sim.continuous_demo import Predictor,physical_nominal
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.stage9_candidate import realized_candidate as candidate
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor

def plain(x):
 if isinstance(x,np.ndarray):return x.tolist()
 if isinstance(x,np.generic):return x.item()
 raise TypeError(type(x).__name__)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--sense',choices=['incoming','outgoing'],default='outgoing');ap.add_argument('--source-root',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);x=ap.parse_args();r=x.source_root;meta=json.loads((r/'preinput_snapshot.json').read_text());snap=HybridSnapshot.load(r/'preinput_snapshot.npz');raw=meta['config'];raw['force_field']=ForceFieldConfig(**raw['force_field']);cfg=GridConfig(**raw);sim=snap.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snap.previous
 with np.load(r/'preinput_snapshot.npz') as z:ec,bh,emin,ecap,hcap=[float(z[k]) for k in ['energy','B_H','E_min','E_cap','H_cap']]
 empty=CompositeHand.from_dict(meta['hand']);paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,no_contact_dwell_s=cfg.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J));obs=RuntimeContactLedger(sim,LedgerConfig(ec,emin,bh,ecap,hcap,cfg.controller_accounting,cfg.gravity_reference_z,native_force_upper_advisory=cfg.native_force_upper_advisory,task_dissipation_credit=cfg.task_dissipation_credit,task_credit_in_run=cfg.task_credit_in_run),paid,empty,carry_previous_known=True);sim.power_observer=obs;s=FastSnapshot.capture(sim,obs.ledger)
 assert snapshot_signature(s)==meta['snapshot_sha256'];assert controller_state_hash(sim.controller)==meta['controller_sha256'];assert model_signature(sim.model)==model_signature(mujoco.MjModel.from_binary_path(str(r/'native_model.mjb')))
 limits=configured_fast_limits(cfg,force_low_N=cfg.Track_force_low_N);common=CommonBrakeRollout(sim,hand=empty,config=BrakeConfig(limits=limits,yield_duration_s=cfg.yield_s));request,_=physical_nominal(sim,s,common);nominal=apply_torque_limits(request,s.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),sim.timing.control_period);pred=Predictor(sim,hand=empty,normal_time_scale=1.05,limits=limits,config=cfg);linear=pred.linearize(s,nominal);H0=tracking_objective(sim.arm.torque_limit,linear)[0];G=linear['GH'];C=G@np.linalg.solve(H0,G.T);v=linear['vH0_plus'];names=linear['hard_names'];fnids=[i for i,n in enumerate(names) if 'force_endpoint_upper' in n];assert fnids,names;fnJ=linear['hard_A'][fnids[-1]]
 forces=[];designs=[]
 for norm in [1.,1.5,2.]:
  activation=1.;w=cfg.force_field.weight;gamma=cfg.force_field.target_speed_m_s*np.tanh(cfg.force_field.gain_m_s_N*norm/cfg.force_field.target_speed_m_s)/norm;H=H0+w*G.T@G;T=np.linalg.solve(H,w*G.T);a=fnJ@T;b=float(a@v/gamma);f0=a*b/(a@a)
  if f0@f0>norm*norm:designs.append(dict(norm=norm,feasible_plane=False));continue
  u=-v+a*(a@v)/(a@a);u/=np.linalg.norm(u)
  for sign in [1,-1]:
   force=f0+sign*np.sqrt(norm*norm-f0@f0)*u;delta=T@(gamma*force-v);dv=G@delta;designs.append(dict(norm=norm,force=force,predicted_delta_v=dv,Fn_endpoint_affine_delta=float(fnJ@delta),unconstrained_delta_tau=delta,outgoing_at_source_W=float(-force@v)))
   if sign==(1 if x.sense=='outgoing' else -1):forces.append(force)
 results=[];point=pred.port.sample(pred.data,np.zeros(3))[0] if False else linear['center'].trace['human_point'][0];now=float(s.state[0])
 for force in forces:
  norm=float(np.linalg.norm(force));u=force/norm;K=30.;anchor=QuinticAnchor(point+force/K,point+force/K,now-.4,4.);hand=SmoothHandAnchor(anchor,K*np.outer(u,u),np.zeros((3,3)),start=now-.4,ramp=.1,hold=3.8,body=cfg.human_body,local=cfg.human_local);com=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(limits=limits,yield_duration_s=cfg.yield_s));request,_=physical_nominal(sim,s,com);nom=apply_torque_limits(request,s.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),sim.timing.control_period);p=Predictor(sim,hand=hand,normal_time_scale=1.05,limits=limits,config=cfg);truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits);base=truth.replay(s,nom);res,row,reason=candidate(sim,s,nom,hand,np.asarray(meta['theta_qp']),p,truth)
  detail=dict(hypothetical_plateau_force_world=force,reason=reason,qp=row,nominal_true_Fn=base.trace['Fn'],nominal_true_vH_end=base.trace['human_v_end'][-1])
  if res is not None:detail.update(true_Fn=res.trace['Fn'],true_Fn_end=res.trace['Fn_end'],true_vH_end=res.trace['human_v_end'][-1],human_work_J=float(res.trace['pH'].sum()*.00025),endpoint_change_vs_nominal=res.trace['human_v_end'][-1]-base.trace['human_v_end'][-1])
  results.append(detail)
 assert snapshot_signature(FastSnapshot.capture(sim,obs.ledger))==meta['snapshot_sha256'];assert controller_state_hash(sim.controller)==meta['controller_sha256']
 out=dict(scope=__doc__,source_time_s=now,source_snapshot_sha256=meta['snapshot_sha256'],C=C,v0_plus=v,force_row=names[fnids[-1]],designs=designs,one_step_plateau_probes=results,source_hashes={str(p):sha(p) for p in [r/'preinput_snapshot.npz',r/'preinput_snapshot.json',Path(__file__)]},limitations='No onset/history/admission/backup or continuous-contact guarantee for hypothetical inputs. Force design only; no relaxed rows/budgets and no executed alternative. Original current state unchanged.')
 x.out.write_text(json.dumps(out,indent=2,default=plain)+'\n');print(json.dumps({'source_time_s':now,'C':C.tolist(),'v0_mm_s':(v*1000).tolist(),'designs':designs},default=plain,indent=2))
if __name__=='__main__':main()
