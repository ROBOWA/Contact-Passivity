"""Deterministic offline local force-direction screen; no alternative executed.

Real augmented source states remain unchanged. Fixed hypothetical plateau forces
and a separately declared opt-in field config are evaluated with ORIGINAL QP,
actuator realization and native one-step checks. No guard/cache/backup claim.
"""
import argparse,json,hashlib,sys,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];STUDY=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes';sys.path.insert(0,str(STUDY/'execution'))
from dataclasses import replace,asdict
import numpy as np,mujoco
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot,configured_fast_limits,snapshot_signature
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.force_field import ForceFieldConfig
from kuka_table_sim.continuous_demo import Predictor,physical_nominal
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.stage9_candidate import realized_candidate
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor

def plain(x):
 if isinstance(x,np.ndarray):return x.tolist()
 if isinstance(x,np.generic):return x.item()
 raise TypeError(type(x).__name__)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def source(root,reconstructed,weight,gain):
 meta=json.loads((root/('REPLAY.json' if reconstructed else 'preinput_snapshot.json')).read_text());file=root/('actual_reconstructed.npz' if reconstructed else 'preinput_snapshot.npz');snap=HybridSnapshot.load(file);raw=dict(meta['config']);raw['force_field']=ForceFieldConfig(**raw['force_field']);cfg=GridConfig(**raw);sim=snap.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snap.previous
 with np.load(file) as z:ec,bh,emin,ecap,hcap=[float(z[k]) for k in ['energy','B_H','E_min','E_cap','H_cap']]
 hand=CompositeHand.from_dict(meta['hand']);paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,no_contact_dwell_s=cfg.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J));obs=RuntimeContactLedger(sim,LedgerConfig(ec,emin,bh,ecap,hcap,cfg.controller_accounting,cfg.gravity_reference_z,native_force_upper_advisory=cfg.native_force_upper_advisory,task_dissipation_credit=cfg.task_dissipation_credit,task_credit_in_run=cfg.task_credit_in_run),paid,hand,carry_previous_known=True);sim.power_observer=obs;s=FastSnapshot.capture(sim,obs.ledger);assert snapshot_signature(s)==meta['snapshot_sha256'];assert controller_state_hash(sim.controller)==meta['controller_sha256']
 ff=ForceFieldConfig(enabled=True,weight=weight,gain_m_s_N=gain);cfg=replace(cfg,force_field=ff);sim.controller.force_field_config=ff
 return dict(sim=sim,s=s,cfg=cfg,meta=meta,hashes={str(p):sha(p) for p in [file,root/('REPLAY.json' if reconstructed else 'preinput_snapshot.json')]},hypothetical_controller_sha256=controller_state_hash(sim.controller))
def evaluate(src,force):
 sim,s,cfg=src['sim'],src['s'],src['cfg'];limits=configured_fast_limits(cfg,force_low_N=cfg.Track_force_low_N);d=mujoco.MjData(sim.model);d.qpos[:]=sim.data.qpos;d.qvel[:]=sim.data.qvel;mujoco.mj_kinematics(sim.model,d);mujoco.mj_comPos(sim.model,d);body=sim.model.body(cfg.human_body).id;point=d.xpos[body]+d.xmat[body].reshape(3,3)@cfg.human_local;f=np.asarray(force);norm=np.linalg.norm(f);u=f/norm;K=10.;t=float(s.state[0]);p=point+f/K;hand=SmoothHandAnchor(QuinticAnchor(p,p,t-.4,4.),K*np.outer(u,u),np.zeros((3,3)),start=t-.4,ramp=.1,hold=3.8,body=cfg.human_body,local=cfg.human_local)
 common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(limits=limits,yield_duration_s=cfg.yield_s));req,_=physical_nominal(sim,s,common);nom=apply_torque_limits(req,s.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),sim.timing.control_period);pred=Predictor(sim,hand=hand,normal_time_scale=1.05,limits=limits,config=cfg);truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits);baseline=truth.replay(s,nom);v,row,reason=realized_candidate(sim,s,nom,hand,np.array(src['meta']['theta_qp']),pred,truth)
 out=dict(force_world_N=force,reason=reason,status=row.get('status'),primary_optimum=row.get('diagnostics',{}).get('level1_optimum'),slack=row.get('slack'),delta_peak_Nm=row.get('delta_peak_Nm'),source_H_mJ=s.B_H*1000,source_time_s=t,theta_qp=src['meta']['theta_qp'])
 if v is not None:
  fn=np.r_[v.trace['Fn'],v.trace['Fn_end']];out.update(Fn_range_N=[float(fn.min()),float(fn.max())],outgoing_power_mean_mW=float(v.trace['pH'].mean()*1000),velocity_endpoint_world_mm_s=(v.trace['human_v_end'][-1]*1000).tolist(),projected_endpoint_change_mm_s=float(u@(v.trace['human_v_end'][-1]-baseline.trace['human_v_end'][-1])*1000),native_rows_accepted=bool(v.accepted),active_hard_rows=row.get('active_rows'))
 assert controller_state_hash(sim.controller)==src['hypothetical_controller_sha256'];assert snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))==src['meta']['snapshot_sha256']
 return out

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--source-root',type=Path,required=True);ap.add_argument('--near-root',type=Path);ap.add_argument('--weight',type=float,default=1.);ap.add_argument('--gain',type=float,default=.1);ap.add_argument('--norm',type=float,default=1.);ap.add_argument('--count',type=int,default=24);ap.add_argument('--sense',choices=['outgoing','incoming'],default='outgoing');ap.add_argument('--out',type=Path,required=True);x=ap.parse_args();sources=[source(x.source_root,False,x.weight,x.gain)]
 if x.near_root:sources.append(source(x.near_root,True,x.weight,x.gain))
 directions=[]
 for k in range(x.count):
  zz=1-2*(k+.5)/x.count;phi=k*math.pi*(3-math.sqrt(5));rr=math.sqrt(1-zz*zz);directions.append(np.array([rr*math.cos(phi),rr*math.sin(phi),zz]))
 rows=[]
 for k,u in enumerate(directions):
  evaluations=[evaluate(src,(x.norm*u).tolist()) for src in sources];safe=all(q.get('native_rows_accepted') and q['Fn_range_N'][0]>=5 and q['Fn_range_N'][1]<=14.5 for q in evaluations)
  score=min(q.get('outgoing_power_mean_mW',-1e9) for q in evaluations) if x.sense=='outgoing' else min(q.get('projected_endpoint_change_mm_s',-1e9) for q in evaluations)
  if x.sense=='incoming':safe &= all(q.get('outgoing_power_mean_mW',1e9)<0 for q in evaluations)
  rows.append(dict(index=k,safe_one_step=bool(safe),score=float(score),evaluations=evaluations));print('LOCAL_PROBE',k,'safe',safe,'score',score,flush=True)
 rows.sort(key=lambda q:(q['safe_one_step'],q['score']),reverse=True);out=dict(scope=__doc__,weight=x.weight,gain=x.gain,norm=x.norm,sense=x.sense,direction_recipe='deterministic Fibonacci sphere; no random seed',source_states=[dict(time_s=float(src['s'].state[0]),H_mJ=src['s'].B_H*1000,physical_source_sha256=src['meta']['snapshot_sha256'],original_controller_sha256=src['meta']['controller_sha256'],hypothetical_controller_sha256=src['hypothetical_controller_sha256'],hashes=src['hashes']) for src in sources],ranked=rows,script_sha256=sha(Path(__file__)),limitations='Local hypothetical current forces at preserved actual physical/account/controller dynamic state, with explicit field configuration override. No source cache reused, no supervisor/admission/fallback or continuous-history claim; final requires one fresh fixed-config unbroken actual run.')
 x.out.write_text(json.dumps(out,indent=2,default=plain)+'\n');print('LOCAL_DONE',len(rows),'safe',sum(q['safe_one_step'] for q in rows),flush=True)
if __name__=='__main__':main()
