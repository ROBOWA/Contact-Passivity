"""Replay stored ACTUAL commands without new decisions; export aligned state.

Only an already recorded active-contact interval with no credit/payment jump is
admitted. Original native/controller/ledger semantics; no source file is edited.
"""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];EXEC=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution';sys.path.insert(0,str(EXEC))
import numpy as np,mujoco
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.dual_fast_step import FastSnapshot,FastReplay,configured_fast_limits,snapshot_signature,model_signature
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.force_field import ForceFieldConfig
from kuka_table_sim.continuous_demo import physical_nominal,advance_private
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.compliant_yield import apply_torque_limits
from dataclasses import asdict

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--run',type=Path,required=True);ap.add_argument('--tag',default='strong_plateau');ap.add_argument('--until',type=float,required=True);ap.add_argument('--out',type=Path,required=True);x=ap.parse_args();x.out.mkdir(parents=True,exist_ok=False);source=x.run/'actual_snapshots'/x.tag;meta=json.loads(source.with_suffix('.json').read_text());snap=HybridSnapshot.load(source.with_suffix('.npz'));c=meta['config'];c['force_field']=ForceFieldConfig(**c['force_field']);cfg=GridConfig(**c);sim=snap.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snap.previous
 with np.load(source.with_suffix('.npz')) as z:ec,bh,emin,ecap,hcap=[float(z[k]) for k in ['energy','B_H','E_min','E_cap','H_cap']]
 hand=CompositeHand.from_dict(meta['hand']);paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,no_contact_dwell_s=cfg.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J));obs=RuntimeContactLedger(sim,LedgerConfig(ec,emin,bh,ecap,hcap,cfg.controller_accounting,cfg.gravity_reference_z,native_force_upper_advisory=cfg.native_force_upper_advisory,task_dissipation_credit=cfg.task_dissipation_credit,task_credit_in_run=cfg.task_credit_in_run),paid,hand,carry_previous_known=True);sim.power_observer=obs;sim.disturbance=obs.human.apply
 assert snapshot_signature(FastSnapshot.capture(sim,obs.ledger))==meta['snapshot_sha256'];assert controller_state_hash(sim.controller)==meta['controller_sha256']
 limits=configured_fast_limits(cfg,force_low_N=cfg.Track_force_low_N);truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits);common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(limits=limits,yield_duration_s=cfg.yield_s));a=dict(np.load(x.run/'run/physical_log.npz'));ticks=json.loads((x.run/'run/ticks.json').read_text());k0=int(np.argmin(abs(np.array([q['t_s'] for q in ticks])-meta['time_s'])));assert ticks[k0]['t_s']==meta['time_s'];k1=int(np.argmin(abs(np.array([q['t_s'] for q in ticks])-x.until)));assert abs(ticks[k1]['t_s']-x.until)<1e-8
 assert np.all(a['c_T'][4*k0:4*k1]==0) and np.all(a['c_R'][4*k0:4*k1]==0),'jump-free replay only'
 errors={};count=0
 for k in range(k0,k1):
  s=FastSnapshot.capture(sim,obs.ledger);q=ticks[k];assert q['mode']=='Track';assert s.state[0]==q['t_s'];requested,controller=physical_nominal(sim,s,common);nominal=apply_torque_limits(requested,s.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),sim.timing.control_period);expected=np.asarray(q['qp']['nominal_Nm']);assert np.array_equal(nominal,expected),('nominal_history',k,float(abs(nominal-expected).max()))
  tau=a['tau_a'][4*k];v=truth.replay(s,tau);assert v.accepted,v.reasons
  for key,raw in [('q','q_end'),('human_force','human_force'),('human_point','human_point'),('human_v','human_velocity'),('pH','p_H'),('Pa','P_a'),('Fn_end','native_Fn_end_N')]:
   e=float(abs(v.trace[key]-a[raw][4*k:4*k+4]).max());errors[key]=max(errors.get(key,0.),e);assert e==0,(key,k,e)
  assert np.array_equal(v.trace['balances'],np.column_stack([a['b_E'][4*k:4*k+4],a['B_H'][4*k:4*k+4]]))
  controller.filter_intervened=bool(np.max(abs(tau-requested))>1e-10)
  advance_private(sim,tau,v,controller);count+=1
 final=FastSnapshot.capture(sim,obs.ledger);HybridSnapshot.capture(sim,final.E_c,final.previous,np.zeros(sim.model.nv)).save(x.out/'actual_reconstructed.npz',B_H=final.B_H,E_min=final.E_min,E_cap=final.E_cap,H_cap=final.H_cap)
 result=dict(status='PASS_BIT_EXACT',scope=__doc__,original_run=str(x.run.resolve()),source_time_s=meta['time_s'],end_time_s=float(sim.data.time),replayed_actual_ticks=count,native_errors=errors,snapshot_sha256=snapshot_signature(final),controller_sha256=controller_state_hash(sim.controller),config={**meta['config'],'force_field':asdict(cfg.force_field)},hand=meta['hand'],theta_qp=ticks[k1]['theta_qp_J'],raw_theta=ticks[k1]['raw_theta_J'],actual_tick=ticks[k1],hashes={str(p):sha(p) for p in [source.with_suffix('.npz'),source.with_suffix('.json'),x.run/'run/physical_log.npz',x.run/'run/ticks.json',x.out/'actual_reconstructed.npz',Path(__file__)]},limitations='Observer cumulative counters are reconstructed from the actual augmented export onward; no complete supervisor/certificate cache is recreated or claimed. This is offline stored-command replay, not an alternate mission or oracle controller.')
 (x.out/'REPLAY.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ['actual_tick','config','hand','hashes']},indent=2))
if __name__=='__main__':main()
