"""Exact four-native-step ACTUAL command replay from a C augmented export."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
EXEC=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes/execution'
sys.path.insert(0,str(EXEC))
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
from dataclasses import replace

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--run',type=Path,required=True);ap.add_argument('--tag',default='medium_plateau');ap.add_argument('--out',type=Path,required=True);x=ap.parse_args()
 p=x.run/'actual_snapshots'/x.tag;meta=json.loads(p.with_suffix('.json').read_text());snap=HybridSnapshot.load(p.with_suffix('.npz'))
 c=meta['config'];c['force_field']=ForceFieldConfig(**c['force_field']);cfg=GridConfig(**c)
 sim=snap.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snap.previous
 assert model_signature(sim.model)==model_signature(mujoco.MjModel.from_binary_path(str(x.run/'native_model.mjb')))
 assert controller_state_hash(sim.controller)==meta['controller_sha256']
 with np.load(p.with_suffix('.npz')) as z:ec,eh,emin,ecap,hcap=[float(z[k]) for k in ['energy','B_H','E_min','E_cap','H_cap']]
 hand=CompositeHand.from_dict(meta['hand'])
 paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,no_contact_dwell_s=cfg.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J))
 obs=RuntimeContactLedger(sim,LedgerConfig(ec,emin,eh,ecap,hcap,cfg.controller_accounting,cfg.gravity_reference_z,native_force_upper_advisory=cfg.native_force_upper_advisory,task_dissipation_credit=cfg.task_dissipation_credit,task_credit_in_run=cfg.task_credit_in_run),paid,hand,carry_previous_known=True)
 sim.power_observer=obs;sim.disturbance=obs.human.apply;s=FastSnapshot.capture(sim,obs.ledger)
 assert snapshot_signature(s)==meta['snapshot_sha256']
 a=dict(np.load(x.run/'run/physical_log.npz'));i=int(np.argmin(abs(a['t']-meta['time_s'])));assert a['t'][i]==meta['time_s'];tau=a['tau_a'][i]
 truth=FastReplay(sim,hand=hand,sim_truth=True,limits=configured_fast_limits(cfg,force_low_N=cfg.Track_force_low_N));r=truth.replay(s,tau)
 mapping={'t':'t','t_end':'t_end','q':'q_end','Fn':'native_Fn_margin_N','Fn_end':'native_Fn_end_N','human_force':'human_force','human_point':'human_point','human_v':'human_velocity','tau_a':'tau_a','Pa':'P_a','pH':'p_H','U_g_start':'U_g_start','delta_U_g_J':'delta_U_g_J'}
 errors={}
 for key,raw in mapping.items():
  expected=15-a[raw][i:i+4] if key=='Fn' else a[raw][i:i+4]
  errors[key]=float(np.max(abs(r.trace[key]-expected)));assert np.array_equal(r.trace[key],expected),(key,errors[key])
 assert np.array_equal(r.trace['balances'],np.column_stack([a['b_E'][i:i+4],a['B_H'][i:i+4]]))
 ticks=json.loads((x.run/'run/ticks.json').read_text());tick=ticks[i//4]
 out=dict(status='PASS_BIT_EXACT',scope='four native steps of original actual held command; no alternate controller/guard decision, no closed-loop experiment; controller/model/fullintegration/previous torque/accounts restored and hashed',run_root=str(x.run.resolve()),time_s=meta['time_s'],source_index=i,accepted=r.accepted,reasons=r.reasons,errors=errors,actual_tick_theta_qp=tick['theta_qp_J'],captured_pre_delivery_theta_qp=meta['theta_qp'],endpoint_velocity_world_m_s=r.trace['human_v_end'][-1].tolist(),last_substep_START_velocity_world_m_s=r.trace['human_v'][-1].tolist(),hashes={str(z):sha(z) for z in [p.with_suffix('.npz'),p.with_suffix('.json'),x.run/'run/physical_log.npz',x.run/'run/ticks.json',Path(__file__)]})
 x.out.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
if __name__=='__main__':main()
