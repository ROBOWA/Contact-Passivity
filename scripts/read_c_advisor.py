"""Native-only observational audit for advisor pilots/final; never runs control."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
DT=.00025

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def plain(v):
 if isinstance(v,np.ndarray):return v.tolist()
 if isinstance(v,np.generic):return v.item()
 raise TypeError(type(v).__name__)
def audit(root):
 p=root/'run';a=dict(np.load(p/'physical_log.npz'));ticks=read(p/'ticks.json');inputs=read(p/'inputs.json');t=a['t'];n=len(t)
 assert n==4*len(ticks);assert np.max(abs(t[::4]-[r['t_s'] for r in ticks]))<1e-10
 assert np.max(abs(np.diff(t)-DT))<1e-10
 modes=np.repeat([r['mode'] for r in ticks],4);F=np.linalg.norm(a['human_force'],axis=1);unit=np.divide(a['human_force'],F[:,None],out=np.zeros_like(a['human_force']),where=F[:,None]>0)
 projected=np.einsum('ij,ij->i',unit,a['human_velocity']);Fn=15-a['native_Fn_margin_N'];Fnend=a['native_Fn_end_N']
 delta=np.repeat([r.get('qp_delta_peak_Nm',0) for r in ticks],4);fresh=np.repeat([bool(r.get('qp_allowed')) and not bool(r.get('pending_command')) for r in ticks],4)
 powererror=np.max(abs(a['p_H']+np.einsum('ij,ij->i',a['human_force'],a['human_velocity'])))
 threshold=np.repeat([r.get('raw_theta_J',[np.nan,np.nan])[1] for r in ticks],4)
 guards=[{'time_s':r['t_s'],'mode':r['mode'],'policy_mode':r.get('policy_mode'),'guard':r.get('guard'),'balances':r.get('actual_balances_J'),'theta':r.get('raw_theta_J')} for i,r in enumerate(ticks) if r.get('guard') and (i==0 or not ticks[i-1].get('guard'))]
 transitions=[{'time_s':r['t_s'],'mode':r['mode'],'policy':r.get('policy_mode')} for i,r in enumerate(ticks) if i==0 or r['mode']!=ticks[i-1]['mode']]
 out=dict(raw_end_s=float(a['t_end'][-1]),native_rows=n,ticks=len(ticks),Fn_range_N=[float(Fn.min()),float(max(Fn.max(),Fnend.max()))],Fn_over15_s=float(np.sum((Fn>15)|(Fnend>15))*DT),Fn_below1_s=float(np.sum(Fn<1)*DT),all_contact_model_stable=bool(a['contact_model_stable'].all()),max_joint_speed_rad_s=float(abs(a['qvel']).max()),max_tau_Nm=float(abs(a['tau_a']).max()),max_tau_step_Nm=float(abs(np.diff(a['tau_a'],axis=0)).max()),max_native_q_step_rad=float(abs(a['q_end']-a['q']).max()),min_bE_J=float(a['b_E'].min()),min_H_mJ=float(a['B_H'].min()*1000),power_identity_error_W=float(powererror),max_ledger_error_J=float(abs(a['ledger_error']).max()),max_robot_residual_J=float(abs(a['robot_balance_residual']).max()),modes=transitions,guards=guards,hashes={x:sha(p/x) for x in ['physical_log.npz','ticks.json','inputs.json','config.json','initial.npz'] if (p/x).exists()},pushes=[])
 for ep in inputs:
  mask=(t>=ep['time_s']-1e-9)&(t<ep['end_s']-1e-9);active=mask&(F>1e-6);field=mask&(F>.1);ix=np.flatnonzero(mask);axis=np.asarray(ep['anchor_offset_direction_world']);x0=a['human_point'][ix[0]];x1=a['human_point'][min(ix[-1]+1,n-1)]
  out['pushes'].append(dict(name=ep['name'],start_s=ep['time_s'],end_s=ep['end_s'],observed_s=float(mask.sum()*DT),full=bool(a['t_end'][-1]>=ep['end_s']-1e-9),force_peak_N=float(F[mask].max()),outgoing_signed_mJ=float(a['p_H'][mask].sum()*DT*1000),outgoing_positive_mJ=float(np.maximum(a['p_H'][mask],0).sum()*DT*1000),incoming_positive_mJ=float(np.maximum(-a['p_H'][mask],0).sum()*DT*1000),H_min_mJ=float(a['B_H'][mask].min()*1000),H_end_mJ=float(a['B_H'][ix[-1]]*1000),Fn_range_N=[float(Fn[mask].min()),float(max(Fn[mask].max(),Fnend[mask].max()))],Fn_below1_s=float(np.sum(mask&(Fn<1))*DT),all_contact_model_stable=bool(a['contact_model_stable'][mask].all()),modes=sorted(set(modes[mask])),fresh_correction_steps=int(np.sum((delta>.01)&fresh&mask)/4),peak_delta_Nm=float(delta[mask].max()),field_active_s=float(field.sum()*DT),force_direction_travel_mm=float(projected[active].sum()*DT*1000),positive_velocity_fraction=float(np.mean(projected[field]>0)) if field.any() else None,fixed_axis_displacement_mm=float((x1-x0)@axis*1000),displacement_world_mm=(x1-x0)*1000,axis_world=axis))
 return out
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--save',type=Path);a=p.parse_args();x=audit(a.run);s=json.dumps(x,indent=2,default=plain);print(s)
 if a.save:a.save.write_text(s+'\n')
