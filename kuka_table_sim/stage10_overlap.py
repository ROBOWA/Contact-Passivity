"""Read saved native paired probes; no simulation, smoothing or interpolation.

The comparison is a component re-admission with identical initial physical,
controller and bank state AND freshly initialized supervisor/contact timer.
It is not a comparison against an unrelated phase of the full mission.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from .continuous_demo_visuals import applied_qp_delta
from .stage10_visuals import _tool_positions,aligned_signals
from .continuous_demo_visuals import RecordedDemo

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def longest(mask,t,dt=.001):
    indices=np.flatnonzero(mask)
    if not len(indices):return dict(duration_s=0.,start_s=None,end_s=None,samples=0)
    groups=np.split(indices,np.flatnonzero((np.diff(indices)!=1)|(np.diff(t[indices])>dt*1.01))+1)
    g=max(groups,key=len)
    return dict(duration_s=float(len(g)*dt),start_s=float(t[g[0]]),end_s=float(t[g[-1]]+dt),samples=len(g))
def stats(x):
    x=np.asarray(x,float);x=x[np.isfinite(x)]
    return None if not len(x) else dict(min=float(x.min()),max=float(x.max()),mean=float(x.mean()),RMS=float(np.sqrt(np.mean(x*x))))

def tcp_velocity(q,v):
    """Recorded-state Jacobian only; no integration/contact/actuation."""
    import mujoco
    from .scene import load_model,ArmIndex
    m=load_model();d=mujoco.MjData(m);arm=ArmIndex.from_model(m);site=m.site('tcp').id
    j=np.zeros((3,m.nv));out=np.empty((len(q),3))
    for i,(qi,vi) in enumerate(zip(q,v)):
        d.qpos[arm.qpos_adr]=qi;mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d)
        mujoco.mj_jacSite(m,d,j,None,site);out[i]=j[:,arm.dof_adr]@vi
    return out

def compare(actual,shadow,out):
    actual,shadow,out=map(Path,(actual,shadow,out));out.mkdir(parents=True,exist_ok=True)
    az,bz=np.load(actual/'initial.npz'),np.load(shadow/'initial.npz')
    same={k:bool(np.array_equal(az[k],bz[k])) for k in az.files}
    if set(az.files)!=set(bz.files) or not all(same.values()):raise ValueError('initial physical/controller/account snapshot mismatch')
    a,b=RecordedDemo(actual),RecordedDemo(shadow)
    if np.any(b.a['human_force']):raise ValueError('shadow has actual human force')
    # Both runs initialize a new manager from the same initial empty-input
    # certificate; verify its stored guard/shaping/packet and timer provenance.
    first_keys=('t_s','mode','raw_theta_J','theta_qp_J','reserves_J','reserve_order','actual_balances_J','qp_activation','shaping_update')
    supervisor_equal={k:a.ticks[0].get(k)==b.ticks[0].get(k) for k in first_keys}
    ca,cb=json.loads((actual/'controlled_entry.json').read_text()),json.loads((shadow/'controlled_entry.json').read_text())
    entry_same=ca==cb
    if not entry_same or not all(supervisor_equal.values()):raise ValueError('fresh supervisor/entry mismatch')
    proof=dict(same_augmented_start=True,actual_start_snapshot_sha256=sha(actual/'initial.npz'),
        shadow_start_snapshot_sha256=sha(shadow/'initial.npz'),initial_array_equal=same,
        supervisor_first_tick_equal=supervisor_equal,entry_provenance_equal=entry_same,
        scope='same actual baseline physical/controller/accounts, freshly re-admitted with identical supervisor/contact timer/initial empty-hand certificate; different future permitted known input')
    if proof['actual_start_snapshot_sha256']!=proof['shadow_start_snapshot_sha256']:raise ValueError('snapshot archive byte mismatch')
    (out/'shadow_match.json').write_text(json.dumps(proof,indent=2)+'\n')
    common,ia,ib=np.intersect1d(a.t,b.t,assume_unique=True,return_indices=True)
    control=np.isin(common,a.tt)&np.isin(common,b.tt);t=common[control];ia=ia[control];ib=ib[control]
    ridx=np.searchsorted(a.tt,t);sidx=np.searchsorted(b.tt,t)
    if not np.array_equal(a.tt[ridx],t) or not np.array_equal(b.tt[sidx],t):raise ValueError('control samples must match exactly')
    rows=[a.ticks[i] for i in ridx];brows=[b.ticks[i] for i in sidx]
    dp=a.a['human_point'][ia]-b.a['human_point'][ib];dq=a.a['q'][ia]-b.a['q'][ib]
    xa,xb=_tool_positions(a.a['q'][ia]),_tool_positions(b.a['q'][ib])
    sa=aligned_signals(a);contact_vt=sa['task_tangent_velocity_m_s'][ia]
    qp=np.array([applied_qp_delta(r) for r in rows]);track=np.array([r['mode']=='Track' and s['mode']=='Track' and not r.get('pending_command',False) for r,s in zip(rows,brows)])
    phase_match=np.array([isinstance(r.get('phase'),(int,float)) and isinstance(s.get('phase'),(int,float)) and abs(r['phase']-s['phase'])<1e-8 for r,s in zip(rows,brows)])
    phi=np.array([r['phase'] if isinstance(r.get('phase'),(int,float)) else np.nan for r in rows])+a.config['circle']['orientation_rad']
    tangent=np.column_stack([-np.sin(phi),np.cos(phi),np.zeros(len(phi))])
    vt=np.einsum('ij,ij->i',tcp_velocity(a.a['q'][ia],a.a['qvel'][ia]),tangent)
    inputs=json.loads((actual/'inputs.json').read_text());record=next(r for r in inputs if r['name']=='medium')
    cross=np.asarray(record['cross_direction_world']);dpcross=dp@cross
    fn=a.a['task_force'][ia,2];fh=a.a['human_force'][ia];fm=np.linalg.norm(fh,axis=1)
    radial=np.column_stack([np.cos(phi),np.sin(phi),np.zeros(len(phi))])
    f_tangent=np.einsum('ij,ij->i',fh,tangent);f_radial=np.einsum('ij,ij->i',fh,radial)
    incoming=np.einsum('ij,ij->i',fh,a.a['human_velocity'][ia]);pH=a.a['p_H'][ia]
    nominal_speed=.1*2*np.pi/30
    correction=track&phase_match&(qp>.01)
    progress=correction&(vt>=.2*nominal_speed)
    displaced=progress&(abs(dpcross)>=.003)
    active=(t>=record['time_s']-1e-9)&(t<=record['end_s']+1e-9)
    qvel=a.a['qvel'][ia]
    nominalPa=np.array([np.dot(r.get('qp',{}).get('nominal_Nm',np.full(7,np.nan)),v) for r,v in zip(rows,qvel)])
    margins=np.array([np.asarray(r['actual_balances_J'])-np.asarray(r['raw_theta_J']) for r in rows])
    ample=progress&(a.a['B_H_start'][ia]>=.004)&(margins[:,1]>=.002)
    incoming_motion=progress&(incoming>0)
    result=dict(actual=str(actual.resolve()),shadow=str(shadow.resolve()),paired_exact_fast_samples=len(t),
        compared_time_s=[float(t[0]),float(t[-1])],initial_match=proof,
        nominal_speed_m_s=nominal_speed,QP_epsilon_Nm=.01,progress_fraction=.2,displacement_threshold_m=.003,
        contiguous_applied_QP_Track=longest(correction,t),contiguous_QP_and_progress=longest(progress,t),
        contiguous_QP_progress_3mm=longest(displaced,t),
        contiguous_QP_progress_ample_H=longest(ample,t),contiguous_QP_progress_human_input=longest(incoming_motion,t),
        total_applied_QP_Track_s=float(correction.sum()*.001),input_record=record,
        material_point_delta_peak_m=float(np.linalg.norm(dp,axis=1).max()),
        material_point_cross_delta_peak_m=float(abs(dpcross).max()),
        material_point_delta_during_QP_progress_m=stats(np.linalg.norm(dp[progress],axis=1)),
        material_point_cross_during_QP_progress_m=stats(dpcross[progress]),
        TCP_XY_delta_peak_m=float(np.linalg.norm((xa-xb)[:,:2],axis=1).max()),joint_delta_peak_rad=float(abs(dq).max()),
        active_force_N=stats(fm[active]),active_world_force_mean_N=fh[active].mean(axis=0).tolist(),
        active_normal_force_N=stats(fn[active]),active_force_tracking_error_N=stats(fn[active]-10.),
        meaningful_samples=dict(count=int(progress.sum()),time_s=None if not progress.any() else [float(t[progress][0]),float(t[progress][-1])],
            applied_QP_peak_Nm=stats(qp[progress]),tool_progress_m_s=stats(vt[progress]),
            native_task_contact_point_tangent_speed_m_s=stats(contact_vt[progress]),
            material_point_cross_delta_m=stats(dpcross[progress]),force_magnitude_N=stats(fm[progress]),
            force_reference_tangent_N=stats(f_tangent[progress]),force_reference_radial_N=stats(f_radial[progress]),force_world_normal_N=stats(fh[:,2][progress]),
            task_normal_force_N=stats(fn[progress]),incoming_human_power_W=stats(incoming[progress]),outgoing_pH_W=stats(pH[progress]),
            vH_along_force_m_s=stats(np.divide(incoming,fm,out=np.full_like(fm,np.nan),where=fm>0)[progress]),
            BH_start_J=stats(a.a['B_H_start'][ia][progress]),raw_H_margin_J=stats(margins[:,1][progress]),
            actual_actuator_Pa_W=stats(a.a['P_a'][ia][progress]),same_state_nominal_Pa_W=stats(nominalPa[progress]),
            active_rows=sorted(set(n for r,m in zip(rows,progress) if m for n in r.get('qp',{}).get('active_rows',[]))),
            active_soft_rows=sorted(set(n for r,m in zip(rows,progress) if m for n in r.get('qp',{}).get('active_soft_rows',[]))),
            slack_peak=np.max(np.asarray([r.get('qp_slack',[0.,0.]) for r in rows])[progress],axis=0).tolist() if progress.any() else None),
        signed_power_identity_max_W=float(abs(incoming+pH).max()),
        sampling='all window statistics use exact matched1kHz control nodes; saved native physical logs are4kHz and audited separately',
        peak_scope='unqualified global delta peaks cover all common modes/times; only meaningful_samples and material_point_delta_during_QP_progress_m are simultaneous Track/QP/progress claims',
        active_error_scope='active_force_tracking_error_N spans the input window even if reference-free modes occur; meaningful_samples is Track-qualified',
        same_state_nominal_power_scope='QP logged nominal_Nm is the amplitude/slew-realized nominal torque, dotted with actual qdot; missing records remain unavailable, no requested-torque substitution',
        scope='raw exact-time component actual-minus-no-human comparison; same-state nominal power is accounting, not another closed-loop ablation; no continuous or robust theorem')
    (out/'overlap.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--actual',required=True,type=Path);p.add_argument('--shadow',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args()
    r=compare(a.actual,a.shadow,a.out);print(json.dumps({k:r[k] for k in ('contiguous_applied_QP_Track','contiguous_QP_and_progress','contiguous_QP_progress_3mm','material_point_cross_delta_peak_m','meaningful_samples')}))
if __name__=='__main__':main()
