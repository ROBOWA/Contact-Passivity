"""Exact-time SAME-material-point native probe/no-hand comparison.

Only saved arrays and model kinematics are read. No dynamics, controller,
optimizer, force program or simulation entry point is executed here.
"""
from __future__ import annotations
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np
import mujoco
from .oracle_physics import HumanPort


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read(path):return json.loads(Path(path).read_text())
def stats(values):
    x=np.asarray(values,float);x=x[np.isfinite(x)]
    if not len(x):return None
    return dict(min=float(x.min()),max=float(x.max()),mean=float(x.mean()),RMS=float(np.sqrt(np.mean(x*x))))


def longest(mask,t,dt):
    mask=np.asarray(mask,bool);t=np.asarray(t,float);indices=np.flatnonzero(mask)
    if not len(indices):return dict(duration_s=0.,start_s=None,end_s=None,samples=0)
    cut=np.flatnonzero((np.diff(indices)!=1)|(np.diff(t[indices])>dt*1.01))+1
    group=max(np.split(indices,cut),key=len)
    return dict(duration_s=float(len(group)*dt),start_s=float(t[group[0]]),
        end_s=float(t[group[-1]]+dt),samples=int(len(group)))


def validate_start(actual,shadow):
    """Reject differing physical/model/controller/bank/site or fresh manager."""
    actual,shadow=Path(actual),Path(shadow)
    with np.load(actual/'initial.npz') as a,np.load(shadow/'initial.npz') as b:
        if set(a.files)!=set(b.files):raise ValueError('initial snapshot array inventory differs')
        same={k:bool(a[k].dtype==b[k].dtype and a[k].shape==b[k].shape and a[k].tobytes()==b[k].tobytes()) for k in a.files}
    if not all(same.values()):raise ValueError('initial physical/controller/account bytes differ')
    ma,mb=read(actual/'native_model.json'),read(shadow/'native_model.json')
    model_sha=sha(actual/'native_model.mjb')
    if model_sha!=sha(shadow/'native_model.mjb') or model_sha!=ma['sha256'] or model_sha!=mb['sha256']:
        raise ValueError('archived native model differs or has a stale hash')
    ca,cb=read(actual/'config.json'),read(shadow/'config.json');a,b=ca['config'],cb['config']
    if a.get('controller_accounting')!='gravity_settled' or b.get('controller_accounting')!='gravity_settled':
        raise ValueError('paired Stage11 analysis requires gravity-settled mode in both runs')
    sa,sb=read(actual/'human_contact_site.json'),read(shadow/'human_contact_site.json')
    if sa['body']!=sb['body'] or sa['local_m']!=sb['local_m']:
        raise ValueError('matched point must use identical body/local coordinates')
    keys=('b_E0_J','B_H0_J','H_cap_J','B_target_J','b_E_cap_J','controller_accounting','gravity_reference_z',
        'eta_E_J','eta_H_J','lambda_H','lambda_E','gamma_E_J_s','gamma_H_J_s','no_contact_dwell_s',
        'transfer_rate_J_s','yield_s','first_payment_delay_steps','Track_force_low_N','circle_scale',
        'recovery_policy','brake_durations_s','brake_strategy','force_amplitude_N','include_yield_followup')
    if any(k not in a or k not in b for k in keys):raise ValueError('required control/ledger provenance is missing')
    cfg_equal={k:a.get(k)==b.get(k) for k in keys}
    if not all(cfg_equal.values()) or ca['circle']!=cb['circle'] or ca['reference_origin_m']!=cb['reference_origin_m']:
        raise ValueError('control/ledger/model reference configuration differs')
    first_a,first_b=read(actual/'ticks.json')[0],read(shadow/'ticks.json')[0]
    first_keys=('t_s','mode','raw_theta_J','theta_qp_J','reserves_J','reserve_order','reserve_age_s',
        'actual_balances_J','qp_activation','shaping_update','pending_command')
    if any(k not in first_a or k not in first_b for k in first_keys):raise ValueError('required initial manager provenance is missing')
    manager_equal={k:first_a.get(k)==first_b.get(k) for k in first_keys}
    if not all(manager_equal.values()):raise ValueError('initial actual manager/raw/shaped/packet state differs')
    entry_equal=read(actual/'controlled_entry.json')==read(shadow/'controlled_entry.json')
    if not entry_equal:raise ValueError('component admission/initial contact timer provenance differs')
    ah,bh=sha(actual/'initial.npz'),sha(shadow/'initial.npz')
    return dict(same_augmented_start=True,actual_start_snapshot_sha256=ah,shadow_start_snapshot_sha256=bh,
        initial_array_byte_equal=same,archive_bytes_equal=ah==bh,native_model_sha256=model_sha,
        same_material_point=sa,initial_manager_equal=manager_equal,control_coefficient_equal=cfg_equal,
        controlled_entry_equal=entry_equal,contact_dwell=dict(configured_s=a['no_contact_dwell_s'],
            scope='identical fresh component entry/contact timer provenance, no restored original baseline supervisor claim'),
        scope='identical saved physical/controller/banks, mapped material point, native model, initial raw/shaped manager and fresh dwell; input revision is the intended treatment')


def kinematics(model,q,v,body,local,normal_local):
    d=mujoco.MjData(model);J=np.zeros((3,model.nv));tcp=model.site('tcp').id
    port=HumanPort(model,body,local);x=np.empty((len(q),3));vt=x.copy();point=x.copy();vh=x.copy();normal=x.copy()
    for i,(qi,vi) in enumerate(zip(q,v)):
        d.qpos[:]=qi;d.qvel[:]=vi;mujoco.mj_kinematics(model,d);mujoco.mj_comPos(model,d)
        mujoco.mj_jacSite(model,d,J,None,tcp);x[i]=d.site_xpos[tcp];vt[i]=J@vi
        point[i],vh[i],*_=port.sample(d,np.zeros(3))
        normal[i]=d.xmat[model.body(body).id].reshape(3,3)@normal_local
    return x,vt,point,vh,normal


def compare(actual,shadow,out):
    actual,shadow,out=map(Path,(actual,shadow,out));proof=validate_start(actual,shadow)
    with np.load(actual/'physical_log.npz') as z:a={k:z[k] for k in z.files}
    with np.load(shadow/'physical_log.npz') as z:b={k:z[k] for k in z.files}
    if np.any(b['human_force']):raise ValueError('shadow has nonzero actual human force')
    for arrays in (a,b):
        if set(np.unique(arrays['controller_accounting']))!={'gravity_settled'}:raise ValueError('physical tape mode mismatch')
    common,ia,ib=np.intersect1d(a['t'],b['t'],assume_unique=True,return_indices=True)
    if not len(common) or ia[0]!=0 or ib[0]!=0:raise ValueError('exact common initial timestamp required')
    ta,tb=read(actual/'ticks.json'),read(shadow/'ticks.json')
    tta=np.array([r['t_s'] for r in ta]);ttb=np.array([r['t_s'] for r in tb])
    ida=np.searchsorted(tta,common+1e-10,side='right')-1;idb=np.searchsorted(ttb,common+1e-10,side='right')-1
    if np.any(ida<0) or np.any(idb<0):raise ValueError('physical samples precede their saved manager ticks')
    rows=[ta[i] for i in ida];srows=[tb[i] for i in idb]
    model=mujoco.MjModel.from_binary_path(str(actual/'native_model.mjb'));dt=float(model.opt.timestep)
    if np.max(abs(np.diff(common)-dt))>1e-10:raise ValueError('native overlap has gaps; no interpolation permitted')
    site=proof['same_material_point'];body,local=site['body'],site['local_m'];normal_local=np.asarray(site['surface_normal_local'],float)
    xa,va,pa,vha,normals=kinematics(model,a['q'][ia],a['qvel'][ia],body,local,normal_local)
    xb,vb,pb,vhb,_=kinematics(model,b['q'][ib],b['qvel'][ib],body,local,normal_local)
    mapping_errors={}
    for name,arrays,index,point,velocity in [('actual',a,ia,pa,vha),('shadow',b,ib,pb,vhb)]:
        mapping_errors[name]=dict(point_max_m=float(abs(point-arrays['human_point'][index]).max()),
            velocity_max_m_s=float(abs(velocity-arrays['human_velocity'][index]).max()))
    if any(v>1e-10 for e in mapping_errors.values() for v in e.values()):raise ValueError('saved human point/velocity does not match the declared native material point')
    cfg=read(actual/'config.json');phi=np.array([r['phase'] if isinstance(r.get('phase'),(int,float)) else np.nan for r in rows])+cfg['circle']['orientation_rad']
    tangent=np.column_stack((-np.sin(phi),np.cos(phi),np.zeros(len(phi))))
    vt=np.einsum('ij,ij->i',va,tangent);shadow_vt=np.einsum('ij,ij->i',vb,tangent)
    both_track=np.array([r.get('mode')=='Track' and s.get('mode')=='Track' for r,s in zip(rows,srows)])
    phase_equal=np.array([isinstance(r.get('phase'),(int,float)) and isinstance(s.get('phase'),(int,float)) and abs(r['phase']-s['phase'])<1e-8 for r,s in zip(rows,srows)])
    nonpending=np.array([not r.get('pending_command',False) for r in rows])
    nominal=np.array([r.get('qp',{}).get('nominal_Nm',[np.nan]*7) for r in rows],float)
    native_delta=np.max(abs(a['tau_a'][ia]-nominal),axis=1)
    reported=np.array([r.get('qp_delta_peak_Nm',np.nan) for r in rows],float)
    applied=np.array([r.get('applied',True) is not False for r in rows])
    applicable=both_track&nonpending&applied&np.isfinite(native_delta)&np.isfinite(reported)
    correction_error=float(abs(native_delta[applicable]-reported[applicable]).max(initial=0.))
    if correction_error>1e-7:raise ValueError('native applied torque correction disagrees with saved QP deviation')
    dp=pa-pb;dq=a['q'][ia]-b['q'][ib];point_norm=np.linalg.norm(dp,axis=1)
    inputs=read(actual/'inputs.json');record=next((r for r in inputs if r.get('name')=='medium'),inputs[0] if inputs else None)
    push=np.asarray(record['initial_offset_direction_world'],float) if record else np.array([np.nan]*3)
    if record:push/=np.linalg.norm(push)
    push_delta=dp@push
    nominal_speed=cfg['circle']['radius_m']*2*np.pi/cfg['circle']['period_s']
    qp=applicable&phase_equal&(native_delta>.01);progress=qp&(vt>.2*nominal_speed)
    three=progress&(point_norm>=.003);push_three=progress&(push_delta>=.003)
    force=a['human_force'][ia];fm=np.linalg.norm(force,axis=1)
    incoming=np.einsum('ij,ij->i',force,vha);ph=a['p_H'][ia]
    outward_force=np.einsum('ij,ij->i',force,normals)
    vparallel=np.divide(incoming,fm,out=np.full_like(fm,np.nan),where=fm>0)
    bank=np.column_stack((a['E_c_start'][ia]-float(np.median(a['E_c']-a['b_E'])),a['B_H_start'][ia]))
    raw=np.array([r['raw_theta_J'] for r in rows]);margin=bank-raw
    active=np.zeros(len(common),bool) if record is None else (common>=record['time_s']-1e-9)&(common<=record['end_s']+1e-9)
    onset=int(np.searchsorted(common,record['time_s']-1e-9)) if record else None
    since=pa-pa[onset] if onset is not None and onset<len(pa) else np.full_like(pa,np.nan)
    mask_after=np.arange(len(common))>=onset if onset is not None else np.zeros(len(common),bool)
    def window(mask):
        return dict(samples=int(mask.sum()),actual_QP_delta_Nm=stats(native_delta[mask]),true_TCP_tangent_m_s=stats(vt[mask]),
            matched_same_point_norm_m=stats(point_norm[mask]),matched_push_projection_m=stats(push_delta[mask]),
            matched_joint_maxabs_rad=stats(np.max(abs(dq[mask]),axis=1)),human_force_norm_N=stats(fm[mask]),
            human_force_world_mean_N=force[mask].mean(axis=0).tolist() if mask.any() else None,
            human_force_outward_surface_projection_N=stats(outward_force[mask]),
            force_nonzero_samples=int(np.sum(mask&(fm>1e-12))),
            inward_push_samples=int(np.sum(mask&(fm>1e-12)&(outward_force<0))),
            outward_pull_samples=int(np.sum(mask&(fm>1e-12)&(outward_force>0))),
            incoming_fH_dot_vH_W=stats(incoming[mask]),outgoing_pH_W=stats(ph[mask]),vH_along_force_m_s=stats(vparallel[mask]),
            task_normal_force_N=stats(a['task_force'][ia,2][mask]),BH_J=stats(bank[:,1][mask]),raw_H_margin_J=stats(margin[:,1][mask]),
            bE_J=stats(bank[:,0][mask]),raw_E_margin_J=stats(margin[:,0][mask]),
            signed_human_work_J=float(ph[mask].sum()*dt),positive_human_output_work_J=float(np.maximum(ph[mask],0).sum()*dt),
            human_input_work_J=float(np.maximum(incoming[mask],0).sum()*dt))
    result=dict(schema='stage11-native-paired-probe-v1',reader_sha256=sha(__file__),actual=str(actual.resolve()),shadow=str(shadow.resolve()),
        initial_match=proof,mapping_errors=mapping_errors,model_sha256=proof['native_model_sha256'],body=body,local_m=local,
        paired_native_samples=len(common),native_step_s=dt,common_interval_s=[float(common[0]),float(common[-1]+dt)],
        phase_matched_native_samples=int(phase_equal.sum()),nominal_TCP_speed_m_s=nominal_speed,
        qualifying_definition='both runs Track; exact native timestamps; actual native tau_a minus processed nominal >.01Nm, no pending; trueTCP tangent speed>.2reference; phase equal. 3mm pointnorm and positive pushprojection criteria separate',
        contiguous_actual_QP_Track=longest(qp,common,dt),contiguous_QP_Track_progress=longest(progress,common,dt),
        contiguous_QP_progress_pointnorm_3mm=longest(three,common,dt),contiguous_QP_progress_push_3mm=longest(push_three,common,dt),
        contiguous_QP_progress_incoming_positive=longest(progress&(incoming>0),common,dt),
        all_paired_Track=window(both_track&phase_equal),active_input=window(active),qualifying=window(progress),
        pointnorm_3mm_qualifying=window(three),push_3mm_qualifying=window(push_three),
        raw_since_actual_onset=dict(onset_native_s=None if onset is None or onset>=len(common) else float(common[onset]),
            point_delta_norm_m=stats(np.linalg.norm(since[mask_after],axis=1)),
            scope='actual displacement from actual native onset includes wiping/coast; not causal matched displacement'),
        actual_applied_QP_metadata_max_error_Nm=correction_error,power_sign_closure_max_W=float(abs(incoming+ph).max()),
        input_record=record,actual_summary=read(actual/'stage11_summary.json') if (actual/'stage11_summary.json').exists() else read(actual/'summary.json'),
        files={f'{name}/{f}':sha(folder/f) for name,folder in [('actual',actual),('shadow',shadow)] for f in ('initial.npz','config.json','controlled_entry.json','native_model.mjb','physical_log.npz','ticks.json','inputs.json','human_contact_site.json')},
        scope='native same-start SAME-body/local no-hand paired response; no interpolation, filtering, dynamics or physical execution; global/onset motion never substitutes for simultaneous QP/progress matched metrics')
    result['surface_force_projection_scope']='actual F_H dot actual world outward visual-mesh normal: negative=inward; spring-damper is bilateral, no force clamp. Counts exclude only force norm<=1e-12 for direction reporting, never for contact/dwell.'
    geometry_path=site.get('geometry_audit');normal_verified=False
    if geometry_path and Path(geometry_path).exists():
        geometry=read(geometry_path)
        normal_verified=geometry.get('proximal_body')==body and any(
            np.allclose(c['local_m'],local,rtol=0.,atol=1e-12) and np.allclose(c['normal_local'],normal_local,rtol=0.,atol=1e-12)
            for c in geometry.get('candidates',[]))
    result['surface_normal_geometry_verified']=bool(normal_verified)
    if not normal_verified:result['surface_force_projection_scope']='Force dot declared body-local reference normal only; this legacy/comparison point lacks a matching audited visual-surface normal, so inward/pull counters are reference directions, not physical surface proof.'
    qr=[r for r,m in zip(rows,progress) if m]
    result['qualifying_constraints']=dict(active_hard_rows=sorted(set(x for r in qr for x in r.get('qp',{}).get('active_rows',[]))),
        active_soft_rows=sorted(set(x for r in qr for x in r.get('qp',{}).get('active_soft_rows',[]))),
        slack_peak=np.max(np.asarray([r.get('qp_slack',[0.,0.]) for r in qr]),axis=0).tolist() if qr else None,
        slack_units=['W/s human shaping','W controller shaping'])
    out.mkdir(parents=True,exist_ok=False)
    (out/'shadow_match.json').write_text(json.dumps(proof,indent=2)+'\n')
    (out/'pair_summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    control=np.isin(common,tta)&np.isin(common,ttb);selected=np.flatnonzero(control)
    values=[common,*dp.T,point_norm,push_delta,*dq.T,vt,shadow_vt,native_delta,incoming,ph,fm,vparallel,bank[:,0],bank[:,1],margin[:,0],margin[:,1],progress.astype(int),three.astype(int),push_three.astype(int)]
    columns=['actual_time_s','matched_point_dx_m','matched_point_dy_m','matched_point_dz_m','matched_point_norm_m','matched_push_projection_m',*[f'matched_q{k+1}_rad' for k in range(model.nv)],'true_TCP_tangent_m_s','shadow_TCP_tangent_m_s','actual_native_QP_delta_Nm','incoming_fH_dot_vH_W','outgoing_pH_W','human_force_norm_N','vH_along_force_m_s','bE_J','BH_J','raw_E_margin_J','raw_H_margin_J','qualifying_QP_Track_progress','qualifying_pointnorm_3mm','qualifying_push_3mm']
    with (out/'paired_control.csv').open('w') as stream:
        w=csv.writer(stream);w.writerow(columns);w.writerows(zip(*[x[selected] for x in values]))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--actual',required=True,type=Path);p.add_argument('--shadow',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args();r=compare(a.actual,a.shadow,a.out)
    print(json.dumps({k:r[k] for k in ('body','paired_native_samples','contiguous_actual_QP_Track','contiguous_QP_Track_progress','contiguous_QP_progress_pointnorm_3mm','contiguous_QP_progress_push_3mm','contiguous_QP_progress_incoming_positive','qualifying')}))
if __name__=='__main__':main()
