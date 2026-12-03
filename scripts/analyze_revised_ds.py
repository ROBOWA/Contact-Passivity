"""Independent closed-array audit/metrics; no simulator/controller imports or calls."""
from pathlib import Path
import argparse,hashlib,json
import numpy as np

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,d):Path(p).write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
def arrays(root):
    m=json.loads((root/'native/manifest.json').read_text());parts=[]
    for r in m['chunks']:
        p=root/r['path'];assert sha(p)==r['sha256'] and p.stat().st_size==r['bytes']
        with np.load(p,allow_pickle=False) as z:parts.append({k:z[k] for k in z.files})
    a={k:np.concatenate([z[k] for z in parts]) for k in parts[0]}
    assert len(a['tick'])==m['rows'];return a
def stats(x,mask):
    a=np.asarray(x)[mask]
    return None if not len(a) else dict(n=int(len(a)),mean=float(a.mean()),bias=float(a.mean()),RMSE=float(np.sqrt(np.mean(a*a))),peak_abs=float(abs(a).max()),min=float(a.min()),max=float(a.max()))
def stretches(mask):
    d=np.diff(np.r_[False,mask,False].astype(int));return list(zip(np.flatnonzero(d==1),np.flatnonzero(d==-1)))
def settling(z,lower,h,radial=False):
    good=(abs(z['Fn_true']-10.)<=.5)&(z['tick']>=lower)
    if radial:good&=abs(z['radial_error'])<=.001
    for a,b in stretches(good):
        if b-a>=2000:return dict(first_entry_tick=int(z['tick'][a]),first_entry_s=float(z['tick'][a]*h),confirmation_end_tick=int(z['tick'][a]+2000),confirmation_end_s=float((z['tick'][a]+2000)*h))
    return None
def evaluate(root,c):
    z=arrays(root);s=json.loads((root/'SCENARIO.json').read_text());meta=json.loads((root/'summary.json').read_text());h=c['native_dt_s'];N=len(z['tick']);all_=np.ones(N,dtype=bool)
    finite=all(np.isfinite(x).all() for x in z.values());assert finite
    assert np.array_equal(z['tick'],np.arange(N))
    assert np.array_equal(z['time'],z['tick']*h) and np.array_equal(z['available_time'],(z['tick']+1)*h)
    assert np.array_equal(z['q_end'][:-1],z['q'][1:]) and np.array_equal(z['v_end'][:-1],z['v'][1:])
    assert np.array_equal(z['actual_tau'][:-1],z['previous_tau'][1:])
    assert np.max(abs(z['raw_end_time']-z['available_time']))<1e-8
    raw_beta=z['confirmed_post']&(z['gap']<0)&(z['Fn_measured']>=c['beta_min_force_N'])
    expected_b=raw_beta&~np.full(N,s['freeze_beta'],bool);assert np.array_equal(expected_b,z['u_beta'])
    model=c['km_N_m']*np.maximum(-z['gap'],0)+c['cm_Ns_m']*z['delta_dot']+z['beta']
    residual=z['Fn_measured']-model
    predicted=z['beta'].copy();predicted[expected_b]+=(-np.expm1(-h/c['beta_tau_s']))*np.clip(residual[expected_b],-c['beta_innovation_N'],c['beta_innovation_N'])
    predicted=np.clip(predicted,-c['beta_bound_N'],c['beta_bound_N'])
    beta_error=float(abs(predicted-z['beta_post']).max());assert beta_error<1e-12
    assert np.array_equal(z['beta_post'][:-1],z['beta'][1:]) and np.array_equal(z['mu_post'][:-1],z['mu'][1:])
    speed=np.linalg.norm(z['slip'][:,:2],axis=1);mu_ok=z['confirmed_post']&(z['gap']<0)&(z['Fn_measured']>=5)&(speed>=.003)&(speed<=.08)
    obs=np.zeros(N);ids=np.flatnonzero(mu_ok)
    obs[ids]=-np.sum(z['measured_force'][ids,:2]*z['slip'][ids,:2],axis=1)/(z['Fn_measured'][ids]*speed[ids]);mu_ok&=obs>=0
    assert np.array_equal(mu_ok,z['u_mu'])
    mu=z['mu'].copy();inc=(-np.expm1(-h/.12))*(np.clip(obs,.02,1.2)-mu);mu[mu_ok]+=np.clip(inc[mu_ok],-4*h,4*h)
    mu=np.clip(mu,.02,1.2);mu_error=float(abs(mu-z['mu_post']).max());assert mu_error<1e-12
    assert np.max(abs(np.diff(z['delta_c'])))-h*max(c['depth_rate_in_m_s'],c['depth_rate_out_m_s'])<1e-12
    # Nominal/query reads only last completed FT; observed same-START packet commits AFTER command.
    prior=np.vstack([np.zeros(3),z['measured_force'][:-1]])
    norm=np.linalg.norm(z['v_wipe'],axis=1);ell=z['v_wipe']/norm[:,None]
    resistance=np.maximum(-np.sum(ell[:,:2]*prior[:,:2],axis=1),0.)
    ff=.5*z['a_T'][:,None]*z['chi'][:,None]*resistance[:,None]*ell
    ff_error=float(abs(ff-z['Fff']).max());assert ff_error<1e-12
    assert np.max(abs(model-z['L']))<1e-12 and np.max(abs(np.clip(model,0,15)-z['Fn_hat']))<1e-12
    assert np.max(abs(z['Fn_inward']-(c['d_normal_Ns_m']*(z['v_delta']-z['delta_dot'])+z['preload_ff']+z['model_ff'])))<1e-12
    air=z['gap']>=0.;assert np.all(z['model_ff'][air]==0.) and np.all(z['a_n'][air]==0.)
    truth_err=float(abs(z['corrected_ft']-z['plant_force']).max());assert truth_err<1e-6
    assert np.max(abs(z['corrected_ft']+z['noise']-z['measured_force']))<1e-12
    expected_noise_sha=hashlib.sha256(z['noise'].astype('<f8').tobytes()).hexdigest()
    init=json.loads((root/'INITIAL.json').read_text());assert expected_noise_sha==init['noise_sha256']
    slew=np.max(abs(z['actual_tau']-z['previous_tau'])/(np.asarray(c['slew_Nm_s'])*h));assert slew<=1+1e-9
    assert np.array_equal(z['actual_tau'],z['command_tau'])
    for key in ['force_margin','joint_margin','workspace_margin','speed_margin']:
        assert float(z[key].min())>=-1e-10,key
    w=(z['time']>=20)&(z['time']<24);full=z['Fref']==10.;loaded=full&(z['gap']<0)&(z['Fn_true']>=5.)
    steady_full=w&full;full_start=int(np.flatnonzero(full)[0]) if full.any() else None
    contact_indices=np.flatnonzero(z['transition']&z['confirmed_post']);loss_indices=np.flatnonzero(z['transition']&~z['confirmed_post'])
    tdot=np.sum(z['task_velocity']*ell,axis=1);rev=tdot<0
    force_settle=None if full_start is None else settling(z,full_start,h)
    events=[]
    for event_index,e in enumerate(s['events']):
        start=round(e['onset']/h);end=round((e['onset']+e['rise']+e['hold']+e['release'])/h)
        active=(z['tick']>=start)&(z['tick']<end);pre=(z['tick']>=start-2000)&(z['tick']<start)
        force_recovery=settling(z,end,h);joint_recovery=settling(z,end,h,True)
        i=min(start,N-1);normal_human=z['human_point'][:,2]-float(np.mean(z['human_point'][pre,2]))
        normal_tcp=z['tcp'][:,2]-float(np.mean(z['tcp'][pre,2]))
        ev=dict(protocol=e,actual_peak_N=float(np.linalg.norm(z['human_force'][active],axis=1).max()),active_duration_s=int(active.sum())*h,
            force_error_N=stats(z['Fn_true']-10.,active),normal_human_displacement_m=stats(normal_human,active),normal_TCP_displacement_m=stats(normal_tcp,active),
            normal_TCP_velocity_m_s=stats(-z['delta_dot'],active),delta_c_m=stats(z['delta_c'],active),beta_N=stats(z['beta'],active),
            signed_wipe_speed_m_s=stats(z['tangent_speed'],active),Fn_inward_N=stats(z['Fn_inward'],active),model_ff_N=stats(z['model_ff'],active),
            valid_beta_native=int(z['u_beta'][active].sum()),valid_mu_native=int(z['u_mu'][active].sum()),
            reverse_native=int((active&rev).sum()),reverse_FF_peak_N=float(np.linalg.norm(z['Fff'][active&rev],axis=1).max()) if np.any(active&rev) else None,
            force_settling=force_recovery,force_and_radial_settling=joint_recovery,recovery_time_after_force_end_s=None if force_recovery is None else force_recovery['confirmation_end_s']-end*h,
            contact_maintained=bool(np.all(z['Fn_true'][active]>0)&np.all(z['gap'][active]<0)))
        next_onset=s['events'][event_index+1]['onset'] if event_index+1<len(s['events']) else c['duration_s']
        ev['recovery_confirmed_before_next_disturbance_or_end']=bool(force_recovery is not None and force_recovery['confirmation_end_s']<=next_onset)
        events.append(ev)
    physical_air=(z['gap']>c['separation_tolerance_m'])&(z['Fn_true']==0);loss=[]
    for a,b in stretches(physical_air):
        if not np.any(z['Fn_true'][:a]>0):continue
        item=dict(physical_separation_start_s=a*h,physical_separation_end_s=b*h,duration_s=(b-a)*h,max_gap_m=float(z['gap'][a:b].max()),
            beta_updates_in_air=int(z['u_beta'][a:b].sum()),mu_updates_in_air=int(z['u_mu'][a:b].sum()),air_model_FF_peak_N=float(abs(z['model_ff'][a:b]).max()),
            inward_command_N=stats(z['Fn_inward'],(z['tick']>=a)&(z['tick']<b)),delta_c_first_last_m=[float(z['delta_c'][a]),float(z['delta_c'][b-1])])
        item['beta_first_last_air_N']=[float(z['beta'][a]),float(z['beta_post'][b-1])]
        item['mu_first_last_air']=[float(z['mu'][a]),float(z['mu_post'][b-1])]
        item['Fref_first_last_air_N']=[float(z['Fref'][a]),float(z['Fref'][b-1])]
        item['rho_first_last_air']=[float(z['rho'][a]),float(z['rho'][b-1])]
        exit_near=loss_indices[(loss_indices>=max(0,a-80))&(loss_indices<b)]
        item['confirmed_exit_availability_s']=float((exit_near[0]+1)*h) if len(exit_near) else None
        for label,index in [('separation',a),('recontact',b)]:
            if index<N and index>0:
                window=z['Fn_inward'][max(0,index-80):min(N,index+81)]
                item[label+'_command_N_before_at']=[float(z['Fn_inward'][index-1]),float(z['Fn_inward'][index])]
                item[label+'_command_single_interval_jump_N']=float(z['Fn_inward'][index]-z['Fn_inward'][index-1])
                item[label+'_command_max_jump_within_20ms_N']=float(abs(np.diff(window)).max())
        future=contact_indices[contact_indices>=b];entry=int(future[0]) if len(future) else None
        touch=b if b<N else None
        item.update(first_true_recontact_start_s=None if touch is None else touch*h,confirmed_reentry_measurement_s=None if entry is None else entry*h,confirmed_reentry_availability_s=None if entry is None else (entry+1)*h)
        if touch is not None:
            after=np.arange(N)>=touch;item['post_recontact_peak_N']=float(z['Fn_true'][after].max())
            item['first_resumed_beta_availability_s']=float((np.flatnonzero(after&z['u_beta'])[0]+1)*h) if np.any(after&z['u_beta']) else None
            item['first_resumed_mu_availability_s']=float((np.flatnonzero(after&z['u_mu'])[0]+1)*h) if np.any(after&z['u_mu']) else None
            fs=np.flatnonzero(after&full);item['full_10N_reload_start_s']=float(fs[0]*h) if len(fs) else None
        loss.append(item)
    return dict(case=s['id'],status=meta['status'],logged_native=N,native_duration_s=N*h,command_updates=N,
        initial_q=init['q'],noise_sha256=expected_noise_sha,
        steady_observed_s=float(w.sum()*h),steady_all_full_reference=bool(np.all(full[w])) if w.any() else False,
        steady_force_N=stats(z['Fn_true'],steady_full),steady_force_error_N=stats(z['Fn_true']-10.,steady_full),
        steady_model_error_N=stats(z['Fn_hat']-z['Fn_true'],steady_full),steady_measured_error_N=stats(z['Fn_measured']-z['Fn_true'],steady_full),
        post_full_all_force_error_N=stats(z['Fn_true']-10.,full),
        whole_after_first_full_force_error_N=stats(z['Fn_true']-10.,z['tick']>=full_start) if full_start is not None else None,
        all_native_reference_error_N=stats(z['Fn_true']-z['Fref'],all_),
        fixed_8_to_16_force_error_N=stats(z['Fn_true']-10.,(z['time']>=8)&(z['time']<16)),
        steady_speed_m_s=stats(z['tangent_speed'],steady_full),
        loaded_wipe_duration_s=float(loaded.sum()*h),loaded_speed_m_s=stats(z['tangent_speed'],loaded),steady_radial_error_m=stats(z['radial_error'],steady_full),
        steady_task_error_m_s=stats(z['task_error'],steady_full),first_full_applied_start_s=None if full_start is None else full_start*h,first_force_settling=force_settle,
        final_beta_N=float(z['beta_post'][-1]),final_mu=float(z['mu_post'][-1]),mu_valid_native=int(z['u_mu'].sum()),beta_valid_native=int(z['u_beta'].sum()),
        beta_zero_delta_valid_native=int((z['u_beta']&(z['beta_post']==z['beta'])).sum()),mu_zero_delta_valid_native=int((z['u_mu']&(z['mu_post']==z['mu'])).sum()),
        mu_error=stats(z['mu_post']-c['mu_plant'],z['u_mu']),
        mu_effective_error=stats(z['mu_post']-c['mu_plant']*np.tanh(speed/c['slip_regularization_m_s']),z['u_mu']),
        events=events,physical_loss=loss,
        first_confirmation_availability_s=float((contact_indices[0]+1)*h) if len(contact_indices) else None,
        confirmed_entries_availability_s=((contact_indices+1)*h).tolist(),confirmed_exits_availability_s=((loss_indices+1)*h).tolist(),
        force_true_peak_N=float(max(z['Fn_true'].max(),z['Fn_true_end'].max())),normal_command_peak_N=float(z['Fn_inward'].max()),normal_command_min_N=float(z['Fn_inward'].min()),
        max_air_model_ff_N=float(z['model_ff'][air].max()) if air.any() else 0.,beta_replay_max_error_N=beta_error,mu_replay_max_error=mu_error,FF_replay_max_error_N=ff_error,
        max_FT_true_error_N=truth_err,slew_ratio_max=float(slew),amplitude_native=int(z['amplitude'].sum()),slew_limited_native=int(z['slew'].sum()),
        prediction_limited_native=int(z['prediction_limited'].sum()),target_limited_native=int(z['target_limited'].sum()),normal_speed_limited_native=int(z['normal_speed_limited'].sum()),
        actual_torque_peak_Nm=float(abs(z['actual_tau']).max()),actual_velocity_peak_rad_s=float(max(abs(z['v']).max(),abs(z['v_end']).max())),
        min_joint_limit_margin_rad=float(z['joint_margin'].min()),min_workspace_margin_m=float(z['workspace_margin'].min()),
        all_checks='PASS_FINITE_LOGS_AND_INDEPENDENT_CAUSAL_EQUATIONS',no_QP_Brake_tanks=all(meta[k]==0 for k in ['QP_calls','Brake_calls','tank_events']))

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();c=json.loads((a.run/'CONFIG.json').read_text());result=[]
    for folder in sorted(a.run.iterdir()):
        if folder.is_dir() and (folder/'summary.json').exists():result.append(evaluate(folder,c));print('AUDITED',folder.name,flush=True)
    initial=[r['initial_q'] for r in result];assert all(x==initial[0] for x in initial)
    assert len(set(r['noise_sha256'] for r in result))==1
    write(a.out,dict(schema='C-revised-DS-closed-independent-array-audit-v1',run=str(a.run.resolve()),cases=result,initial_physical_q_exact_across_all=True,noise_exact_across_all=True,scope='Offline arrays only; no model/control/native calls'))
if __name__=='__main__':main()
