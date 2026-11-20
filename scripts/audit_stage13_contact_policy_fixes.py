"""Read native closed-loop results; distinguish execution, forecasts, censoring.

Writes compact JSON/CSV and source-hash readback under the requested A output.
Does not import controllers or execute simulation.
"""
import argparse,csv,hashlib,json,collections
from pathlib import Path
import numpy as np
import mujoco


def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def runs(root):
    result=[]
    for f in sorted(root.glob('*/runs/*/summary.json')):
        run=f.parent
        if not (run/'physical_log.npz').exists():continue
        cfg=read(run/'config.json')['config'];ts=read(run/'ticks.json');ev=read(run/'events.json')
        with np.load(run/'physical_log.npz',allow_pickle=False) as data:z={k:data[k] for k in data.files}
        dt=z['t_end']-z['t'];modes=np.repeat(np.array([t['mode'] for t in ts]),4)
        assert len(modes)==len(dt)
        changes=[dict(time_s=t['t_s'],mode=t['mode'],scheduled=t['scheduled_phase'],guard=t['guard'],
            E_J=t['actual_balances_J'][0],H_mJ=t['actual_balances_J'][1]*1000)
            for i,t in enumerate(ts) if i==0 or t['mode']!=ts[i-1]['mode']]
        phases=z['phase'];search=[]
        mask=(phases=='search') & (modes=='Track')
        starts=np.flatnonzero(mask & ~np.r_[False,mask[:-1]])
        for i in starts:
            end=i+1
            while end<len(mask) and mask[end]:end+=1
            search.append(dict(entry_s=float(z['t'][i]),exit_s=float(z['t'][end]) if end<len(mask) else None,
                exit_phase=str(phases[end]) if end<len(mask) else None,
                exit_supervisor=str(modes[end]) if end<len(mask) else None,
                minimum_Fn_N=float(z['task_force'][i:end,2].min()),
                minimum_rate_rad_s=float(z['reference_rate_rad_s'][i:end].min()) if 'reference_rate_rad_s' in z else None,
                entry_phase_rad=float(z['reference_phase_rad'][i]) if 'reference_phase_rad' in z else None,
                exit_phase_rad=float(z['reference_phase_rad'][end]) if end<len(mask) and 'reference_phase_rad' in z else None))
        over=z['task_force'][:,2]>15.;spans=[]
        for i in np.flatnonzero(over & ~np.r_[False,over[:-1]]):
            end=i+1
            while end<len(over) and over[end]:end+=1
            spans.append(dict(start_s=float(z['t'][i]),end_s=float(z['t_end'][end-1]),
                return_le_15_s=float(z['t'][end]) if end<len(over) else None,
                censored=bool(end==len(over)),peak_N=float(z['task_force'][i:end,2].max())))
        attempts=read(run/'attempts.json');nested=[]
        for a in attempts:
            if a['reason']=='proposal_rejected_stored_fallback':
                detail=a['detail'];qp=detail.get('qp',{})
                nested.append(dict(source_s=a['time_s'],stage=detail.get('stage'),future_s=detail.get('time_s'),
                    reason=detail.get('reason'),qp_status=qp.get('status'),
                    native_advisory=qp.get('native_force_advisory'),detail=detail))
        active=cfg.get('native_force_upper_advisory',False)
        high_intervals=np.any(over.reshape(-1,4),axis=1)
        high_qp_statuses=dict(collections.Counter(ts[j]['qp_status'] for j in np.flatnonzero(high_intervals)))
        checks=dict(native_tick_alignment=True,zero_task_credit=bool(np.all(z['c_T']==0)),
            zero_robot_credit=bool(np.all(z['c_R']==0)),
            unexpected_contact_count=int(z['n_unexpected'].sum()),
            actual_joint_speed_max_rad_s=float(abs(z['qvel']).max()),
            ledger_closure_max_J=float(abs(z['ledger_error']).max()),
            human_power_identity_max_W=float(abs(z['p_H']+np.sum(z['human_force']*z['human_velocity'],axis=1)).max()))
        if active:
            assert np.isfinite(z['native_Fn_end_N']).all()
            checks.update(endpoint_diagnostics_complete=True,
                detector_Fn_min_N=float(z['detector_Fn_N'].min()),
                interval_flag_constant=bool(np.all(np.ptp(z['native_interval_over_15'].reshape(-1,4).astype(int),axis=1)==0)),
                high_Fn_zero_credit=bool(np.all(z['contact_booked_credit_W'][over]==0)))
        latest=read(f);entry_events=latest.get('native_force_policy',{}).get('contact_reference_events',[])
        with np.load(run/'initial.npz',allow_pickle=False) as initial:
            previous=initial['previous'];commands=z['tau_a'][::4]
            delta=np.diff(np.vstack([previous,commands]),axis=0)
            checks['actual_slew_max_fraction_of_limit']=float((abs(delta)/(.001*np.array([300,300,250,250,200,150,150]))).max())
        true_resume=[]
        kin_model=mujoco.MjModel.from_binary_path(str(run/'native_model.mjb')) if active else None
        kin_data=mujoco.MjData(kin_model) if active else None
        tcp_id=kin_model.site('tcp').id if active else None
        def tcp(index):
            kin_data.qpos[:]=z['q'][index]
            mujoco.mj_kinematics(kin_model,kin_data)
            return kin_data.site_xpos[tcp_id].copy()
        if active:
            for e in entry_events:
                if e['old']=='search' and e['new']=='slide':
                    begin=int(np.searchsorted(z['t'],e['time_s']-1e-9));end=begin
                    while end<len(dt) and modes[end]=='Track' and phases[end]=='slide':end+=1
                    if end>begin:
                        j=end-1;advance=float(z['reference_phase_rad'][j]-e['phase_rad'])
                        if advance<=1e-6:continue
                        xy=np.array([tcp(k)[:2] for k in [*range(begin,end,16),j]])
                        true_resume.append(dict(entry=e,observed_s=float(z['t'][j]),
                            rate_rad_s=float(z['reference_rate_rad_s'][j]),phase_rad=float(z['reference_phase_rad'][j]),
                            actual_phase_advance_rad=advance,
                            full_rate_restored=bool(z['reference_rate_rad_s'][begin:end].max()>=.99*2*np.pi/30.),
                            actual_TCP_xy_displacement_m=float(np.linalg.norm(xy[-1]-xy[0])),
                            actual_TCP_xy_path_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),
                            next_phase=str(phases[end]) if end<len(dt) else None,
                            next_supervisor=str(modes[end]) if end<len(dt) else None))
        hashes={n:sha(run/n) for n in ['initial.npz','config.json','inputs.json','physical_log.npz','ticks.json','events.json','attempts.json','summary.json']}
        source_dir=run.with_name(run.name+'_sources')
        code_equal={p.name:sha(p)==sha(Path('kuka_table_sim')/p.name) for p in source_dir.glob('*.py')}
        result.append(dict(group=f.parents[2].name,case=run.name,path=str(run.resolve()),config=cfg,
            initial_s=float(z['t'][0]),end_s=float(z['t_end'][-1]),native_rows=len(dt),
            Fn_min_N=float(z['task_force'][:,2].min()),Fn_max_N=float(z['task_force'][:,2].max()),
            Fn_Track_max_N=float(z['task_force'][modes=='Track',2].max()) if (modes=='Track').any() else None,
            native_endpoint_max_N=float(z['native_Fn_end_N'].max()) if active else None,
            over_15_duration_s=float(dt[over].sum()),over_15_spans=spans,
            actual_high_interval_qp_status_counts=high_qp_statuses,
            E_min_J=float(z['b_E'].min()),H_min_mJ=float(z['B_H'].min()*1000),
            signed_human_work_J=float(z['p_H']@dt),actuator_work_J=float(z['P_a']@dt),
            gravity_exchange_J=float(z['delta_U_g_J'].sum()),task_credit_J=float(z['c_T']@dt),
            controller_phase_changes=[dict(time_s=float(z['t'][j]),phase=str(phases[j]),supervisor=str(modes[j]))
                for j in range(1,len(phases)) if phases[j]!=phases[j-1]],
            search=search,actual_resumes=true_resume,supervisor_changes=changes,
            final_mode=latest['final_mode'],first_failure=latest.get('first_failure'),
            source_candidate_failures=nested,input_window_completed=latest.get('input_window_completed'),
            prefix_verified=latest.get('prefix_verified'),checks=checks,hashes=hashes,
            source_files_match_current=code_equal))
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();r=runs(a.out)
    provenance=dict(scope='actual saved native execution; uncommitted forecasts separate',runs=r)
    historical=Path('/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage13_site_direction_20261119/runs')
    controls=[]
    for x in r:
        if x['group']!='control':continue
        with np.load(Path(x['path'])/'physical_log.npz',allow_pickle=False) as new,np.load(historical/x['case']/'physical_log.npz',allow_pickle=False) as old:
            keys=['t','q','qvel','tau_a','P_a','p_H','b_E','B_H','task_force']
            controls.append(dict(case=x['case'],shape_match=new['t'].shape==old['t'].shape,
                max_errors={k:float(np.max(abs(new[k]-old[k]))) for k in keys if new[k].shape==old[k].shape}))
    provenance['legacy_control_vs_archive']=controls
    archived=read(Path('results/track-failure/outputs/stage13_brake_audit/evidence.json'))
    old=next(c for c in archived['cases'] if c['case_id']=='S4_D2_P50')['failed_attempt']['detail']['qp']
    roots=[]
    for x in r:
        if x['case']!='S4_D2_P50':continue
        ts=read(Path(x['path'])/'ticks.json');idx=min(range(len(ts)),key=lambda j:abs(ts[j]['t_s']-51.142))
        t=ts[idx];qp=t.get('qp')
        if qp is None:continue
        roots.append(dict(group=x['group'],tick_json_index=idx,time_s=t['t_s'],mode=t['mode'],
            qp_status=t['qp_status'],truth_accepted=qp['truth_accepted'],
            native_advisory=qp.get('native_force_advisory'),
            torque_exactly_matches_historical_rejected_candidate=bool(np.array_equal(qp['torque_Nm'],old['torque_Nm'])),
            historical_native_endpoint_N=15.+old['verifier_limiting_row']['raw_residual']))
    provenance['historical_P50_candidate_now_actually_executed']=roots
    (a.out/'RESULTS.json').write_text(json.dumps(provenance,indent=2)+'\n')
    rows=[dict(group=x['group'],case=x['case'],start_s=x['initial_s'],end_s=x['end_s'],
        native_rows=x['native_rows'],Fn_max_N=x['Fn_max_N'],native_endpoint_max_N=x['native_endpoint_max_N'],
        over_15_s=x['over_15_duration_s'],E_min_J=x['E_min_J'],H_min_mJ=x['H_min_mJ'],
        actual_Search_entries=len(x['search']),actual_resumes=len(x['actual_resumes']),
        final_mode=x['final_mode'],task_credit_J=x['task_credit_J'],prefix_verified=x['prefix_verified']) for x in r]
    with (a.out/'cases.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    rb=read(a.out/'RESULTS.json');csvrows=list(csv.DictReader((a.out/'cases.csv').open()))
    assert len(rb['runs'])==len(csvrows)
    for x,y in zip(rb['runs'],csvrows):
        for k in ['Fn_max_N','E_min_J','H_min_mJ','task_credit_J']:assert float(y[k])==x[k]
    (a.out/'readback.json').write_text(json.dumps(dict(status='PASS',runs=len(r),csv_json_numeric_fields_match=True),indent=2)+'\n')
    print(json.dumps(rows,indent=2))
if __name__=='__main__':main()
