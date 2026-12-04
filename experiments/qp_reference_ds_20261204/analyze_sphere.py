"""Read completed native streams and replay selected saved-state QPs only."""
from pathlib import Path
from collections import Counter
import sys,json,gzip,copy,math,hashlib,lzma,base64
import numpy as np
import mujoco

J=Path(__file__).resolve().parent
load=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def logs(p,name):
    with gzip.open(p/(name+'.jsonl.gz'),'rt') as f:
        for line in f:yield json.loads(line)
def no_physics(*a,**kw):raise RuntimeError('Physical integration forbidden in evidence audit')
for name in ['mj_step','mj_step1','mj_step2']:setattr(mujoco,name,no_physics)
sys.argv=['offline_audit','--out',str(J/'offline_unused')]
import run_sphere as rs
import sphere_qp as qp
from frozen_c import ROOT,PIN,sw
CP=load(J/'SPHERE_INITIAL.json')
boot0=load(J/'compressed_trials/speed_10/run/BOOT.json')
runner=rs.SphereRun(boot0['settings'],boot0['preset'])
actual_solve=qp.osqp.OSQP.solve;captures=[]
def capture(self,*a,**kw):
    z=actual_solve(self,*a,**kw);captures.append(z);return z
qp.osqp.OSQP.solve=capture
norm=lambda v:math.sqrt(sum(x*x for x in v))
def tangent_increment(a,b):
    x=(a[0]+b[0])/2-.55;y=(a[1]+b[1])/2
    return (-y*(b[0]-a[0])+x*(b[1]-a[1]))/math.hypot(x,y)

def effects(cs,qs):
    track=[c for c in cs if c['mode']=='Track'];by={c['control_tick']:c for c in cs}
    pos=next((c for c in track if c['qp']['sigma_J'][1]>1e-12),None)
    if pos is None:return dict(verified=False,reason='No production H slack above 1 pJ; no certified onset')
    k0=pos['control_tick'];candidates={max(0,k0-2),max(0,k0-1),k0}
    for c in track:
        if c['control_tick']>=k0:break
        if c['qp']['sigma_J'][1]>0 or c['predictor_margins_J'][1]-1e-6<c['human_shaping']['target_J']-1e-12:
            candidates.add(c['control_tick'])
    checks=[]
    for k in sorted(candidates):
        c=by[k];q=qs[k];u=np.array(c['nominal']);prev=np.array(by[k-1]['torque'] if k else CP['previous_actual'])
        pred=runner.predictor.build(np.array(q['q']),np.array(q['v']),u,np.array(c['force_predicted_mean']),c['C_J']+c['executed_drive_J'],c['H_lower_J'],prev,beta=q['state']['beta'],mu=q['state']['mu'])
        rows=qp.build_rows(pred,runner.model,runner.base,u,prev,runner.qs)
        captures.clear();full=qp.solve_rows(rows,u,runner.qs);dual=captures[-1].y.copy() if captures else None
        keep=rows['which']!=1;altrows={**rows,**{name:rows[name][keep] for name in ['softA','softb','which']}}
        alt=qp.solve_rows(altrows,u,runner.qs)
        assert full['accepted'] and alt['accepted'],(k,full['cause'],alt['cause'])
        replay=float(np.max(abs(np.array(full['torque'])-c['torque'])));assert replay<1e-8,(k,replay)
        effect=float(np.max(abs(np.array(full['torque'])-alt['torque'])))
        checks.append(dict(t_s=round(c['elapsed_s'],6),control_tick=k,production_replay_error_Nm=replay,remove_only_H_soft_torque_difference_Nm=effect,sigma_H_uJ=full['sigma_J'][1]*1e6,nominal_Hsoft_gap_min_uJ=float(min(rows['softb'][~keep])*1e6),H_soft_scaled_dual_max=0. if dual is None else float(max(dual[len(rows['b'])+np.flatnonzero(~keep)])),retained_hard_rows=len(rows['b']),removed_H_soft_rows=int(sum(~keep))))
    first=next((c for c in checks if c['remove_only_H_soft_torque_difference_Nm']>1e-8),None)
    earlier=[x for x in checks if first and x['control_tick']<first['control_tick']]
    return dict(verified=first is not None,first=first,before=earlier[-1] if earlier else None,tolerance_Nm=1e-8,method='Screen every preceding Track command using H slack/nominal soft targets, replay all earlier violations or nonzero H slacks and adjacent ticks; remove only the two H soft rows, retain every hard/C row and objective; native integration disabled',earlier_commands_screened=first['control_tick'] if first else k0,earlier_max_H_slack_J=max((c['qp']['sigma_J'][1] for c in track if first and c['control_tick']<first['control_tick']),default=0),offline_checks=checks)

def state(d,t):
    c=d['cmd'].get(t//2)
    if c is None:return None
    h=c['H_est_before_J']*1000;mh=c['current_margins_J'][1]*1000
    prior=d['samples'].get(t)
    return dict(t_s=round(c['elapsed_s'],6),control_tick=c['control_tick'],mode=c['mode'],H_actual_pre_mJ=prior['H_mJ'] if prior else 18.95,Fn_at_decision_N=prior['Fn'] if prior else 9.401670296426142,H_est_pre_mJ=h,mH_mJ=mh,b_H_lo_mJ=c['H_lower_J']*1000,R_H_mJ=(c['H_lower_J']-c['current_margins_J'][1])*1000,equivalent_threshold_mJ=h-mh+1)

def window(d,lo,hi,track=False):
    aa=[d['samples'].get(t) for t in range(lo+1,hi+1)]
    if hi<=lo or any(x is None for x in aa):return None
    if track and any(x['mode']!='Track' for x in aa):return None
    dt=(hi-lo)*.001;cc=[d['cmd'][k] for k in range(lo//2,(hi+1)//2) if k in d['cmd']]
    w=sum(x['work'] for x in aa);ew=sum(x['estimated_work'] for x in aa)
    return dict(lo_s=lo/1000,hi_s=hi/1000,native_samples=len(aa),Track_fraction=sum(x['mode']=='Track' for x in aa)/len(aa),human_force_N=sum(x['force'] for x in aa)/len(aa),vt_TCP_mm_s=1000*sum(x['dp'] for x in aa)/dt,vt_contact_locus_mm_s=1000*sum(x['contact_dp'] for x in aa)/dt,Fn_N=sum(x['Fn'] for x in aa)/len(aa),signed_real_human_output_mJ=w*1000,signed_real_human_power_mW=w*1000/dt,estimated_output_mJ=ew*1000,estimated_power_mW=ew*1000/dt,positive_output_mJ=1000*sum(max(0,x['work']) for x in aa),incoming_work_mJ=1000*sum(max(0,-x['work']) for x in aa),max_nominal_correction_Nm=max((max(abs(a-b) for a,b in zip(c['torque'],c['nominal'])) for c in cc),default=0),min_mH_mJ=min((c['current_margins_J'][1]*1000 for c in cc),default=None))

def read(speed):
    p=J/f'compressed_trials/speed_{speed}/run';b=load(p/'BOOT.json');r=load(p/'RESULT.json');ev=load(p/'EVENTS.json');cf=load(p/'C_FINAL.json')
    assert b['settings']==boot0['settings'] and b['preset']==boot0['preset']
    expected=copy.deepcopy(boot0['source_inputs']);expected['C_resolved_config']['speed_m_s']=speed/1000
    assert b['source_inputs']==expected
    assert b['sim_dt_s']==.001 and b['control_Ts_s']==.002 and r['requested_sim_s']==11
    assert b['settings']['qp']['alpha_H']==.005 and b['settings']['qp']['alpha']==.05 and b['human_cbf_r2']==0
    assert b['settings']['account']['H_initial_mJ']==b['settings']['account']['H_cap_mJ']==18.95
    cs=list(logs(p,'CONTROLS'));cmd={x['control_tick']:x for x in cs};qs={x['tick']//2:x for x in logs(p,'C_QUERIES')}
    samples={};prev_tcp=np.array(qs[0]['geometry']['point'])+.009*np.array(qs[0]['geometry']['normal'])
    end=0;hold=0.;force_error=0.;drive_error=0.;sensor_error=0.;conjugacy=0.;sumwork=0.;sumdrive=0.;maxslew=0.;qv_error=0.;nomerr=0.;sumest=0.;work_by={};count_by=Counter();brake_exceed=0.;max_exceed=0.;max_fn=0.;minh=18.95;maxh=18.95;beta_updates=0
    pair_rows={};last=None
    for n in logs(p,'NATIVE'):
        t=round(n['elapsed_s']*1000);k=n['control_tick'];c=cmd[k]
        assert round(n['time_s']*1000)==t-1
        hold=max(hold,max(abs(a-b) for a,b in zip(n['actual_tau'],c['torque'])))
        expected_settle=(n['native_tick']%2==1);assert n['command_settled']==expected_settle
        if not n['native_tick']%2:
            q=qs[k];qv_error=max(qv_error,max(abs(a-b) for a,b in zip(q['q']+q['v'],n['q']+n['v'])));nomerr=max(nomerr,max(abs(a-b) for a,b in zip(q['raw_nominal'],c['nominal'])))
        work=-sum(f*(v-u) for f,v,u in zip(n['force'],n['human_point_end'],n['human_point']))
        drive=sum(u*(v-q) for u,v,q in zip(n['actual_tau'],n['q_end'],n['q']))-n['U_g_delta_J']
        force_error=max(force_error,abs(work-n['human_out_J']));drive_error=max(drive_error,abs(drive-n['drive_J']))
        sensor_error=max(sensor_error,n['C_FT_truth_error_N']);conjugacy=max(conjugacy,abs(n['power_conjugacy_error']));maxslew=max(maxslew,n['slew_ratio']);max_fn=max(max_fn,n['Fn_N'],n['Fn_end_N']);minh=min(minh,n['H_J']*1000);maxh=max(maxh,n['H_J']*1000)
        dp=tangent_increment(prev_tcp,n['tcp']);contact_dp=tangent_increment(n['sphere_contact_point'],n['sphere_contact_point_end']);prev_tcp=n['tcp']
        sumwork+=work;sumdrive+=drive;sumest+=n['estimated_human_out_J'];count_by[k]+=1
        work_by.setdefault(k,[0.,0.]);work_by[k][0]+=drive;work_by[k][1]+=work
        samples[t]=dict(dp=dp,contact_dp=contact_dp,force=norm(n['force']),Fn=n['Fn_end_N'],work=work,estimated_work=n['estimated_human_out_J'],mode=n['mode'],H_mJ=n['H_J']*1000,cumulative_work_mJ=sumwork*1000,H_est_mJ=n['H_est_J']*1000)
        end=t;last=n
    assert len(samples)==r['native_steps']==2*len(cs) and all(v==2 for v in count_by.values())
    assert max(hold,qv_error,nomerr,force_error,drive_error)<1e-12
    for c in cs:
        dd,hh=work_by[c['control_tick']];assert max(abs(dd-c['executed_drive_J']),abs(hh-c['executed_human_out_J']))<1e-12
        if c['mode']=='Brake':
            err=c['brake_budget_before_J']-dd-c['brake_budget_after_J'];assert abs(err)<1e-12
            ex=dd-c['predicted_brake_drive_upper_J'];brake_exceed+=ex>0;max_exceed=max(max_exceed,ex)
    assert abs(sumwork-r['actual_human_output_J'])<1e-11
    assert abs(b['initial_H_J']-sumwork-r['H_spill_J']-r['H_J'])<1e-11
    assert abs(r['C_closure_J'])<1e-11 and abs(r['H_closure_J'])<1e-11
    assert all(abs(c['H_lower_J']-(c['H_est_before_J']-.00095))<1e-14 for c in cs)
    br=next((e for e in ev if e['type']=='Track_to_Brake'),None);assert br and all(c['C_J']==r['C_J'] for c in cs if c['mode']=='Brake')
    assert cf['prediction_builds']==sum(c['normal_Cn'] is not None for c in cs)
    assert cf['native_packets']==len(samples) and cf['estimator_commits']==len(cs) and cf['control_queries']==len(cs)+1
    assert all(abs(q['measurement_age_s']-.001)<1e-9 and q['availability_time_s']<=q['elapsed_s']+1e-9 for q in qs.values())
    ups=list(logs(p,'C_UPDATES'));beta_updates=sum(x['event']['u_beta'] for x in ups)
    q=qs[0];n=np.array(q['geometry']['normal']);pt=np.array(q['geometry']['point']);rho=1.009+q['geometry']['gap'];er=np.r_[(pt[:2]-[.55,0])/np.linalg.norm(pt[:2]-[.55,0]),0.];et=np.cross([0.,0.,1.],er);Bgeo=np.eye(3)-.009/rho*(np.eye(3)-np.outer(n,n));vw=np.array(q['field']['v_wipe']);tangent=float(et@Bgeo@vw)*1000
    assert abs(tangent-speed)<1e-10
    d=dict(cmd=cmd,controls=cs,query=qs,samples=samples,brake=br,boot=b,result=r,last=last)
    eff=effects(cs,qs);d['effect']=eff
    bh=round(br['elapsed_s']*1000);etm=round(eff['first']['t_s']*1000) if eff['verified'] else None
    stage=[(t,x) for t,x in samples.items() if 2500<t<=9300 and x['force']>1e-9]
    limits=runner.base['physical_limits_unchanged'];tcp=last['tcp'];dist={f'{axis}_{side}_m':(tcp[i]-limits['tcp_low_m'][i] if side=='lo' else limits['tcp_high_m'][i]-tcp[i]) for i,axis in enumerate('xyz') for side in ['lo','hi']}
    summary=dict(speed_mm_s=speed,path=str(p),status=r['status'],requested_s=11,first_H_soft_effect=eff,brake_s=round(br['elapsed_s'],6),brake_cause=br['cause'],brake_mH_mJ=1000*br['current_margins_J'][1],end_s=end/1000,end_reason=r['failure']['message'] if r['failure'] else None,final_mode=r['final_mode'],events=ev,controls=len(cs),native_steps=len(samples),track_controls=sum(c['mode']=='Track' for c in cs),brake_controls=sum(c['mode']=='Brake' for c in cs),solver_calls=sum(c['qp'].get('solver_called',False) for c in cs),failed_Track_solves=sum(c['mode']=='Track' and not c['qp']['accepted'] for c in cs),min_actual_H_mJ=r['min_H_J']*1000,max_actual_H_mJ=maxh,min_C_J=r['min_C_J'],final_C_J=r['C_J'],final_H_mJ=r['H_J']*1000,peak_surface_Fn_N=max_fn,peak_human_force_N=max(x['force'] for x in samples.values()),initial_setpoint=dict(contact_locus_tangent_mm_s=tangent,TCP_tangent_mm_s=float(et@vw)*1000,v_wipe_m_s=vw.tolist(),Fref_N=q['field']['Fref'],contact=q['state']['contact']),feedback=dict(initial_tracker_state=q['state'],queries=cf['control_queries'],estimator_commits=cf['estimator_commits'],beta_updates=beta_updates,mu_updates=sum(x['event']['u_mu'] for x in ups),native_packets=cf['native_packets'],measurement_age_s=.001,qv_live_identity_error=qv_error,nominal_torque_identity_error_Nm=nomerr,FT_truth_identity_error_N=sensor_error,one_Track_prediction_per_attempt=cf['prediction_builds'],torque_hold_error_Nm=hold,maximum_slew_ratio=maxslew),ledger=dict(signed_real_human_output_mJ=sumwork*1000,estimated_output_mJ=sumest*1000,settled_real_human_output_mJ=r['settled_human_output_J']*1000,unsettled_human_output_mJ=r['unsettled_human_output_J']*1000,spill_mJ=r['H_spill_J']*1000,H_closure_J=r['H_closure_J'],C_closure_J=r['C_closure_J'],actual_credit_J=r['actual_credit_J'],brake_payment_J=r['C_Brake_payment_J'],brake_budget_final_J=r['brake_budget_remaining_J'],brake_budget_closure_J=r['brake_budget_closure_J'],brake_work_exceeded_forecast_plus_epsilon_count=brake_exceed,max_exceedance_J=max_exceed,actual_work_identity_error_J=force_error,drive_identity_error_J=drive_error),states=dict(push4_start=state(d,2500),first_H_soft=state(d,etm) if etm else None,Brake=state(d,bh),last_completed=state(d,end-2)),terminal=dict(next_command_dispatched=False,violations=ev[-1]['detail']['violations'],actual_final_TCP_m=tcp,actual_final_workspace_distances_m=dist,closest_actual_workspace_face=min(dist,key=dist.get),partial_native_steps=r['partial_control_native_steps']),push4=dict(scheduled_start_s=2.5,scheduled_plateau_s=2.9,scheduled_release_start_s=8.9,scheduled_end_s=9.3,actual_first_nonzero_interval_start_s=(stage[0][0]-1)/1000 if stage else None,actual_last_nonzero_interval_end_s=stage[-1][0]/1000 if stage else None,actual_nonzero_duration_s=len(stage)*.001,censored=end<9300,Track_overlap_s=max(0,min(bh,9300)-2500)/1000,H_soft_delay_from_start_s=etm/1000-2.5 if etm else None,H_soft_delay_from_plateau_s=etm/1000-2.9 if etm else None,Brake_delay_from_start_s=bh/1000-2.5,Brake_delay_from_plateau_s=bh/1000-2.9),work_windows=dict(push_start_to_Brake=window(d,2500,bh,True),push_start_to_actual_end=window(d,2500,end)),wall_s=r['wall_s'])
    track_samples=[(t,x) for t,x in samples.items() if x['mode']=='Track']
    summary['contact_diagnostic']=dict(min_Fn_Track_N=min(x['Fn'] for t,x in track_samples),Track_loaded_fraction=sum(x['Fn']>0 for t,x in track_samples)/len(track_samples),first_unloaded_Track_endpoint_s=next((t/1000 for t,x in track_samples if x['Fn']<=0),None),first_unloaded_Brake_endpoint_s=next((t/1000 for t,x in samples.items() if x['mode']=='Brake' and x['Fn']<=0),None),Track_contact_radius_RMS_error_mm=1000*math.sqrt(sum((qs[c['control_tick']]['geometry']['r_contact']-.08)**2 for c in cs if c['mode']=='Track')/sum(c['mode']=='Track' for c in cs)),Track_orientation_axis_error_max_deg=max(qs[c['control_tick']]['orientation']['axis_error_deg'] for c in cs if c['mode']=='Track'))
    summary['max_H_slack_uJ']=max(c['qp']['sigma_J'][1] for c in cs if c['mode']=='Track')*1e6
    summary['min_mH_Track_mJ']=min(c['current_margins_J'][1] for c in cs if c['mode']=='Track')*1000
    summary['push1']=dict(scheduled_start_s=.5,scheduled_plateau_s=.7,scheduled_release_start_s=1.3,scheduled_end_s=1.5,actual_peak_N=max(x['force'] for t,x in samples.items() if 500<t<=1500),actual_nonzero_duration_s=sum(x['force']>1e-9 for t,x in samples.items() if 500<t<=1500)*.001)
    summary['work_windows']['push_start_to_H_soft']=window(d,2500,etm,True) if etm and etm>2500 else None
    print('SPHERE_RUN_AUDIT',json.dumps({k:v for k,v in summary.items() if k in ['speed_mm_s','brake_s','brake_cause','end_s','min_actual_H_mJ','feedback','ledger','contact_diagnostic']}|{'Hsoft':{k:v for k,v in eff.items() if k!='offline_checks'}}),flush=True)
    return summary,d

outs=[];ds={}
for speed in [10,15,20]:
    o,d=read(speed);outs.append(o);ds[speed]=d
    assert d['query'][0]['q']==ds[10]['query'][0]['q'] and d['query'][0]['v']==ds[10]['query'][0]['v'] and d['query'][0]['state']==ds[10]['query'][0]['state']
common=min(round(o['brake_s']*1000) for o in outs);hi=50*(common//50);lo=hi-400
windows=[]
for name,a,b in [('plateau_early',2900,3100),('late_shared_4N_Track',lo,hi)]:
    ww=[dict(speed_mm_s=s,**window(d,a,b,True)) for s,d in ds.items()]
    assert all(abs(w['human_force_N']-4)<1e-10 for w in ww)
    windows.append(dict(name=name,lo_s=a/1000,hi_s=b/1000,metrics=ww))
columns=['t_s','human_force_N','vt_TCP_mm_s','Fn_N','H_est_pre_mJ','mH_mJ','equivalent_H_threshold_mJ','real_human_power_mW','estimated_human_power_mW','mode','Track_fraction','cumulative_real_human_output_mJ','max_nominal_correction_Nm','vt_contact_locus_mm_s']
for o in outs:
    d=ds[o['speed_mm_s']];end=round(o['end_s']*1000);rows=[];mixed=[]
    for a in range(0,end-49,50):
        b=a+50;w=window(d,a,b);frac=w['Track_fraction']
        if frac not in (0,1):mixed.append(dict(lo_s=a/1000,hi_s=b/1000,Track_fraction=frac));continue
        tm=2*((a+25)//2);c=d['cmd'][tm//2];h=c['H_est_before_J']*1000;mh=c['current_margins_J'][1]*1000
        row=[(a+b)/2000,w['human_force_N'],w['vt_TCP_mm_s'],w['Fn_N'],h,mh,h-mh+1,w['signed_real_human_power_mW'],w['estimated_power_mW'],'Track' if frac else 'Brake',frac,d['samples'][b]['cumulative_work_mJ'],w['max_nominal_correction_Nm'],w['vt_contact_locus_mm_s']]
        rows.append([round(v,8) if isinstance(v,float) else v for v in row])
    o['rows']=rows;o['mixed_50ms_bins_dropped']=mixed;o['terminal_partial_bin_dropped']=dict(start_s=(end//50)*.05,end_s=end/1000,native_samples=end%50)
summary=dict(schema='A-C-actual-sphere-speed-v1',settings=dict(geometry=dict(sphere_centre_m=runner.table.sphere_centre.tolist(),sphere_radius_m=1.,tool_radius_m=.009,contact_circle_radius_m=.08,contact_circle_height_m=.15,plant_k_N_m=38000,plant_c_Ns_m=40,plant_mu=.15,slip_regularization_m_s=.002,normal='outward radial sphere normal; signed gap=rho-R-tool_radius',orientation='exact C minimal-axis-rotation shortest SLERP, distance gain5/m, no yaw anchor or integral',circle='contact locus circular slice; v_wipe TCP includes rho/(rho-a) lift',sphere_domain='upper hemisphere and contact radial>5mm; replaces planar material-map footprint only',workspace_low_m=runner.base['physical_limits_unchanged']['tcp_low_m'],workspace_high_m=runner.base['physical_limits_unchanged']['tcp_high_m'],hard_Fn_N=15),H_initial_cap_mJ=18.95,H_error_mJ=.95,eta_H_mJ=1,rho=.30,alpha_H=.005,alpha_C=.05,r2=0,native_dt_s=.001,control_dt_s=.002,prediction='single linearly implicit2ms endpoint; full analytic A,Cn and seven torque columns, no live FD or postselection physics',reference_force_N=10,checkpoint_sha256=sha(J/'SPHERE_INITIAL.json'),checkpoint_source_time_s=3.5,source_PIN=PIN,canonical_QP_preserved=True,physical_changes=['C sphere plant/material coefficients and exact orientation/impedance replace prior planar plant/controller','C sphere domain replaces planar footprint; A workspace/force/actuator/account/Brake gates unchanged','actual human application overrides C standalone link6: original A link4 material point and original A waveform retained'],baseline_settings=boot0['settings'],human_preset=boot0['preset']),columns=columns,averaging=dict(row_time='midpoint of50ms full native bin from0s',velocity='sum actual1ms TCP increments projected on midpoint world-z azimuth tangent about[.55,0], divided by bin duration; mm/s, signed CCW. contact_locus separately uses x-a*n increments',normal_force='mean actual native endpoint surface Fn_N; distinct from external human push',human_work='-actual held external force dot actual link4 material-point displacement; positive robot-to-human debits H; incoming work negative and cap spill explicit',H='predecision estimate at actual nearest midpoint decision; equivalent threshold=H_est_pre-mH+1mJ; H_lower=H_est_pre-.95mJ',mixed='mixed-mode bins omitted and listed; terminal partial omitted; exact event times preserved',common_Track_end_s=common/1000),runs=outs,common_windows=windows,QA=load(J/'QA.json'),resource_attempts=[dict(path=str(J/f'speed_{s}/run'),status='RESOURCE_FAILURE_UNAUDITED',reason='Initial parallel startup ended without RESULT/NATIVE; ENOSPC observed in driver, only BOOT/PROGRESS/stdout retained; exact physical end/cause unverified, excluded from primary comparisons') for s in [10,15]])
summary['source_and_logging_audit']=load(J/'SOURCE_AND_LOGGING_AUDIT.json')
summary['latest_C_validation_inspection']=load(J/'LATEST_C_INSPECTION.json')
raw=json.dumps(summary,separators=(',',':'),allow_nan=False).encode();(J/'SPHERE_DATA.json').write_bytes(raw)
(J/'SUMMARY.json').write_text(json.dumps({**summary,'runs':[{k:v for k,v in o.items() if k!='rows'} for o in outs]},indent=2)+'\n')
blob=lzma.compress(raw,preset=6);encoded=base64.b64encode(blob).decode();parts=[encoded[i:i+1000] for i in range(0,len(encoded),1000)];digest=hashlib.sha256(blob).hexdigest()
(J/'SPHERE_DATA.xz').write_bytes(blob);(J/'TRANSFER.stdout').write_text('\n'.join([f'SPHERE_INFO {len(raw)} {len(blob)} {digest}']+[f'SPHERE_PART {i} {v}' for i,v in enumerate(parts)])+'\n')
(J/'TRANSFER.json').write_text(json.dumps(dict(raw_bytes=len(raw),compressed_bytes=len(blob),sha256=digest,parts=len(parts)),indent=2)+'\n')
print('SPHERE_METRICS',json.dumps(dict(runs=[{k:o[k] for k in ['speed_mm_s','brake_s','end_s','min_actual_H_mJ','states','push4','terminal']} for o in outs],common_windows=windows),separators=(',',':')),flush=True)
print('TRANSFER_READY',len(raw),len(blob),digest,len(parts),flush=True)
