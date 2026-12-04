"""Two preload-option trials and old paired native event/trace readout; no physics."""
from __future__ import annotations
import argparse,copy,hashlib,json,math,gzip,base64,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from .sphere_force_readout import Stats
from .sphere_normal_preload_option import ROOT,NormalPreloadOption,hz,sw,method_name


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def one_condition(out,name,*,khat,drop):
    p=out/name;c=json.loads((p/'CONFIG.json').read_text());sm=json.loads((p/'summary.json').read_text());init=json.loads((p/'INITIAL.json').read_text())
    man=json.loads((p/'native/manifest.json').read_text());h=.001;dt=.002;author=name.startswith('amanhoud')
    centre=np.array(c['centre_xy_m']);rates=np.array(c['slew_Nm_s'])
    limits=np.array([max(abs(float(x)) for x in n.attrib['ctrlrange'].split()) for n in ET.parse(ROOT/'assets/iiwa14_torque.xml').findall('.//actuator/motor')])
    prev_tau=np.array(init['initial_torque_reference']);prev_packet=None;prev_applied=None;window=[];energy=60.
    replay=None if author else NormalPreloadOption(c,khat=khat,drop_additive_preload=drop);count=0;updates=0;held_bad=0;held_aux_bad=0;clock_err=0.;slew_max=0.;slew_n=0;amp_n=0
    contact_n=0;loaded_n=0;entries=[];exits=[];lastcontact=False;segment=0;angle=0.;firstlap=None;rad=Stats();peak=(-1.,None)
    over_n=0;over_start_n=0;overevents=[];overopen=None;band=None;bands=[];fdchanges=[];lastfd=None;firstfull=None;firstconfirmed=None
    rows=[];stats={};noisehash=hashlib.sha256();amax=dict(FT=0.,KV=0.,tank=0.,gate=0.,estimator=0.,depth=0.)
    def updateerr(key,x):amax[key]=max(amax[key],float(np.max(abs(x))))
    def pop(k,x):stats.setdefault(k,Stats()).add(x)
    for part in man['chunks']:
        f=p/part['path'];assert f.stat().st_size==part['bytes'] and sha(f)==part['sha256']
        with np.load(f,allow_pickle=False) as z:a={k:z[k] for k in z.files}
        t=a['tick'];n=len(t);assert np.array_equal(t,np.arange(count,count+n)) and np.array_equal(a['time'],t*h)
        assert all(np.isfinite(x).all() for x in a.values());assert (a['model_dt']==h).all() and (a['control_dt']==dt).all() and (a['controller_h']==dt).all()
        assert np.array_equal(a['control_due'],t%2==0) and np.array_equal(a['control_tick'],t//2*2)
        assert np.array_equal(a['measurement_tick'],np.maximum(-1,t//2*2-1))
        clock_err=max(clock_err,float(np.max(abs(a['simulation_END']-(t+1)*h))))
        noisehash.update(a['noise'].astype('<f8').tobytes())
        contact=(a['gap']<0)&(a['Fn_true']>0);both=contact&(a['gap_end']<0)&(a['Fn_true_end']>0)
        xy=a['point'][:,:2]-centre;r=np.linalg.norm(xy,axis=1);az=np.column_stack([-xy[:,1]/r,xy[:,0]/r,np.zeros(n)])
        speed=np.sum(a['contact_velocity']*az,axis=1)*1000;qe=a['point_end'][:,:2]-centre
        da=np.arctan2(xy[:,0]*qe[:,1]-xy[:,1]*qe[:,0],np.sum(xy*qe,axis=1))
        updateerr('KV',a['Fn_true']-np.where(a['gap']<0,np.maximum(0.,-c['km_N_m']*a['gap']+c['cm_Ns_m']*a['delta_dot']),0.))
        updateerr('FT',a['corrected_ft']-a['plant_force']);assert np.array_equal(a['command_tau'],a['actual_tau'])
        assert min(a['speed_margin'].min(),a['joint_margin'].min(),a['workspace_margin'].min())>=-1e-10
        prev_row=None
        for i in range(n):
            k=int(t[i]);now=float(a['time'][i]);end=(k+1)*h;due=k%2==0
            if due:
                updates+=1
                bounded=np.clip(a['raw_tau'][i],-limits,limits)
                expected=np.clip(bounded,prev_tau-rates*dt,prev_tau+rates*dt)
                assert np.array_equal(expected,a['actual_tau'][i])
                slew_max=max(slew_max,float(np.max(abs(a['actual_tau'][i]-prev_tau)/(rates*dt))))
                slew_n+=int(a['slew'][i]);amp_n+=int(a['amplitude'][i])
                expected_meas=np.zeros(3) if prev_packet is None else prev_packet['measured_force']
                assert np.array_equal(a['control_input_measured_force'][i],expected_meas)
                if author:
                    if prev_packet is not None:window=(window+[prev_packet['Fn_measured']])[-10:]
                    mu=float(np.mean(window)) if len(window)==10 else 0.;updateerr('gate',a['muF'][i]-mu)
                    fd=0. if max(a['gap'][i],0)>.05 else 3. if mu<3 else 10.
                    assert a['Fref'][i]==fd and a['window_n'][i]==len(window)
                    assert a['tank_pre'][i]==energy
                    expected_energy=float(np.clip(energy+dt*(a['alpha'][i]*a['pd'][i]-a['pr'][i]-a['pn'][i]),0,60))
                    # Output beta values are1 here; retain explicit condition.
                    assert a['beta_r'][i]==1 and a['beta_n'][i]==1
                    updateerr('tank',a['tank_post'][i]-expected_energy);energy=float(a['tank_post'][i])
                else:
                    if prev_packet is not None:
                        replay.n=prev_packet['normal'].copy()
                        replay.commit(dict(tick=replay.state['tick'],measured_force=prev_packet['measured_force'],valid=True,
                            delta=-prev_packet['gap'],delta_dot=prev_packet['delta_dot'],slip=prev_packet['material_slip']),prev_applied)
                    for key in ['beta','mu','delta_c','rho','ramp_age','blend_age']:
                        updateerr('estimator',float(a[key][i])-replay.state[key])
                    assert a['state_tick'][i]==replay.state['tick'] and a['entry_count'][i]==replay.state['entry'] and a['exit_count'][i]==replay.state['exit']
                    assert a['Fref'][i]==replay.reference()
                    prev_applied=dict(Fn_hat=float(a['Fn_hat'][i]),psi=float(a['psi'][i]))
                    if firstconfirmed is None and a['contact'][i]:firstconfirmed=now
                if firstfull is None and a['Fref'][i]>=10-1e-10:firstfull=now
            else:
                held_bad+=int(not np.array_equal(a['actual_tau'][i],prev_tau))
                for key in ['raw_tau','tau_task','tau_ori','tau_post','tau_bias','qd','force_command_world']:
                    held_aux_bad+=int(not np.array_equal(a[key][i],prev_row[key]))
            prev_tau=a['actual_tau'][i].copy()
            prev_packet={key:a[key][i].copy() for key in ['Fn_measured','measured_force','normal','gap','delta_dot','material_slip']}
            prev_row={key:a[key][i].copy() for key in ['raw_tau','tau_task','tau_ori','tau_post','tau_bias','qd','force_command_world']}
            for N,tm in [(a['Fn_true'][i],now),(a['Fn_true_end'][i],end)]:
                if N>peak[0]:peak=(float(N),tm)
            over=max(a['Fn_true'][i],a['Fn_true_end'][i])>15;over_n+=int(over);over_start_n+=int(a['Fn_true'][i]>15)
            if over and overopen is None:overopen=now
            if not over and overopen is not None:overevents.append([overopen,now]);overopen=None
            ct=bool(contact[i])
            if ct and not lastcontact:entries.append(now);segment+=1
            if lastcontact and not ct:exits.append(now)
            lastcontact=ct
            if both[i]:
                angle+=float(da[i])
                if firstlap is None and angle>=2*math.pi:firstlap=end
            if ct and abs(a['Fn_true'][i]-10)<=.5:
                if band is None:band=dict(start_s=now,first_tick=k,confirmation_END_s=None)
                if k-band['first_tick']+1==500:band['confirmation_END_s']=end
            elif band is not None:bands.append(dict(**band,end_s=now));band=None
            fd=float(a['Fref'][i])
            if lastfd is not None and fd!=lastfd:fdchanges.append(dict(time_s=now,old_N=lastfd,new_N=fd))
            lastfd=fd
            if k%100==0 or (k<=1500 and k%2==0):
                coord=a['point'][i,:2] if ct else a['projection'][i,:2]
                rows.append([name,f'{now:.8f}',int(ct),*[f'{x:.8f}' for x in (coord-centre)*1000],f'{a["Fn_true"][i]:.8f}',f'{speed[i]:.8f}',f'{a["ori_err_deg"][i]:.8f}',f'{fd:.8f}',segment if ct else 0])
        contact_n+=int(contact.sum());loaded_n+=int(both.sum());rad.add((r[contact]-.08)*1000)
        mask=(t>=10000)&(t<60000)
        for key,v in [('Fn_N',a['Fn_true']),('Fn_error_N',a['Fn_true']-10),('FT_N',a['Fn_measured']),('FT_error_N',a['Fn_measured']-10),
                      ('vt_mm_s',speed),('vt_error_mm_s',speed-12.5),('ori_deg',a['ori_err_deg'])]:pop(key,v[mask])
        count+=n
    assert count==sm['accepted_native'] and updates==sm['DS_updates']==sm['tau_updates']
    assert held_bad==held_aux_bad==0 and clock_err<1e-8 and slew_max<1+1e-8
    assert noisehash.hexdigest()==init['noise_SHA'] and max(amax.values())<1e-8
    endtime=sm['sim_end_s'];final=json.loads((p/'FINAL.json').read_text()) if (p/'FINAL.json').exists() else None
    ep=final['endpoint'] if final else (sm.get('first_failure') or {}).get('context',{}).get('endpoint')
    if ep:
        if ep['Fn_true']>peak[0]:peak=(ep['Fn_true'],endtime)
        coord=np.array(ep['point'] if ep['contact'] else ep['projection'])[:2]
        if not rows or float(rows[-1][1])<endtime:rows.append([name,f'{endtime:.8f}',int(ep['contact']),*[f'{x:.8f}' for x in (coord-centre)*1000],f'{ep["Fn_true"]:.8f}',f'{ep["speed_m_s"]*1000:.8f}',f'{ep["ori_err_deg"]:.8f}',f'{lastfd:.8f}',segment if ep['contact'] else 0])
    if band is not None:bands.append(dict(**band,end_s=count*h))
    if overopen is not None:overevents.append([overopen,count*h])
    settled=[x for x in bands if x['confirmation_END_s'] is not None]
    stats={k:v.result() for k,v in stats.items()};complete=sm['status']=='COMPLETE' and count==60000
    result=dict(method=name,status=sm['status'],n_steps=sm['n_steps'],DS=sm['DS_updates'],tau=sm['tau_updates'],model_dt=.001,ctrl_dt=.002,
        sim_end_s=endtime,actual_sim_end_s=final['simulation_time'] if final else None,held_tau_mismatch=held_bad,held_aux_mismatch=held_aux_bad,clock_error_s=clock_err,
        first_touch_s=entries[0] if entries else None,contact_entries_s=entries,contact_exits_s=exits,reentries=max(0,len(entries)-1),loaded_fraction=contact_n/count if count else None,
        loaded_interval_duration_s=loaded_n*h,first_settled=settled[0] if settled else None,last_settled=settled[-1] if settled else None,
        force_peak_N=peak[0],force_peak_s=peak[1],over15_duration_s=over_n*h,over15_START_duration_s=over_start_n*h,over15_episodes=overevents,
        fd_3_to_10=sum(e['old_N']==3 and e['new_N']==10 for e in fdchanges),fd_10_to_3=sum(e['old_N']==10 and e['new_N']==3 for e in fdchanges),fd_changes=fdchanges if author else [],
        loaded_net_angle_deg=math.degrees(angle),circle_fraction=angle/(2*math.pi),completed_circle=firstlap is not None,first_circle_END_s=firstlap,
        loaded_radius_error_mm=rad.result(),steady_window_s=[10.,60.],steady_complete=complete,steady=stats if complete else None,
        partial_fixed_window=stats if not complete else None,slew_limited_control_updates=slew_n,amplitude_limited_control_updates=amp_n,max_control_slew_ratio=slew_max,
        estimator_commits=sm['estimator_commits'],controller_h_s=.002,first_controller_contact_s=firstconfirmed,first_full10_command_s=firstfull,
        first_failure=sm['first_failure'],noise_SHA=init['noise_SHA'],noise_dt_s=.001,rows=len(rows),audit_max=amax)
    return result,rows


def load_native(path):
    man=json.loads((path/'native/manifest.json').read_text());pieces={}
    keys=['tick','time','Fn_true','Fn_true_end','gap','gap_end','delta_dot','control_due','contact','Fref','a_n','rho','v_delta',
        'Fn_hat','Fn_inward','model_ff','preload_ff','delta_c','delta_star','beta','mu','psi','a_T','chi','gates','Fff','Fparallel',
        'v_wipe','L','point','tcp','normal','task_velocity','material_slip','measured_force','entry_count','slew','amplitude']
    for part in man['chunks']:
        p=path/part['path'];assert p.stat().st_size==part['bytes'] and sha(p)==part['sha256']
        with np.load(p,allow_pickle=False) as z:
            for key in keys:pieces.setdefault(key,[]).append(z[key])
            for key in ['preload_ff_original','drop_additive_preload']:
                if key in z:pieces.setdefault(key,[]).append(z[key])
    a={key:np.concatenate(v) for key,v in pieces.items()};assert np.array_equal(a['tick'],np.arange(len(a['tick'])))
    return a


def same_input_check(path,a):
    c=json.loads((path/'CONTROLLER_CONFIG.json').read_text());core=hz.ControlClockDS(c)
    previous=None;last=None;max_same=max_force_delta=max_preload=0.;count=0
    compare=['Fref','delta_c','delta_star','v_delta','L','Fn_hat','model_ff','a_n','a_T','chi','gates','Fff','Fparallel','v_wipe','psi','beta','mu','rho','contact']
    for i,k in enumerate(a['tick']):
        if k%2==0:
            n=a['normal'][i];P=np.eye(3)-np.outer(n,n);point=a['point'][i];xy=point[:2]-c['centre_xy_m'];r=float(np.linalg.norm(xy));er=np.r_[xy/r,0.]
            mer=P@er;mer/=np.linalg.norm(mer);az=np.cross([0.,0.,1.],er);rho=float(np.linalg.norm(a['tcp'][i]-sw.sphere_center(c)))
            measured=np.zeros(3) if previous is None else previous['measured_force']
            if previous is not None:
                core.n=previous['normal'].copy();core.commit({**previous,'tick':core.state['tick'],'valid':True},last)
            g=dict(x=a['tcp'][i],v=a['task_velocity'][i],point=point,normal=n,P=P,meridian=mer,azimuth=az,
                lift_scale=rho/(rho-c['tool_radius_expected_m']),delta=-float(a['gap'][i]),delta_dot=float(a['delta_dot'][i]),measured_force=measured)
            q=core.query(g);last=q
            for key in compare:max_same=max(max_same,float(np.max(abs(np.asarray(q[key],float)-np.asarray(a[key][i],float)))))
            max_same=max(max_same,abs(q['preload_ff']-float(a['preload_ff_original'][i])))
            expected=c['d_normal_Ns_m']*(q['v_delta']-g['delta_dot'])+q['model_ff']
            max_force_delta=max(max_force_delta,abs(expected-float(a['Fn_inward'][i])),abs((q['Fn_inward']-float(a['Fn_inward'][i]))-q['preload_ff']))
            max_preload=max(max_preload,abs(float(a['preload_ff'][i])));count+=1
        previous=dict(measured_force=a['measured_force'][i].copy(),normal=a['normal'][i].copy(),delta=-float(a['gap'][i]),
            delta_dot=float(a['delta_dot'][i]),slip=a['material_slip'][i].copy())
    assert max_same<1e-10 and max_force_delta<1e-10 and max_preload==0. and a['drop_additive_preload'].all()
    return dict(control_queries=count,all_other_query_fields_max_error=max_same,removed_term_identity_max_error_N=max_force_delta,
        additive_preload_max_abs_N=max_preload,option_enabled_all_native_rows=True,original_velocity_feedback_D_Ns_m=150.,
        reference_preload_N=2.,controller_khat_N_m=c['km_N_m'],replay='unmodified original controller on identical recorded causal history; no integration')


def events(a):
    N=len(a['tick']);force=a['Fn_true'];physical=(a['gap']<0)&(force>0);entries=np.flatnonzero(physical&~np.r_[False,physical[:-1]])
    exits=np.flatnonzero(~physical&np.r_[False,physical[:-1]]);first=int(entries[0]) if len(entries) else None
    def sample(i):
        if i is None:return None
        j=i//2*2
        return dict(t_s=i*.001,control_t_s=j*.001,Fn_true_N=float(force[i]),actual_delta_dot_mm_s=float(a['delta_dot'][i])*1000,
            vDS_num_mm_s=float(a['v_delta'][j])*1000,gap_mm=float(a['gap'][i])*1000,Fref_N=float(a['Fref'][j]),a_n=float(a['a_n'][j]),
            rho=float(a['rho'][j]),Fn_down_nominal_N=float(a['Fn_inward'][j]),preload_ff_N=float(a['preload_ff'][j]),model_ff_N=float(a['model_ff'][j]))
    peak=None;branch_max=None;rule='first native local peak with >=.05N rise in preceding5ms and >=.05N decline in following10ms; no smoothing'
    if first is not None:
        end=int(exits[exits>first][0]) if (exits>first).any() else N
        branch_max=sample(first+int(np.argmax(force[first:end])))
        for i in range(first+1,end-1):
            if force[i]>=force[i-1] and force[i]>force[i+1]:
                rise=force[i]-force[max(first,i-5):i].min();decline=force[i]-force[i+1:min(N,end+1,i+11)].min()
                if rise>=.05 and decline>=.05:peak=sample(i);break
    sustained=None;start=None
    for i,yes in enumerate(physical):
        if yes:
            if start is None:start=i
            if i-start+1==40:sustained=dict(start_s=start*.001,confirmation_END_s=(i+1)*.001);break
        else:start=None
    def first_where(mask):
        inds=np.flatnonzero(mask);return sample(int(inds[0])) if len(inds) else None
    confirmed=first_where(a['control_due']&a['contact']);full=first_where(a['control_due']&(a['Fref']>=10-1e-10))
    false_controls=a['control_due']&~a['contact'];entry_max=int(a['entry_count'][false_controls].max()) if false_controls.any() else 0
    geometric=np.flatnonzero((a['gap']>=0)&(np.arange(N)>first)) if first is not None else np.array([],int)
    outward=np.flatnonzero((a['delta_dot']<0)&(np.arange(N)>first)) if first is not None else np.array([],int)
    return dict(first_touch=sample(first),last_precontact=sample(first-1) if first is not None and first>0 else None,
        first_genuine_loading_peak=peak,first_branch_max=branch_max,first_peak_censored=peak is None,first_peak_rule=rule,
        first_outward_motion=sample(int(outward[0])) if len(outward) else None,
        first_force_unload=sample(int(exits[0])) if len(exits) else None,first_geometric_separation=sample(int(geometric[0])) if len(geometric) else None,
        physical_contact_entries_s=(entries*.001).tolist(),physical_contact_exits_s=(exits*.001).tolist(),physical_reentries=max(0,len(entries)-1),
        first40ms_sustained_physical_contact=sustained,first_confirmed_activation=confirmed,
        first_model_nonzero=first_where(a['control_due']&(a['model_ff']>1e-10)),first_full10=full,
        controller_acquisition='CONFIRMED' if confirmed else 'NOT_CONFIRMED',max_entry_count_while_unconfirmed=entry_max,
        required_entry_count=20,max_unconfirmed_entry_clock_s=entry_max*.002,entry_threshold_N=.5,
        final_Fref_N=float(a['Fref'][-1]),final_true_Fn_N=float(a['Fn_true_end'][-1]),max_reference_N=float(a['Fref'].max()),
        mean_true_Fn_10to60_N=float(force[10000:60000].mean()) if N>=60000 else None,
        beta_range_N=[float(a['beta'].min()),float(a['beta'].max())],model_ff_max_N=float(a['model_ff'].max()),
        physical_contact_fraction=float(physical.mean()),normal_option='no additive preload' if 'drop_additive_preload' in a else 'original velocity feedback plus2N preload')


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);args=ap.parse_args();args.out=args.out.resolve();args.docs=args.docs.resolve()
    source=json.loads((args.out/'SOURCE.json').read_text())
    for p,want in source['files'].items():assert sha(ROOT/p)==want
    scenario=json.loads((args.out/'SCENARIO.json').read_text());assert scenario['drop_additive_preload']
    refs=[ROOT/p for p in scenario['reference_roots']];oldnames=['revised50_D150_500_1000','revised50_D150_khat47500_500_1000']
    olddocs=['sphere_revised50_D150_v12p5_20261203','sphere_revised50_D150_khat47500_v12p5_20261203']
    allmetrics=[];all_events={};datasets={};query_checks={};refs_record=[]
    for khat,ref,oldname,olddoc in zip([38000.,47500.],refs,oldnames,olddocs):
        name=method_name(khat,True);p=args.out/name;oldpath=ref/oldname
        oldfile=ROOT/'docs'/olddoc/'METRICS.json';oldmetric=json.loads(oldfile.read_text());oldman=json.loads((oldfile.parent/'MANIFEST.json').read_text())
        for evidence in [oldfile,oldpath/'native/manifest.json']:
            pin=next(v for v in oldman['files'] if v['path']==str(evidence.relative_to(ROOT)));assert sha(evidence)==pin['sha256'] and evidence.stat().st_size==pin['bytes']
        assert json.loads((p/'INITIAL.json').read_text())==json.loads((oldpath/'INITIAL.json').read_text())
        oldc=json.loads(((oldpath/'CONTROLLER_CONFIG.json') if khat==47500 else (oldpath/'CONFIG.json')).read_text());newc=json.loads((p/'CONTROLLER_CONFIG.json').read_text())
        assert set(oldc)==set(newc) and {k for k in newc if newc[k]!=oldc[k]}=={'method'}
        result,_=one_condition(args.out,name,khat=khat,drop=True);a=load_native(p);oldarray=load_native(oldpath)
        query_checks[name]=same_input_check(p,a);event=events(a);oldevent=events(oldarray)
        for group,data,ev in [('old',oldarray,oldevent),('new',a,event)]:
            key=f'{group}_khat{int(khat)}';datasets[key]=data;all_events[key]=ev
        result.update(controller_khat_N_m=khat,drop_additive_preload=True,target_speed_mm_s=12.5,d_normal_Ns_m=150.,d_tangent_Ns_m=150.,source_commit=source['commit'],run_path=str(p),events=event)
        if result['steady']:
            for key,x in result['steady'].items():x['std']=math.sqrt(max(0.,x['RMS']**2-x['mean']**2))
        result['task_outcome']='FULL10_REFERENCE_REACHED' if event['first_full10'] else 'NO_CONFIRMED_ACQUISITION_NO10N_RAMP'
        result['first_touch_actual_delta_dot_mm_s']=event['first_touch']['actual_delta_dot_mm_s'] if event['first_touch'] else None
        result['first_touch_vDS_num_mm_s']=event['first_touch']['vDS_num_mm_s'] if event['first_touch'] else None
        result['first_loading_peak_N']=event['first_genuine_loading_peak']['Fn_true_N'] if event['first_genuine_loading_peak'] else None
        result['first_loading_peak_s']=event['first_genuine_loading_peak']['t_s'] if event['first_genuine_loading_peak'] else None
        oldmetric.update(controller_khat_N_m=khat,drop_additive_preload=False,events=oldevent)
        allmetrics.extend([oldmetric,result]);refs_record.append(dict(old_method=oldname,path=str(oldpath),metrics_sha256=sha(oldfile),native_manifest_sha256=sha(oldpath/'native/manifest.json'),new_physics=False))
        (args.docs/(name+'_METRICS.json')).write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        keys=['method','controller_khat_N_m','drop_additive_preload','d_normal_Ns_m','d_tangent_Ns_m','status','task_outcome','n_steps','DS','tau','model_dt','ctrl_dt','sim_end_s','held_tau_mismatch','target_speed_mm_s','first_touch_s','first_touch_actual_delta_dot_mm_s','first_touch_vDS_num_mm_s','first_loading_peak_N','first_loading_peak_s','first_full10_command_s','contact_exits_s','reentries','force_peak_N','force_peak_s','over15_duration_s','steady','partial_fixed_window','loaded_radius_error_mm','loaded_net_angle_deg','completed_circle','first_circle_END_s','slew_limited_control_updates','amplitude_limited_control_updates','max_control_slew_ratio','first_failure','source_commit','run_path']
        print('NPLOAD_ROW '+json.dumps({k:result[k] for k in keys},separators=(',',':'),allow_nan=False),flush=True)
    for file,value in [('PAIRED_METRICS.json',allmetrics),('PAIRED_EVENTS.json',all_events),('SAME_INPUT_CHECKS.json',query_checks),('INHERITED_REFERENCES.json',refs_record)]:
        (args.docs/file).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    columns=['Fn_true_N','actual_delta_dot_mm_s','vDS_num_mm_s','F_ref_N','a_n','model_ff_N','Fn_10ms_bin_min_N','Fn_10ms_bin_max_N']
    trace=dict(schema='NPLOAD_NATIVE_TRACE_V1',round_decimals=3,relative_columns=columns,absolute_columns=['Fn_true_N','F_ref_N'],relative_dt_s=.01,absolute_dt_s=.05,relative_window_s=[-.1,.5],absolute_window_s=[0,6],no_interpolation=True,peak_definition=scenario['first_peak_definition'],cases={})
    for key,a in datasets.items():
        event=all_events[key];N=len(a['tick']);absidx=np.arange(0,min(N-1,6000)+1,50)
        item=dict(events=event,absolute_t_s=np.round(absidx*.001,3).tolist(),absolute_values=[[round(float(a['Fn_true'][i]),3),round(float(a['Fref'][i]),3)] for i in absidx])
        if event['first_touch']:
            touch=round(event['first_touch']['t_s']*1000);offset=np.arange(-100,501,10);ids=touch+offset;valid=(ids>=0)&(ids<N);ids=ids[valid];item['relative_t_s']=np.round(offset[valid]*.001,3).tolist();item['relative_absolute_t_s']=np.round(ids*.001,3).tolist();values=[]
            for i in ids:
                j=i//2*2;end=min(i+10,N);v=[a['Fn_true'][i],a['delta_dot'][i]*1000,a['v_delta'][j]*1000,a['Fref'][j],a['a_n'][j],a['model_ff'][j],a['Fn_true'][i:end].min(),a['Fn_true'][i:end].max()]
                values.append([round(float(x),3) for x in v])
            item['relative_values']=values
        else:item['relative_status']='NO_PHYSICAL_TOUCH'
        trace['cases'][key]=item
    raw=json.dumps(trace,separators=(',',':'),allow_nan=False).encode();compressed=gzip.compress(raw,compresslevel=9,mtime=0)
    (args.docs/'NPLOAD_TRACE.json.gz').write_bytes(compressed);encoded=base64.b64encode(compressed).decode();parts=[encoded[i:i+3500] for i in range(0,len(encoded),3500)]
    meta=dict(compressed_bytes=len(compressed),compressed_sha256=hashlib.sha256(compressed).hexdigest(),JSON_bytes=len(raw),JSON_sha256=hashlib.sha256(raw).hexdigest(),parts=len(parts),part_max_chars=3500,case_order=list(datasets),relative_rows={k:len(v.get('relative_values',[])) for k,v in trace['cases'].items()},absolute_rows={k:len(v['absolute_values']) for k,v in trace['cases'].items()})
    (args.docs/'TRACE_META.json').write_text(json.dumps(meta,indent=2)+'\n')
    print('NPLOAD_EVENTS '+json.dumps(all_events,separators=(',',':'),allow_nan=False),flush=True)
    print('NPLOAD_TRACE '+json.dumps(meta,separators=(',',':')),flush=True)


if __name__=='__main__':main()
