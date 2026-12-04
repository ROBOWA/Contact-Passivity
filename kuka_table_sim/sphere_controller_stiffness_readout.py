"""Closed native analysis with controller replay separated from physical KV."""
from __future__ import annotations
import argparse,copy,hashlib,json,math,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from .sphere_force_readout import Stats
from .sphere_speed_readout import native_speed_binding
from .sphere_controller_stiffness import ROOT,METHOD,Model47500,KHAT


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def one_model_separated(out,name):
    p=out/name;c=json.loads((p/'CONFIG.json').read_text());sm=json.loads((p/'summary.json').read_text());init=json.loads((p/'INITIAL.json').read_text())
    man=json.loads((p/'native/manifest.json').read_text());h=.001;dt=.002;author=name.startswith('amanhoud')
    centre=np.array(c['centre_xy_m']);rates=np.array(c['slew_Nm_s'])
    limits=np.array([max(abs(float(x)) for x in n.attrib['ctrlrange'].split()) for n in ET.parse(ROOT/'assets/iiwa14_torque.xml').findall('.//actuator/motor')])
    prev_tau=np.array(init['initial_torque_reference']);prev_packet=None;prev_applied=None;window=[];energy=60.
    replay=None if author else Model47500(c);count=0;updates=0;held_bad=0;held_aux_bad=0;clock_err=0.;slew_max=0.;slew_n=0;amp_n=0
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
                      ('vt_mm_s',speed),('vt_error_mm_s',speed-10),('ori_deg',a['ori_err_deg'])]:pop(key,v[mask])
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


def with_std(stats):
    return {**stats,'std':math.sqrt(max(0.,stats['RMS']**2-stats['mean']**2))} if stats['n'] else stats


def effective_gains(out):
    p=out/METHOD;c=json.loads((p/'CONFIG.json').read_text());man=json.loads((p/'native/manifest.json').read_text())
    normal_gain=Stats();tangent_gain=Stats();FF=Stats();FFsteady=Stats();aT=Stats();chi=Stats()
    count=enabled=steady_count=steady_enabled=reverse=0;reverse_max=0.;tangent_dot=0.;nerr=terr=werr=0.
    tau_max=np.zeros(7);minimum={k:float('inf') for k in ['speed_margin','joint_margin','workspace_margin']}
    limits=np.array([max(abs(float(v)) for v in el.attrib['ctrlrange'].split()) for el in ET.parse(ROOT/'assets/iiwa14_torque.xml').findall('.//actuator/motor')])
    for part in man['chunks']:
        with np.load(p/part['path'],allow_pickle=False) as a:
            mask=a['control_due'];tick=a['tick'][mask];n=a['normal'][mask];v=a['task_velocity'][mask]
            vt=v-n*np.sum(n*v,axis=1)[:,None];q=a['Fparallel'][mask]-a['Fff'][mask]
            tangent_error=a['psi'][mask,None]*a['v_wipe'][mask]-vt
            nvelocity=a['v_delta'][mask]-a['delta_dot'][mask]
            nforce=a['Fn_inward'][mask]-a['preload_ff'][mask]-a['model_ff'][mask]
            nerr=max(nerr,float(np.max(abs(nforce-c['d_normal_Ns_m']*nvelocity))))
            terr=max(terr,float(np.max(abs(q-c['d_tangent_Ns_m']*tangent_error))))
            normal_gain.add(nforce[abs(nvelocity)>1e-9]/nvelocity[abs(nvelocity)>1e-9])
            denom=np.sum(tangent_error*tangent_error,axis=1);valid=denom>1e-16
            tangent_gain.add(np.sum(q[valid]*tangent_error[valid],axis=1)/denom[valid])
            expected=a['Fparallel'][mask]-a['Fn_inward'][mask,None]*n
            werr=max(werr,float(np.max(abs(expected-a['force_command_world'][mask]))))
            ff=a['Fff'][mask];norm=np.linalg.norm(ff,axis=1);FF.add(norm);count+=len(tick);enabled+=int((norm>1e-12).sum())
            steady=(tick>=10000)&(tick<60000);FFsteady.add(norm[steady]);steady_count+=int(steady.sum());steady_enabled+=int((norm[steady]>1e-12).sum())
            aT.add(a['a_T'][mask][steady]);chi.add(a['chi'][mask][steady])
            ell=a['v_wipe'][mask]/np.linalg.norm(a['v_wipe'][mask],axis=1)[:,None]
            backwards=np.sum(ell*vt,axis=1)<=0;reverse+=int(backwards.sum())
            if backwards.any():reverse_max=max(reverse_max,float(norm[backwards].max()))
            tangent_dot=max(tangent_dot,float(np.max(abs(np.sum(n*ff,axis=1)))))
            tau_max=np.maximum(tau_max,np.max(abs(a['actual_tau']),axis=0))
            for key in minimum:minimum[key]=min(minimum[key],float(a[key].min()))
    assert max(nerr,terr,werr)<1e-10 and reverse_max<1e-12
    n=normal_gain.result();t=tangent_gain.result()
    assert abs(n['min']-150)<1e-5 and abs(n['max']-150)<1e-5
    assert abs(t['min']-150)<1e-5 and abs(t['max']-150)<1e-5
    return dict(configured_D_normal_Ns_m=c['d_normal_Ns_m'],configured_D_tangent_Ns_m=c['d_tangent_Ns_m'],
        recovered_D_normal_Ns_m=n,recovered_D_tangent_Ns_m=t,normal_command_reconstruction_max_error_N=nerr,
        tangent_command_reconstruction_max_error_N=terr,total_wrench_reconstruction_max_error_N=werr,
        velocity_error_exclusion='normal abs(error)>1e-9 m/s; tangent squared error>1e-16 (m/s)^2 for division only',
        radial_gain_s=c['radial_gain_s'],penetration_gain_s=c['penetration_gain_s'],
        executed_branch='unchanged sphere_common_hz.run_case non-author: held Fparallel/Fn_inward from ControlClockDS.query',
        source_functions=['sphere_common_hz.py:73','sphere_common_hz.py:77','sphere_wiping.py:134','sphere_wiping.py:143'],
        FF_gain=.5,FF_norm_all_N=FF.result(),FF_norm_steady_N=FFsteady.result(),FF_enabled_fraction_all=enabled/count,
        FF_enabled_fraction_steady=steady_enabled/steady_count if steady_count else None,a_T_steady=aT.result(),chi_steady=chi.result(),
        nonpositive_along_ell_control_updates=reverse,nonpositive_max_FF_N=reverse_max,max_FF_dot_n_at_control_N=tangent_dot,
        actual_max_abs_tau_Nm_by_joint=tau_max.tolist(),actuator_limits_Nm_by_joint=limits.tolist(),
        max_actuator_amplitude_ratio=float((tau_max/limits).max()),minimum_physical_margins=minimum,
        FF_values='requested TCP tangent force before shared total joint limits, not separately identified post-limit endpoint force')


def model_diagnostics(path,controller_config):
    c=controller_config;k=c['km_N_m'];cm=c['cm_Ns_m'];man=json.loads((path/'native/manifest.json').read_text())
    stats={name:Stats() for name in ['delta_mm','delta_dot_mm_s','delta_c_mm','delta_star_mm','beta_N','delta_c_minus_actual_mm','Fn_hat_minus_true_at_control_N']}
    beta_sat=0;native=0;control=0;target_sat=0;model_clip=0;normal_speed_sat=0;depth_rate_sat=0;previous_dc=None
    max_L=max_hat=max_target=max_plant=0.;recovered_k=Stats()
    for part in man['chunks']:
        with np.load(path/part['path'],allow_pickle=False) as a:
            tick=a['tick'];steady=(tick>=10000)&(tick<60000);due=a['control_due'];selected=steady&due
            delta=-a['gap'];dd=a['delta_dot'];beta=a['beta'];L=k*np.maximum(delta[due],0)+cm*dd[due]+beta[due]
            max_L=max(max_L,float(np.max(abs(L-a['L'][due]))));max_hat=max(max_hat,float(np.max(abs(np.clip(L,0,c['model_Fmax_N'])-a['Fn_hat'][due]))))
            rawstar=np.where(a['contact'][due],(a['Fref'][due]-beta[due])/k,2/k)
            max_target=max(max_target,float(np.max(abs(np.clip(rawstar,0,c['max_target_depth_m'])-a['delta_star'][due]))))
            mask=(delta[due]>1e-8)
            recovered_k.add((a['L'][due][mask]-cm*dd[due][mask]-beta[due][mask])/delta[due][mask])
            for key,newkey,mult in [('gap','delta_mm',-1000),('delta_dot','delta_dot_mm_s',1000),('delta_c','delta_c_mm',1000),('delta_star','delta_star_mm',1000),('beta','beta_N',1)]:stats[newkey].add(a[key][steady]*mult)
            stats['delta_c_minus_actual_mm'].add((a['delta_c'][steady]-delta[steady])*1000)
            stats['Fn_hat_minus_true_at_control_N'].add(a['Fn_hat'][selected]-a['Fn_true'][selected])
            native+=int(steady.sum());control+=int(selected.sum());beta_sat+=int((abs(beta[steady])>=c['beta_bound_N']-1e-12).sum())
            allrawstar=np.where(a['contact'],(a['Fref']-beta)/k,2/k)
            target_sat+=int((((allrawstar<0)|(allrawstar>c['max_target_depth_m']))&selected).sum())
            model_clip+=int((((a['L']<0)|(a['L']>c['model_Fmax_N']))&selected).sum())
            normal_speed_sat+=int(((abs(a['v_delta'])>=c['normal_speed_in_m_s']-1e-12)&selected).sum())
            dc=a['delta_c'][due];dctick=tick[due]
            rate=np.diff(np.r_[dc[0] if previous_dc is None else previous_dc,dc])/.002;previous_dc=dc[-1]
            depth_rate_sat+=int(((abs(rate)>=c['depth_rate_in_m_s']-1e-12)&(dctick>=10000)&(dctick<60000)).sum())
            expected=np.where(delta>0,np.maximum(0,38000*delta+40*dd),0)
            max_plant=max(max_plant,float(np.max(abs(expected-a['Fn_true']))))
    assert max(max_L,max_hat,max_target,max_plant)<1e-9
    return dict(controller_khat_N_m=k,controller_c_Ns_m=cm,plant_k_N_m=38000,plant_c_Ns_m=40,
        steady_window_s=[10,60],native_n=native,control_n=control,statistics={key:with_std(value.result()) for key,value in stats.items()},
        beta_bound_N=c['beta_bound_N'],beta_saturation_fraction=beta_sat/native if native else None,
        target_depth_saturation_fraction=target_sat/control if control else None,model_prediction_clip_fraction=model_clip/control if control else None,
        normal_speed_saturation_fraction=normal_speed_sat/control if control else None,depth_target_rate_saturation_fraction=depth_rate_sat/control if control else None,
        recovered_khat_at_control_N_m=recovered_k.result(),max_prediction_L_error_N=max_L,max_clipped_prediction_error_N=max_hat,
        max_inverse_target_error_m=max_target,max_physical_KV_reconstruction_error_N=max_plant)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);a=ap.parse_args()
    a.out=a.out.resolve();a.reference=a.reference.resolve();a.docs=a.docs.resolve()
    source=json.loads((a.out/'SOURCE.json').read_text())
    for p,want in source['files'].items():assert sha(ROOT/p)==want
    assert sha(a.reference/'SOURCE.json')==source['reference_source_SHA']
    p=a.out/METHOD;oldpath=a.reference/'revised50_D150_500_1000'
    physical=json.loads((p/'CONFIG.json').read_text());oldcfg=json.loads((oldpath/'CONFIG.json').read_text());controller=json.loads((p/'CONTROLLER_CONFIG.json').read_text())
    assert set(physical)==set(oldcfg) and {key for key in physical if physical[key]!=oldcfg[key]}=={'method'}
    assert set(physical)==set(controller) and {key for key in physical if physical[key]!=controller[key]}=={'km_N_m'}
    assert physical['km_N_m']==38000. and controller['km_N_m']==47500. and physical['cm_Ns_m']==controller['cm_Ns_m']==40.
    assert json.loads((p/'INITIAL.json').read_text())==json.loads((oldpath/'INITIAL.json').read_text())
    result,_=one_model_separated(a.out,METHOD);binding=native_speed_binding(a.out,METHOD);gains=effective_gains(a.out)
    if result['steady']:
        result['steady']['vt_error_mm_s']=binding['window_vt_error_mm_s']
        for key,value in result['steady'].items():result['steady'][key]=with_std(value)
    result.update(target_speed_mm_s=12.5,d_normal_Ns_m=150.,d_tangent_Ns_m=150.,controller_khat_old_N_m=38000.,
        controller_khat_new_N_m=47500.,plant_k_N_m=38000.,controller_c_Ns_m=40.,plant_c_Ns_m=40.,source_commit=source['commit'],run_path=str(p),FF_usage=gains)
    result['loaded_radius_error_mm']['max_abs']=max(abs(result['loaded_radius_error_mm']['min']),abs(result['loaded_radius_error_mm']['max']))
    newdiag=model_diagnostics(p,controller);olddiag=model_diagnostics(oldpath,oldcfg)
    oldmetrics=ROOT/'docs/sphere_revised50_D150_v12p5_20261203/METRICS.json';old=json.loads(oldmetrics.read_text())
    prior_manifest=json.loads((oldmetrics.parent/'MANIFEST.json').read_text())
    for evidence in [oldmetrics,oldpath/'native/manifest.json']:
        pinned=next(item for item in prior_manifest['files'] if item['path']==str(evidence.relative_to(ROOT)))
        assert evidence.stat().st_size==pinned['bytes'] and sha(evidence)==pinned['sha256']
    old.update(controller_khat_old_N_m=38000.,controller_khat_new_N_m=38000.,plant_k_N_m=38000.)
    props=json.loads((p/'PHYSICS_MODEL.json').read_text());tid=props['tool_geom_id'];assert props['geom_contype'][tid]==props['geom_conaffinity'][tid]==0
    for f,want in props['old_XML_SHA'].items():assert sha(ROOT/f)==want
    names=props['geom_names'];selected={}
    for name in ['tool_tip','tabletop']:
        idx=names.index(name);selected[name]={key:props[key][idx] for key in ['geom_solref','geom_solimp','geom_friction','geom_contype','geom_conaffinity']}
    isolation=dict(controller_diff={key:dict(old=oldcfg[key],new=controller[key]) for key in controller if controller[key]!=oldcfg[key]},
        physical_config_diff=['method'],full_physical_initial_equal=True,plant_k_N_m=38000,plant_c_Ns_m=40,plant_mu=physical['mu_plant'],
        XML_pins_exact=props['old_XML_SHA'],compiled_new_selected_geoms=selected,old_compiled_geoms='not archived; same pinned XML/runtime, physical settings and dependency versions are verified',
        tool_collision_disabled=True,contact_kind='explicit tool-only local KV; not MuJoCo solref equivalent stiffness',
        new_initial_delta_c_mm=json.loads((p/'INITIAL_CONTROLLER.json').read_text())['delta_c']*1000,old_initial_delta_c_mm=2/38000*1000,
        model_readpoints='MODEL_READPOINTS.json; all original controller routines read the private cfg km_N_m47500')
    for file,value in [('METRICS.json',result),('OLD_VS_NEW.json',[old,result]),('MODEL_DIAGNOSTICS.json',dict(old=olddiag,new=newdiag)),
        ('MODEL_ISOLATION.json',isolation),('GAIN_BINDING.json',gains),('SPEED_BINDING.json',binding)]:
        (a.docs/file).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    keys=['method','controller_khat_old_N_m','controller_khat_new_N_m','plant_k_N_m','controller_c_Ns_m','d_normal_Ns_m','d_tangent_Ns_m',
        'status','n_steps','DS','tau','model_dt','ctrl_dt','sim_end_s','held_tau_mismatch','held_aux_mismatch','target_speed_mm_s','steady','partial_fixed_window',
        'loaded_radius_error_mm','loaded_net_angle_deg','completed_circle','first_circle_END_s','first_touch_s','contact_entries_s','contact_exits_s','reentries',
        'force_peak_N','force_peak_s','over15_duration_s','slew_limited_control_updates','amplitude_limited_control_updates','max_control_slew_ratio','first_failure','source_commit','run_path']
    row={key:result[key] for key in keys};row['FF_usage']={key:gains[key] for key in ['FF_norm_steady_N','FF_enabled_fraction_steady','max_FF_dot_n_at_control_N','max_actuator_amplitude_ratio']}
    print('STIFFROW '+json.dumps(row,separators=(',',':'),allow_nan=False),flush=True)
    print('MODEL_DIAGNOSTICS '+json.dumps(dict(old=olddiag,new=newdiag),separators=(',',':'),allow_nan=False),flush=True)
    print('MODEL_ISOLATION '+json.dumps(isolation,separators=(',',':'),allow_nan=False),flush=True)


if __name__=='__main__':main()
