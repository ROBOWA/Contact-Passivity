"""Streaming closed-native sphere evidence, plus bounded static FK (no steps)."""
from __future__ import annotations
import argparse,csv,hashlib,json,math,zlib
from pathlib import Path
import numpy as np
import mujoco
from . import sphere_wiping as sw
from .ik import orientation_error,rotmat_from_quat
rt=sw.rt


class Stats:
    def __init__(self):self.n=0;self.s=0.;self.ss=0.;self.lo=math.inf;self.hi=-math.inf
    def add(self,x):
        x=np.asarray(x).reshape(-1)
        if not len(x):return
        self.n+=len(x);self.s+=float(x.sum());self.ss+=float(x@x);self.lo=min(self.lo,float(x.min()));self.hi=max(self.hi,float(x.max()))
    def value(self):
        return None if not self.n else dict(n=self.n,mean=self.s/self.n,RMS=math.sqrt(self.ss/self.n),min=self.lo,max=self.hi)


def Sv(z):
    z=np.clip(z,0,1);return z*z*z*(10+z*(-15+6*z))


def analyse_case(root,p,docs,common):
    source=json.loads((root/'SOURCE.json').read_text())
    c=json.loads((p/'CONFIG.json').read_text());summary=json.loads((p/'summary.json').read_text());author=p.name=='amanhoud_200_500'
    man=json.loads((p/'native/manifest.json').read_text());h=c['native_dt_s'];centre=np.array(c['centre_xy_m']);S=sw.sphere_center(c)
    stats={};get=lambda key:stats.setdefault(key,Stats())
    count=0;loaded_n=0;loaded_interval_n=0;entries=0;exits=0;last_contact=False;first_touch=None;first_touch_END=None;entry_times=[];exit_times=[]
    angle=0.;signed_arc=0.;path_length=0.;first_lap=None;negative_angle=0.;reverse_intervals=0
    peak=-math.inf;peak_time=None;peak_source=None;settle=None;band_run=0
    amp=0;slew=0;maxratio=0.;qd_changes=0;previous_qd=None;full_ref=None;first_loaded_mode=None;beta_updates=0;mu_updates=0
    outer_count=0;inner_count=0;tank_min=60. if author else None;tank_interventions=0;ups=[];downs=[];last_fref=None
    prev_measured=np.zeros(3);prev_fn=0.;previous_actual=None;window=[];energy=60.;mode_dwell={}
    maximums={k:0. for k in ['surface_point_m','normal_norm','point_radius_m','KV_N','friction_N','FT_projection_N','FT_noise_N','velocity_lift_m_s','normal_velocity_m_s','torque_sum_Nm','FK_position_m','FK_axis','FK_torque_Nm','FK_normal_m','SLERP_quaternion','normal_alignment','actual_orientation_deg','new_normal_law_N','new_parallel_law_N','new_FF_N','beta_update_N','mu_update','outer_force_mean_N']}
    def err(key,value):maximums[key]=max(maximums[key],float(np.max(abs(value))))
    # One audit model, only static forward evaluations at the CSV0.1s samples.
    m,d,arm,home=sw.fresh_robot(c);plant=sw.SpherePlant(m,c);fk_samples=0
    trace=[];lastrow=None;last_endpoint=None;raw_index=[]
    for part in man['chunks']:
        f=p/part['path'];assert f.stat().st_size==part['bytes'] and rt.sha(f)==part['sha256']
        with np.load(f,allow_pickle=False) as z:a={key:z[key] for key in z.files}
        ticks=a['tick'];n=len(ticks);assert np.array_equal(ticks,np.arange(count,count+n));assert np.array_equal(a['time'],ticks*h)
        assert np.array_equal(a['available_time'],(ticks+1)*h)
        assert np.isfinite(np.concatenate([v.reshape(n,-1) for v in a.values()],axis=1)).all()
        raw_index.append(dict(path=str(f),bytes=part['bytes'],sha256=part['sha256'],rows=n))
        normal=a['normal'];point=a['point'];tcp=a['tcp'];shift=tcp-S;rho=np.linalg.norm(shift,axis=1)
        measured_angle=np.degrees(np.arctan2(np.linalg.norm(np.cross(a['tool_axis'],-normal),axis=1),np.sum(a['tool_axis']*(-normal),axis=1)))
        err('actual_orientation_deg',a['ori_err_deg']-measured_angle);assert maximums['actual_orientation_deg']<1e-10
        expected_n=shift/rho[:,None];err('normal_norm',np.linalg.norm(normal,axis=1)-1)
        err('surface_point_m',a['projection']-(S+c['sphere_radius_m']*normal));err('point_radius_m',point-(tcp-.009*normal));err('FK_normal_m',normal-expected_n)
        gap=rho-1.-.009;assert np.max(abs(gap-a['gap']))<1e-13
        phi_xy=point[:,:2]-centre;r=np.linalg.norm(phi_xy,axis=1);er=np.column_stack([phi_xy/r[:,None],np.zeros(n)])
        az=np.cross([0.,0.,1.],er);mer=er-normal*np.sum(normal*er,axis=1)[:,None];mer/=np.linalg.norm(mer,axis=1)[:,None]
        vv=a['task_velocity'];vn=np.sum(vv*normal,axis=1);vt=vv-normal*vn[:,None]
        bscale=1-.009/rho;vp=normal*vn[:,None]+bscale[:,None]*vt
        err('velocity_lift_m_s',a['contact_velocity']-vp);err('normal_velocity_m_s',a['delta_dot']+vn)
        delta=-gap;N=np.where(delta>0,np.maximum(0,c['km_N_m']*delta+c['cm_Ns_m']*a['delta_dot']),0)
        err('KV_N',N-a['Fn_true']);assert maximums['KV_N']<1e-8
        slip=a['material_slip'];slipT=slip-normal*np.sum(slip*normal,axis=1)[:,None];slipspeed=np.linalg.norm(slipT,axis=1)
        friction=-c['mu_plant']*N[:,None]*np.tanh(slipspeed/c['slip_regularization_m_s'])[:,None]*np.divide(slipT,slipspeed[:,None],out=np.zeros_like(slipT),where=slipspeed[:,None]>0)
        err('friction_N',a['plant_force']-(N[:,None]*normal+friction));assert maximums['friction_N']<1e-8
        err('FT_projection_N',a['Fn_measured']-np.sum(a['measured_force']*normal,axis=1));err('FT_noise_N',a['measured_force']-a['corrected_ft']-a['noise'])
        expected_input=np.vstack([prev_measured,a['measured_force'][:-1]]);assert np.array_equal(expected_input,a['query_input_measured_force'])
        err('torque_sum_Nm',a['raw_tau']-(a['tau_bias']+a['tau_task']+a['tau_ori']+a['tau_post']))
        previous=np.vstack([a['tau_bias'][0] if previous_actual is None else previous_actual,a['actual_tau'][:-1]])
        desired=np.clip(a['raw_tau'],-arm.torque_limit,arm.torque_limit)
        expected=np.clip(desired,previous-np.array(c['slew_Nm_s'])*h,previous+np.array(c['slew_Nm_s'])*h)
        assert np.array_equal(expected,a['actual_tau']) and np.array_equal(a['command_tau'],a['actual_tau'])
        assert a['slew_ratio'].max()<1+1e-8
        step=8 if author else 1;outerstep=20 if author else 1
        assert np.array_equal(a['inner_tick'],ticks//step*step) and np.array_equal(a['outer_tick'],ticks//outerstep*outerstep)
        assert np.array_equal(a['used_outer'],(ticks//step*step)//outerstep*outerstep)
        ii=a['inner_tick']-count;oo=a['used_outer']-count;assert ii.min()>=0 and oo.min()>=0
        assert np.array_equal(a['raw_tau'],a['raw_tau'][ii])
        if author:
            assert np.max(abs(a['force_command_world']-150*(a['vd'][oo]-vv[ii])))<1e-12
            for i in np.flatnonzero(ticks%20==0):
                k=int(ticks[i]);outer_count+=1
                if k:window=(window+[prev_fn if i==0 else float(a['Fn_measured'][i-1])])[-10:]
                mu=float(np.mean(window)) if len(window)==10 else 0.;err('outer_force_mean_N',a['muF'][i]-mu)
                fd=0. if max(gap[i],0)>.05 else 3. if mu<3 else 10.
                assert a['Fref'][i]==fd and a['window_n'][i]==len(window) and a['sensor_tick'][i]==(k-1 if k else -1)
                # Physical TCP power after the declared contact-coordinate lift.
                direction=-(r[i]-.08)*mer[i]+r[i]*math.pi*az[i];direction/=np.linalg.norm(direction)
                theta=math.pi/2 if fd==10 else (1-math.tanh(10*max(gap[i],0)))*math.pi/2
                fp=.01*(math.sin(theta)*direction-math.cos(theta)*normal[i])
                ftcp=normal[i]*(normal[i]@fp)+(rho[i]/(rho[i]-.009))*(fp-normal[i]*(normal[i]@fp))
                assert np.max(abs(fp-a['f_contact'][i]))<1e-14 and np.max(abs(ftcp-a['f_tcp'][i]))<1e-14
                fn=-fd/150*normal[i];pr=150*(vv[i]@ftcp);pn=150*(vv[i]@fn);pd=150*(vv[i]@vv[i])
                alpha=1. if energy<54 else .5*(1+math.cos(math.pi*(energy-54)/6)) if energy<=60 else 0.
                post=float(np.clip(energy+.005*(alpha*pd-pr-pn),0,60))
                assert abs(a['tank_pre'][i]-energy)<1e-10 and abs(a['tank_post'][i]-post)<1e-10
                assert energy>6.;energy=post;tank_min=min(tank_min,energy)
                tank_interventions+=int(a['beta_r'][i]!=1 or a['beta_n'][i]!=1)
            assert tank_interventions==0
        else:
            outer_count+=n;assert np.array_equal(a['force_command_world'],a['Fparallel']-a['Fn_inward'][:,None]*normal)
            L=c['km_N_m']*np.maximum(delta,0)+c['cm_Ns_m']*a['delta_dot']+a['beta']
            assert np.max(abs(a['L']-L))<1e-8 and np.max(abs(a['Fn_hat']-np.clip(L,0,15)))<1e-8
            an=a['rho']*Sv(np.maximum(delta,0)/c['blend_depth_m']);psi=np.sin(np.pi/2*(1-np.tanh(np.maximum(gap,0)/c['approach_La_m'])))
            vd=np.clip(c['penetration_gain_s']*(a['delta_c']-delta),-c['normal_speed_out_m_s'],c['normal_speed_in_m_s'])
            inward=400*(vd-a['delta_dot'])+(1-an)*psi*2+an*a['Fn_hat'];err('new_normal_law_N',a['Fn_inward']-inward)
            assert np.max(abs(a['model_ff'][gap>=0]))==0. if np.any(gap>=0) else True
            wipe=(rho/(rho-.009))[:,None]*(.01*az-6*(r-.08)[:,None]*mer)
            ell=wipe/np.linalg.norm(wipe,axis=1)[:,None];fprev=a['query_input_measured_force'];fnprev=np.sum(fprev*normal,axis=1)
            speed=np.linalg.norm(vt,axis=1);chi=Sv(np.divide(np.sum(ell*vt,axis=1),speed,out=np.zeros(n),where=speed>0))
            gates=np.column_stack([Sv(np.maximum(delta,0)/c['blend_depth_m']),Sv((fnprev-5)/3),1-Sv((fnprev-13)/2),Sv(speed/.002),1-Sv((speed-.04)/.04),1-Sv((abs(r-.08)-.005)/.02)])
            resistance=np.maximum(-np.sum(ell*(fprev-normal*fnprev[:,None]),axis=1),0)
            ff=(.5*a['rho']*np.prod(gates,axis=1)*chi*resistance)[:,None]*ell;err('new_FF_N',a['Fff']-ff)
            err('new_parallel_law_N',a['Fparallel']-(400*(psi[:,None]*wipe-vt)+ff))
            assert maximums['new_FF_N']<1e-8 and maximums['new_normal_law_N']<1e-8
            # Exact causal post-update bias, using this START's completed wrist measurement.
            postcontact=np.where(a['transition'],~a['contact'],a['contact']);validbeta=postcontact&(delta>0)&(a['Fn_measured']>=c['beta_min_force_N'])
            assert np.array_equal(validbeta,a['u_beta'])
            bp=np.clip(a['beta']+np.where(validbeta,-math.expm1(-h/c['beta_tau_s'])*np.clip(a['Fn_measured']-L,-c['beta_innovation_N'],c['beta_innovation_N']),0),-c['beta_bound_N'],c['beta_bound_N'])
            err('beta_update_N',a['beta_post']-bp);assert maximums['beta_update_N']<1e-8
            fn=a['Fn_measured'];ft=a['measured_force']-normal*fn[:,None]
            obs=np.divide(-np.sum(ft*slipT,axis=1),fn*slipspeed,out=np.zeros(n),where=(fn*slipspeed)!=0)
            validmu=postcontact&(delta>0)&(fn>=5)&(slipspeed>=.003)&(slipspeed<=.08)&(obs>=0)
            assert np.array_equal(validmu,a['u_mu'])
            inc=-math.expm1(-h/.12)*(np.clip(obs,.02,1.2)-a['mu'])
            mp=np.clip(a['mu']+np.where(validmu,np.clip(inc,-4*h,4*h),0),.02,1.2)
            err('mu_update',a['mu_post']-mp);assert maximums['mu_update']<1e-8
            beta_updates+=int(a['u_beta'].sum());mu_updates+=int(a['u_mu'].sum())
        inner_count+=int((ticks%step==0).sum())
        # Bounded independent static FK/torque reconstruction at exact0.1s samples.
        for i in np.flatnonzero(ticks%400==0):
            d.qpos[:]=a['q'][i];d.qvel[:]=a['v'][i];mujoco.mj_forward(m,d);gf=plant.geometry(d);fk_samples+=1
            err('FK_position_m',gf['point']-point[i]);err('FK_axis',gf['rotation'][:,2]-a['tool_axis'][i])
            expected_o=sw.orientation_reference(gf['rotation'],gf['normal'],gf['gap'],c)
            err('SLERP_quaternion',a['qd'][i]-expected_o['qd']);err('normal_alignment',rotmat_from_quat(a['qn'][i])[:,2]+gf['normal'])
            Fc=a['force_command_world'][i];parallel=gf['P']@Fc if author else a['Fparallel'][i];inward=-gf['normal']@Fc if author else a['Fn_inward'][i]
            tau,parts=sw.torque(m,d,gf,parallel,inward,a['qd'][i],c,home);err('FK_torque_Nm',tau-a['raw_tau'][i])
            assert maximums['FK_torque_Nm']<1e-7 and maximums['FK_position_m']<1e-12 and maximums['SLERP_quaternion']<1e-12 and maximums['normal_alignment']<1e-12
        loaded=(a['gap']<0)&(a['Fn_true']>0);loaded_n+=int(loaded.sum())
        joined=np.r_[last_contact,loaded];entries+=int(((~joined[:-1])&joined[1:]).sum());exits+=int((joined[:-1]&~joined[1:]).sum());last_contact=bool(loaded[-1])
        entry_times.extend(a['time'][np.flatnonzero((~joined[:-1])&joined[1:])].tolist());exit_times.extend(a['time'][np.flatnonzero(joined[:-1]&~joined[1:])].tolist())
        if first_touch is None and loaded.any():first_touch=float(a['time'][np.flatnonzero(loaded)[0]])
        endloaded=(a['gap_end']<0)&(a['Fn_true_end']>0)
        if first_touch_END is None and endloaded.any():first_touch_END=float(a['available_time'][np.flatnonzero(endloaded)[0]])
        da,mask=sw.loaded_increments(point,a['point_end'],a['gap'],a['gap_end'],a['Fn_true'],a['Fn_true_end'],centre)
        cumulative=angle+np.cumsum(da)
        if first_lap is None and np.any(cumulative>=2*math.pi):first_lap=float(a['available_time'][np.flatnonzero(cumulative>=2*math.pi)[0]])
        angle=float(cumulative[-1]);negative_angle+=float(da[da<0].sum());reverse_intervals+=int((da<0).sum());loaded_interval_n+=int(mask.sum())
        rend=np.linalg.norm(a['point_end'][:,:2]-centre,axis=1);signed_arc+=float((.5*(r+rend)*da).sum());path_length+=float(np.linalg.norm(a['point_end']-point,axis=1)[mask].sum())
        speed_circle=np.sum(a['contact_velocity']*az,axis=1)*1000;material_speed=np.sum(a['material_slip']*az,axis=1)*1000
        for label,selection in [('all',np.ones(n,dtype=bool)),('air',~loaded),('loaded',loaded),('steady',(a['time']>=10)&(a['time']<60)),('plane_window',(a['time']>=20)&(a['time']<24))]:
            get(label+'_ori_deg').add(a['ori_err_deg'][selection]);get(label+'_force_N').add(a['Fn_true'][selection]);get(label+'_force_error_N').add((a['Fn_true']-10)[selection])
            get(label+'_FT_error_N').add((a['Fn_measured']-10)[selection]);get(label+'_FT_N').add(a['Fn_measured'][selection]);get(label+'_speed_mm_s').add(speed_circle[selection])
            get(label+'_speed_error_mm_s').add((speed_circle-10)[selection]);get(label+'_radius_error_mm').add(((r-.08)*1000)[selection]);get(label+'_tilt_deg').add(a['normal_tilt_deg'][selection])
            get(label+'_material_slip_mm_s').add(material_speed[selection]);get(label+'_loaded_fraction').add(loaded[selection]);get(label+'_force_band_fraction').add((abs(a['Fn_true']-10)<=.5)[selection])
            get(label+'_tool_center_radius_mm').add(np.linalg.norm(tcp[:,:2]-centre,axis=1)[selection]*1000)
            get(label+'_contact_radius_mm').add(r[selection]*1000);get(label+'_material_point_z_m').add(point[selection,2]);get(label+'_projection_z_m').add(a['projection'][selection,2])
            if not author:
                get(label+'_model_error_N').add((a['Fn_hat']-a['Fn_true'])[selection]);get(label+'_FF_norm_N').add(np.linalg.norm(a['Fff'],axis=1)[selection])
        for force_values,times,label in [(a['Fn_true'],a['time'],'START'),(a['Fn_true_end'],a['available_time'],'END')]:
            im=int(np.argmax(force_values))
            if force_values[im]>peak:peak=float(force_values[im]);peak_time=float(times[im]);peak_source=label
        for i in range(n):
            band_run=band_run+1 if abs(a['Fn_true'][i]-10)<=.5 else 0
            if settle is None and band_run>=2000:settle=dict(start_s=float(a['time'][i]-1999*h),confirmation_END_s=float(a['available_time'][i]))
            ref=float(a['Fref'][i]);mode=int(a['mode'][i]);mode_dwell[str(mode)]=mode_dwell.get(str(mode),0.)+h
            if last_fref is not None and ref==10 and last_fref==3:ups.append(float(a['time'][i]))
            if last_fref is not None and ref==3 and last_fref==10:downs.append(float(a['time'][i]))
            if first_loaded_mode is None and mode in [2,3]:first_loaded_mode=float(a['time'][i])
            if full_ref is None and ref>=10-1e-10:full_ref=float(a['time'][i])
            last_fref=ref
        for i in np.flatnonzero(ticks%400==0):
            coord=point[i] if loaded[i] else a['projection'][i]
            trace.append([f'{a["time"][i]:.8f}',int(a['mode'][i]),int(loaded[i]),f'{(coord[0]-centre[0])*1000:.8f}',f'{(coord[1]-centre[1])*1000:.8f}',f'{a["Fn_true"][i]:.8f}',f'{speed_circle[i]:.8f}',f'{a["ori_err_deg"][i]:.8f}'])
        if previous_qd is not None:qd_changes+=int(np.any(previous_qd!=a['qd'][0]))
        qd_changes+=int(np.any(np.diff(a['qd'],axis=0)!=0,axis=1).sum());previous_qd=a['qd'][-1].copy()
        amp+=int(a['amplitude'].sum());slew+=int(a['slew'].sum());maxratio=max(maxratio,float(a['slew_ratio'].max()))
        prev_measured=a['measured_force'][-1].copy();prev_fn=float(a['Fn_measured'][-1]);previous_actual=a['actual_tau'][-1].copy();lastrow={k:v[-1] for k,v in a.items()};count+=n
    witness=summary['first_failure'];tail_angle=0.;tail_loaded=False
    if witness:
        ctx=witness['context'];last_endpoint=ctx.get('endpoint')
        if last_endpoint:
            if last_endpoint['Fn_true']>peak:peak=last_endpoint['Fn_true'];peak_time=summary['integrated_native']*h;peak_source='FIRST_FAILURE_END'
            if ctx['gap_START']<0 and ctx['Fn_true_START']>0 and last_endpoint['contact']:
                tail_loaded=True
                a0=lastrow['point_end'][:2]-centre;b0=np.asarray(last_endpoint['point'])[:2]-centre;tail_angle=float(np.arctan2(a0[0]*b0[1]-a0[1]*b0[0],a0@b0))
                angle+=tail_angle;signed_arc+=.5*(np.linalg.norm(a0)+np.linalg.norm(b0))*tail_angle;path_length+=float(np.linalg.norm(np.asarray(last_endpoint['point'])-lastrow['point_end']))
    else:
        final=json.loads((p/'FINAL.json').read_text());last_endpoint=final['endpoint']
        if final['tick']%400==0:
            ep=last_endpoint;coord=np.array(ep['point'] if ep['contact'] else ep['projection'])
            trace.append([f'{final["time_s"]:.8f}',ep['mode'],int(ep['contact']),f'{(coord[0]-centre[0])*1000:.8f}',f'{(coord[1]-centre[1])*1000:.8f}',f'{ep["Fn_true"]:.8f}',f'{ep["speed_m_s"]*1000:.8f}',f'{ep["ori_err_deg"]:.8f}'])
    assert count==summary['accepted_native']==man['rows']
    assert outer_count==summary['outer_updates'] and inner_count==summary['inner_updates']
    data={k:s.value() for k,s in stats.items()};loaded_r=data['loaded_radius_error_mm'];name=p.name
    tracepath=docs/f'{name}_TRACE_0p1.csv'
    with tracepath.open('x',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['t_s','mode','contact','contact_x_mm','contact_y_mm','Fn_true_N','speed_mm_s','ori_err_deg']);w.writerows(trace)
    raw=tracepath.read_bytes();compressed=zlib.compress(raw,9);tracepath.with_suffix('.csv.zlib').write_bytes(compressed)
    ms=data['steady_material_slip_mm_s'];loaded_duration=(loaded_interval_n+int(tail_loaded))*h
    result=dict(id=name,status=summary['status'],replicates=1,source_commit=source['commit'],resolved_config_SHA=rt.sha(p/'CONFIG.json'),requested_duration_s=60.,observed_END_s=summary['integrated_native']*h,accepted_native=count,observed_integrated_native=summary['integrated_native'],
        outer_rate_hz=c['outer_rate_hz'],inner_rate_hz=c['inner_rate_hz'],physics_rate_hz=4000,sphere_radius_m=1.,circle_contact_radius_m=.08,nominal_contact_speed_mm_s=10.,nominal_lap_s=2*math.pi*.08/.01,
        sphere_center_m=S.tolist(),circle_center_m=[*centre,.15],zero_depth_tool_center_circle_radius_mm=80.72,target_normal_tilt_deg=math.degrees(math.asin(.08)),
        first_physical_touch_s=first_touch,first_physical_touch_END_s=first_touch_END,physical_contact_entries=entries,physical_contact_exits=exits,contact_entry_times_s=entry_times,contact_exit_times_s=exit_times,reentries=max(0,entries-1),accepted_loaded_START_fraction=loaded_n/count,accepted_both_end_loaded_intervals=loaded_interval_n,accepted_loaded_interval_duration_s=loaded_interval_n*h,
        net_loaded_sweep_deg=math.degrees(angle),net_circle_percent=angle/(2*math.pi)*100,completed_360=first_lap is not None,first360_END_s=first_lap,
        circle_reference_signed_arc_mm=.08*angle*1000,actual_signed_azimuth_arc_mm=signed_arc*1000,actual_loaded_polyline_length_mm=path_length*1000,
        failure_observed_tail_sweep_deg=math.degrees(tail_angle),negative_loaded_sweep_deg=math.degrees(negative_angle),reverse_native_intervals=reverse_intervals,
        loaded_radius_error_RMS_mm=None if not loaded_r else loaded_r['RMS'],loaded_radius_error_max_abs_mm=None if not loaded_r else max(abs(loaded_r['min']),abs(loaded_r['max'])),
        first_controller_loaded_mode_s=first_loaded_mode,first_full10_reference_s=full_ref,force_10pm05_for_05s=settle,reference_3to10_s=ups,reference_10to3_s=downs,mode_dwell_s=mode_dwell,
        steady_window_s=[10.,60.],steady_complete=data['steady_force_N'] is not None and data['steady_force_N']['n']==200000,steady_native_n=0 if not data['steady_force_N'] else data['steady_force_N']['n'],steady_force_mean_N=None if not data['steady_force_N'] else data['steady_force_N']['mean'],steady_FT_mean_N=None if not data['steady_FT_N'] else data['steady_FT_N']['mean'],
        steady_force_RMSE_N=None if not data['steady_force_error_N'] else data['steady_force_error_N']['RMS'],steady_FT_RMSE_N=None if not data['steady_FT_error_N'] else data['steady_FT_error_N']['RMS'],
        steady_circle_speed_mean_mm_s=None if not data['steady_speed_mm_s'] else data['steady_speed_mm_s']['mean'],steady_circle_speed_RMSE_mm_s=None if not data['steady_speed_error_mm_s'] else data['steady_speed_error_mm_s']['RMS'],
        steady_material_slip_mean_mm_s=None if ms is None else ms['mean'],steady_material_slip_RMSE_vs10_mm_s=None if ms is None else math.sqrt(max(0,ms['RMS']**2-20*ms['mean']+100)),
        observed_loaded_interval_duration_s=loaded_duration,observed_both_ends_loaded_fraction=loaded_duration/(summary['integrated_native']*h),
        native_force_peak_N=peak,native_force_peak_time_s=peak_time,native_force_peak_source=peak_source,orientation_actual_stats={k:v for k,v in data.items() if 'ori_deg' in k},
        all_statistics=data,amplitude_limited_native=amp,slew_limited_native=slew,max_slew_ratio=maxratio,tank_min_J=tank_min,tank_output_corrections=tank_interventions,orientation_integrator=False,
        valid_beta_native=beta_updates if not author else None,valid_mu_native=mu_updates if not author else None,beta_final_N=None if author else float(lastrow['beta_post']),mu_final=None if author else float(lastrow['mu_post']),
        first_failure=None if not witness else dict(native_tick=witness['native_tick'],reason=witness['reason'],path=str(p/'FIRST_FAILURE.json')),
        final_actual_endpoint=last_endpoint,trace_csv=str(tracepath),trace_rows=len(trace),trace_compressed_bytes=len(compressed),trace_compressed_SHA256=hashlib.sha256(compressed).hexdigest(),raw_path=str(p/'native'))
    rt.write(docs/f'{name}_METRICS.json',result);rt.write(docs/f'{name}_AUDIT.json',dict(native_chunks=raw_index,max_errors=maximums,static_FK_samples=fk_samples,physics_steps_during_audit=0,
        orientation_reference_enters_actual_torque=True,changed_orientation_reference_native=qd_changes,orientation_integrator_absent=True,control_clocks_match=True,FT_causal=True))
    compact={k:v for k,v in result.items() if k not in ['all_statistics','final_actual_endpoint']}
    print('SPHEREROW '+json.dumps(rt.safe(compact),allow_nan=False,separators=(',',':')),flush=True)
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);args=ap.parse_args()
    source=json.loads((args.out/'SOURCE.json').read_text())
    for p,h in source['files'].items():assert rt.sha(sw.ROOT/p)==h,p
    common=json.loads((args.out/'COMMON_INITIAL.json').read_text());rows=[]
    for name in ['amanhoud_200_500','revised50_4000']:rows.append(analyse_case(args.out,args.out/name,args.docs,common))
    rt.write(args.docs/'NUMBERS_2.json',dict(source_commit=source['commit'],rows=rows))

if __name__=='__main__':main()
