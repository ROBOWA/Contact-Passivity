"""Closed, streaming tracking/force observation. No model, FK, step or force veto."""
from __future__ import annotations
import argparse,csv,hashlib,io,json,math,zlib
from pathlib import Path
import numpy as np


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


class Stats:
    def __init__(self):self.n=0;self.total=0.;self.sq=0.;self.lo=math.inf;self.hi=-math.inf
    def add(self,x):
        x=np.asarray(x).ravel()
        if not len(x):return
        self.n+=len(x);self.total+=float(x.sum());self.sq+=float(x@x)
        self.lo=min(self.lo,float(x.min()));self.hi=max(self.hi,float(x.max()))
    def result(self):
        if not self.n:return dict(n=0,mean=None,RMS=None,min=None,max=None,reason='no native samples')
        return dict(n=self.n,mean=self.total/self.n,RMS=math.sqrt(self.sq/self.n),min=self.lo,max=self.hi)


def analyse(out,docs):
    p=out/'amanhoud_200_500';sm=json.loads((p/'summary.json').read_text());c=json.loads((p/'CONFIG.json').read_text())
    man=json.loads((p/'native/manifest.json').read_text());h=c['native_dt_s'];centre=np.array(c['centre_xy_m'])
    assert json.loads((out/'POLICY.json').read_text())['normal_force_action']=='record_only'
    initial=json.loads((p/'INITIAL.json').read_text());source=json.loads((out/'SOURCE.json').read_text())
    root=Path(__file__).resolve().parents[1]
    for rel,want in source['files'].items():assert sha(root/rel)==want,rel
    ref=Path(json.loads((out/'POLICY.json').read_text())['reference'])
    assert initial==json.loads((ref/'amanhoud_200_500/INITIAL.json').read_text())
    count=0;peak=(-math.inf,None,None);contact_n=0;interval_loaded_n=0;entries=[];exits=[]
    last_contact=False;seg=0;netangle=0.;arc=0.;reverseangle=0.;lap=None;rad=Stats();speedload=Stats();oriload=Stats()
    events=[];lastfd=None;window=[];previous_fn=0.;first_over=None;over_n=0;over_start_n=0;over_events=[];over_open=None
    band_open=None;band_events=[];stats={};amp=0;slew=0;maxslew=0.;tank_min=60.;interventions=0;rows=[];chunk_index=[]
    audit_max={'KV_N':0.,'FT_noise_N':0.,'FT_projection_N':0.,'force_gate_mean_N':0.,'torque_sum_Nm':0.}
    def audit(key,value):audit_max[key]=max(audit_max[key],float(np.max(abs(value))))
    def pop(name,x):stats.setdefault(name,Stats()).add(x)
    def observe_peak(N,t,phase):
        nonlocal peak
        if N>peak[0]:peak=(float(N),float(t),phase)
    for part in man['chunks']:
        f=p/part['path'];assert f.stat().st_size==part['bytes'] and sha(f)==part['sha256']
        with np.load(f,allow_pickle=False) as z:a={k:z[k] for k in z.files}
        tick=a['tick'];n=len(tick);assert np.array_equal(tick,np.arange(count,count+n))
        assert np.array_equal(a['time'],tick*h) and np.array_equal(a['available_time'],(tick+1)*h)
        assert all(np.isfinite(v).all() for v in a.values())
        point=a['point'];rxy=point[:,:2]-centre;r=np.linalg.norm(rxy,axis=1)
        az=np.column_stack([-rxy[:,1]/r,rxy[:,0]/r,np.zeros(n)])
        speed=np.sum(a['contact_velocity']*az,axis=1)*1000
        contact=(a['gap']<0)&(a['Fn_true']>0)
        both=contact&(a['gap_end']<0)&(a['Fn_true_end']>0)
        q=point[:,:2]-centre;qe=a['point_end'][:,:2]-centre
        da=np.arctan2(q[:,0]*qe[:,1]-q[:,1]*qe[:,0],np.sum(q*qe,axis=1))
        audit('KV_N',a['Fn_true']-np.where(a['gap']<0,np.maximum(0.,-c['km_N_m']*a['gap']+c['cm_Ns_m']*a['delta_dot']),0.))
        audit('FT_noise_N',a['measured_force']-a['corrected_ft']-a['noise'])
        audit('FT_projection_N',a['Fn_measured']-np.sum(a['measured_force']*a['normal'],axis=1))
        audit('torque_sum_Nm',a['raw_tau']-a['tau_task']-a['tau_ori']-a['tau_post']-a['tau_bias'])
        assert np.array_equal(a['actual_tau'],a['command_tau']) and a['slew_ratio'].max()<1+1e-8
        assert (a['speed_margin']>=-1e-10).all() and (a['joint_margin']>=-1e-10).all() and (a['workspace_margin']>=-1e-10).all()
        assert np.array_equal(a['outer_tick'],tick//20*20) and np.array_equal(a['inner_tick'],tick//8*8)
        for i in np.flatnonzero(tick%20==0):
            if tick[i]:window=(window+[previous_fn if i==0 else float(a['Fn_measured'][i-1])])[-10:]
            mu=float(np.mean(window)) if len(window)==10 else 0.;audit('force_gate_mean_N',a['muF'][i]-mu)
            fd=0. if max(a['gap'][i],0)>.05 else 3. if mu<3 else 10.
            assert a['Fref'][i]==fd and a['sensor_tick'][i]==tick[i]-1
        previous_fn=float(a['Fn_measured'][-1])
        over=(a['Fn_true']>15.)|(a['Fn_true_end']>15.);over_n+=int(over.sum());over_start_n+=int((a['Fn_true']>15.).sum())
        for i in range(n):
            k=int(tick[i]);t=float(a['time'][i]);end=float(a['available_time'][i]);ct=bool(contact[i]);fd=float(a['Fref'][i])
            observe_peak(a['Fn_true'][i],t,'START');observe_peak(a['Fn_true_end'][i],end,'END')
            if first_over is None:
                if a['Fn_true'][i]>15:first_over=dict(time_s=t,native_tick=k,phase='START',Fn_N=float(a['Fn_true'][i]))
                elif a['Fn_true_end'][i]>15:first_over=dict(time_s=end,native_tick=k,phase='END',Fn_N=float(a['Fn_true_end'][i]))
            if over[i] and over_open is None:over_open=dict(start_interval_s=t,first_tick=k)
            if not over[i] and over_open is not None:
                over_events.append(dict(**over_open,end_interval_s=t,intervals=k-over_open['first_tick']));over_open=None
            if ct and not last_contact:entries.append(t);seg+=1
            if last_contact and not ct:exits.append(t)
            last_contact=ct
            if lastfd is not None and fd!=lastfd:events.append(dict(time_s=t,native_tick=k,old_N=lastfd,new_N=fd,muF_N=float(a['muF'][i])))
            lastfd=fd
            if both[i]:
                netangle+=float(da[i]);arc+=float((r[i]+np.linalg.norm(qe[i]))/2*da[i]);reverseangle+=float(min(da[i],0))
                if lap is None and netangle>=2*math.pi:lap=end
            inband=ct and abs(float(a['Fn_true'][i])-10.)<=.5
            if inband and band_open is None:band_open=dict(start_s=t,first_tick=k,confirmation_END_s=None)
            if inband and k-band_open['first_tick']+1==2000:band_open['confirmation_END_s']=end
            if not inband and band_open is not None:
                band_events.append(dict(**band_open,end_s=t,intervals=k-band_open['first_tick']));band_open=None
            if k%200==0 or (k<=4800 and k%8==0):
                xy=point[i,:2] if ct else a['projection'][i,:2]
                rows.append([f'{t:.8f}',int(ct),*[f'{x:.8f}' for x in ((xy-centre)*1000)],f'{a["Fn_true"][i]:.8f}',f'{speed[i]:.8f}',f'{a["ori_err_deg"][i]:.8f}',f'{fd:.8f}',seg if ct else 0])
        contact_n+=int(contact.sum());interval_loaded_n+=int(both.sum())
        rad.add((r[contact]-.08)*1000);speedload.add(speed[contact]);oriload.add(a['ori_err_deg'][contact])
        for label,mask in [('all',np.ones(n,bool)),('loaded',contact),('steady_10_60',(tick>=40000)&(tick<240000)),('steady_loaded_10_60',(tick>=40000)&(tick<240000)&contact)]:
            pop(label+'.Fn_true_N',a['Fn_true'][mask]);pop(label+'.Fn_error_N',a['Fn_true'][mask]-10.)
            pop(label+'.FT_N',a['Fn_measured'][mask]);pop(label+'.FT_error_N',a['Fn_measured'][mask]-10.)
            pop(label+'.vt_mm_s',speed[mask]);pop(label+'.vt_error_mm_s',speed[mask]-10.)
            pop(label+'.ori_deg',a['ori_err_deg'][mask]);pop(label+'.radius_error_mm',(r[mask]-.08)*1000)
        amp+=int(a['amplitude'].sum());slew+=int(a['slew'].sum());maxslew=max(maxslew,float(a['slew_ratio'].max()))
        tank_min=min(tank_min,float(a['tank_pre'].min()),float(a['tank_post'].min()))
        interventions+=int(((a['beta_r']<1)|(a['beta_n']<1))[tick%20==0].sum())
        chunk_index.append(part);count+=n
    assert count==sm['accepted_native']
    endtime=sm['integrated_native']*h
    final=json.loads((p/'FINAL.json').read_text()) if (p/'FINAL.json').exists() else None
    ep=final['endpoint'] if final else (sm.get('first_failure') or {}).get('context',{}).get('endpoint')
    if ep:
        observe_peak(ep['Fn_true'],endtime,'terminal_END')
        xy=np.array(ep['point'] if ep['contact'] else ep['projection'])[:2]
        if not rows or float(rows[-1][0])<endtime:
            rows.append([f'{endtime:.8f}',int(ep['contact']),*[f'{x:.8f}' for x in (xy-centre)*1000],f'{ep["Fn_true"]:.8f}',f'{ep["speed_m_s"]*1000:.8f}',f'{ep["ori_err_deg"]:.8f}',f'{lastfd:.8f}',seg if ep['contact'] else 0])
    if over_open is not None:over_events.append(dict(**over_open,end_interval_s=count*h,intervals=count-over_open['first_tick']))
    if band_open is not None:band_events.append(dict(**band_open,end_s=count*h,intervals=count-band_open['first_tick']))
    recovered=[x for x in band_events if x['confirmation_END_s'] is not None and first_over is not None and x['start_s']>=first_over['time_s']]
    stats={k:v.result() for k,v in stats.items()}
    result=dict(schema='C-sphere-tracking-force-observation-v1',status=sm['status'],time_s=endtime,accepted_native=count,integrated_native=sm['integrated_native'],
        planned_time_s=60.,original_15N_acceptance_pass=False,force_limit_action='record_only',first_failure=sm['first_failure'],
        first_touch_s=entries[0] if entries else None,contact_entries_s=entries,contact_exits_s=exits,reentries=max(0,len(entries)-1),
        contact_START_fraction=contact_n/count if count else None,continuous_loaded_interval_fraction=interval_loaded_n/count if count else None,
        loaded_duration_s=interval_loaded_n*h,longest_contact_s=max([((exits[i] if i<len(exits) else count*h)-t) for i,t in enumerate(entries)],default=0.),
        fd_events=events,up_3_to_10=sum(e['old_N']==3 and e['new_N']==10 for e in events),down_10_to_3=sum(e['old_N']==10 and e['new_N']==3 for e in events),
        peak_force_N=peak[0],peak_force_time_s=peak[1],peak_force_phase=peak[2],first_over15=first_over,
        over15_any_endpoint_intervals=over_n,over15_any_endpoint_duration_s=over_n*h,over15_START_duration_s=over_start_n*h,
        over15_episode_count=len(over_events),over15_events=over_events,over15_definition='Fn_START>15 OR Fn_END>15 per native interval; duration=N*h; not interpolated crossing times',
        force_band_N=[9.5,10.5],force_band_required_intervals=2000,force_band_events=band_events,
        first_recovery_after_over15=recovered[0] if recovered else None,last_recovery_after_over15=recovered[-1] if recovered else None,
        loaded_net_angle_deg=math.degrees(netangle),loaded_reverse_angle_deg=math.degrees(reverseangle),loaded_laps=netangle/(2*math.pi),first_full_lap_END_s=lap,
        actual_signed_horizontal_arc_mm=arc*1000,target_circle_progress_mm=.08*netangle*1000,target_arc_for_executed_time_mm=endtime*10.,planned_target_arc_mm=600.,
        loaded_radius_error_mm=rad.result(),loaded_vt_mm_s=speedload.result(),loaded_ori_deg=oriload.result(),
        fixed_window_s=[10.,60.],fixed_window_complete=sm['status']=='COMPLETE' and count==240000,stats=stats,
        limits=dict(amplitude_intervals=amp,slew_limited_intervals=slew,max_slew_ratio=maxslew),tank_min_J=tank_min,tank_intervention_outer_decisions=interventions,
        audit_max=audit_max,outer_updates=sm['outer_updates'],inner_updates=sm['inner_updates'],
        trace_definition='actual START; contact uses gap<0 and Fn>0; loaded p=x-.009n, air sphere projection; xy relative centre mm; vt=azimuth dot contact-locus velocity; terminal row real END/held Fd',
        source_commit=source['commit'],frozen_controller_commit=source['frozen_controller_commit'],config_SHA256=sha(p/'CONFIG.json'),noise_SHA256=initial['noise_SHA'])
    assert max(audit_max.values())<1e-8
    buf=io.StringIO(newline='');writer=csv.writer(buf,lineterminator='\n')
    writer.writerow(['t_s','contact','x_mm','y_mm','Fn_N','vt_mm_s','ori_deg','Fd_N','loaded_segment_id']);writer.writerows(rows)
    raw=buf.getvalue().encode();compressed=zlib.compress(raw,9)
    (docs/'TRACKING_TRACE.csv').write_bytes(raw);(docs/'TRACKING_TRACE.csv.zlib').write_bytes(compressed)
    result['trace']=dict(rows=len(rows),CSV_bytes=len(raw),CSV_SHA256=hashlib.sha256(raw).hexdigest(),compressed_bytes=len(compressed),compressed_SHA256=hashlib.sha256(compressed).hexdigest(),base64_blocks=math.ceil(len(compressed)*4/3/1024))
    (docs/'METRICS.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    (docs/'RAW_INDEX.json').write_text(json.dumps(dict(path=str(p),chunks=chunk_index),indent=2)+'\n')
    row={k:result[k] for k in ['status','time_s','first_touch_s','up_3_to_10','down_10_to_3','peak_force_N','peak_force_time_s','over15_any_endpoint_duration_s','over15_episode_count','reentries','contact_START_fraction','loaded_net_angle_deg','loaded_laps','first_full_lap_END_s','first_recovery_after_over15','last_recovery_after_over15','source_commit','trace']}
    row['steady_10_60']={k:stats['steady_10_60.'+k] for k in ['Fn_true_N','Fn_error_N','FT_N','FT_error_N','vt_mm_s','vt_error_mm_s','ori_deg','radius_error_mm']}
    print('RGROW '+json.dumps(row,allow_nan=False))
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);a=ap.parse_args();analyse(a.out,a.docs)
