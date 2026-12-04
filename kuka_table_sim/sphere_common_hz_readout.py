"""Closed1k/500Hz evidence; pure arrays and estimator replay, zero physics."""
from __future__ import annotations
import argparse,csv,hashlib,io,json,math,zlib,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from .sphere_force_readout import Stats
from .sphere_common_hz import ControlClockDS

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def one(out,name):
    p=out/name;c=json.loads((p/'CONFIG.json').read_text());sm=json.loads((p/'summary.json').read_text());init=json.loads((p/'INITIAL.json').read_text())
    man=json.loads((p/'native/manifest.json').read_text());h=.001;dt=.002;author=name.startswith('amanhoud')
    centre=np.array(c['centre_xy_m']);rates=np.array(c['slew_Nm_s'])
    limits=np.array([max(abs(float(x)) for x in n.attrib['ctrlrange'].split()) for n in ET.parse(ROOT/'assets/iiwa14_torque.xml').findall('.//actuator/motor')])
    prev_tau=np.array(init['initial_torque_reference']);prev_packet=None;prev_applied=None;window=[];energy=60.
    replay=None if author else ControlClockDS(c);count=0;updates=0;held_bad=0;held_aux_bad=0;clock_err=0.;slew_max=0.;slew_n=0;amp_n=0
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


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);a=ap.parse_args()
    source=json.loads((a.out/'SOURCE.json').read_text())
    for rel,want in source['files'].items():assert sha(ROOT/rel)==want
    names=['amanhoud_500_1000','revised50_500_1000'];initials=[json.loads((a.out/n/'INITIAL.json').read_text()) for n in names];assert initials[0]==initials[1]
    results=[];allrows=[]
    for name in names:
        result,rows=one(a.out,name);results.append(result);allrows+=rows
        (a.docs/(name+'_METRICS.json')).write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        print('HZROW '+json.dumps(result,allow_nan=False),flush=True)
    buf=io.StringIO(newline='');w=csv.writer(buf,lineterminator='\n');w.writerow(['method','t_s','contact','x_mm','y_mm','Fn_N','vt_mm_s','ori_deg','Fd_N','loaded_segment_id']);w.writerows(allrows)
    raw=buf.getvalue().encode();b=zlib.compress(raw,9)
    (a.docs/'PAIRED_TRACE.csv').write_bytes(raw);(a.docs/'PAIRED_TRACE.csv.zlib').write_bytes(b)
    meta=dict(rows=len(allrows),CSV_bytes=len(raw),CSV_SHA256=hashlib.sha256(raw).hexdigest(),compressed_bytes=len(b),compressed_SHA256=hashlib.sha256(b).hexdigest(),blocks=math.ceil(len(b)*4/3/1024),paired_full_initial_equal=True,noise_protocol='same seeded60000x3 independent samples on1ms grid; no4kHz identity assertion',source_commit=source['commit'])
    (a.docs/'TRACE_IDENTITY.json').write_text(json.dumps(meta,indent=2)+'\n');print('TRACE_IDENTITY '+json.dumps(meta),flush=True)


if __name__=='__main__':main()
