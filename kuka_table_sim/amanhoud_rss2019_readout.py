"""Closed-only independent Eq34/native-clock audit and compact machine export."""
from __future__ import annotations
import argparse,base64,csv,hashlib,io,json,math,zlib
from pathlib import Path
import numpy as np
from . import revised_ds_experiment as rt


def stats(x,mask):
    a=np.asarray(x)[mask]
    return None if not len(a) else dict(n=len(a),mean=float(a.mean()),RMSE=float(np.sqrt(np.mean(a*a))),std=float(a.std()),min=float(a.min()),max=float(a.max()))


def sustained(mask,ticks,start_tick=0):
    run=0
    for i in np.flatnonzero(ticks>=start_tick):
        run=run+1 if mask[i] else 0
        if run==2000:return dict(start_s=float(ticks[i-1999]*.00025),confirmation_END_s=float((ticks[i]+1)*.00025))
    return None


def analyse(root,docs):
    c=json.loads((root/'CONFIG.json').read_text());source=json.loads((root/'SOURCE.json').read_text())
    for name,h in source['files'].items():
        if rt.sha(rt.ROOT/name)!=h:raise ValueError('actual run source drift '+name)
    out=[];audits=[];rawfiles=[];trace=None
    for name in ['minus30','matched','plus30']:
        p=root/name;summary=json.loads((p/'summary.json').read_text());scenario=json.loads((p/'SCENARIO.json').read_text());man=json.loads((p/'native/manifest.json').read_text())
        blocks=[]
        for part in man['chunks']:
            f=p/part['path']
            if f.stat().st_size!=part['bytes'] or rt.sha(f)!=part['sha256']:raise ValueError('chunk integrity mismatch')
            with np.load(f,allow_pickle=False) as z:blocks.append({k:z[k] for k in z.files})
            rawfiles.append(dict(path=str(f),**{k:part[k] for k in ['rows','bytes','sha256']}))
        a={k:np.concatenate([b[k] for b in blocks]) for k in blocks[0]}
        n=len(a['tick']);ticks=a['tick'];h=c['native_dt_s'];stride=20
        assert np.array_equal(ticks,np.arange(n)) and n==summary['accepted_logged_native']==man['rows']
        assert np.array_equal(a['time'],ticks*h) and np.array_equal(a['available_time'],(ticks+1)*h)
        decisions=np.flatnonzero(ticks%stride==0);window=[];maxfield=0.;maxfc=0.;maxenergy=0.;mismatch=[]
        energy=c['tank_initial_J'];D=c['d_normal_Ns_m']
        for i in decisions:
            if i:window=(window+[float(a['Fn_measured'][i-1])])[-10:]
            avg=float(np.mean(window)) if len(window)==10 else 0.
            gamma=max(float(a['gap'][i]),0.)
            fd=0. if gamma>.05 else 3. if avg<3. else 10.
            mode=0 if gamma>.05 else 1 if avg<3. else 2
            if a['muF_N'][i]!=avg or a['Fd_N'][i]!=fd or a['mode'][i]!=mode or a['FT_window_count'][i]!=len(window) or a['sensor_tick'][i]!=(i-1 if i else -1) or a['Gamma_m'][i]!=gamma:mismatch.append(int(i))
            pos=a['tcp'][i,:2]-c['centre_xy_m'];r=np.linalg.norm(pos);er=np.r_[pos/r,0.];et=np.cross([0.,0.,1.],er)
            tangent=-(r-c['radius_m'])*er+r*math.pi*et;tangent/=np.linalg.norm(tangent)
            theta=math.pi/2 if mode==2 else (1-math.tanh(10*gamma))*math.pi/2
            f=.01*(math.sin(theta)*tangent+math.cos(theta)*np.array([0.,0.,-1.]))
            fn=np.array([0.,0.,-fd/D]);v=a['task_velocity'][i]
            maxfield=max(maxfield,float(np.max(abs(f-a['f_nominal'][i]))))
            pr,pn,pd=float(D*(v@f)),float(D*(v@fn)),float(D*(v@v))
            alpha=1. if energy<54. else 0. if energy>60. else .5*(1+math.cos(math.pi*(energy-54.)/6.))
            br=0. if (energy<0 and pr>0) or (energy>60 and pr<0) else 1.
            bn=0. if (energy<0 and pn>0) or (energy>60 and pn<0) else 1.
            brp=1. if pr<0 else br;bnp=1. if pn<0 else bn
            expected_v=brp*f+bnp*fn
            maxfc=max(maxfc,float(np.max(abs(D*(expected_v-v)-a['Fc'][i]))))
            post=float(np.clip(energy+.005*(alpha*pd-br*pr-bn*pn),0,60))
            maxenergy=max(maxenergy,abs(energy-a['tank_pre_J'][i]),abs(post-a['tank_post_J'][i]));energy=post
        assert not mismatch and maxfield<1e-14 and maxfc<1e-11 and maxenergy<1e-11
        held=(ticks%20)!=0
        for k in ['raw_tau','Fd_N','mode','v_desired','decision_tick','muF_N','Gamma_m']:
            assert np.array_equal(a[k][held],a[k][np.maximum(ticks[held]//20*20,0)])
        assert np.array_equal(a['command_tau'],a['actual_tau'])
        ratio=np.max(abs(np.diff(a['actual_tau'],axis=0))/(np.array(c['slew_Nm_s'])*h)) if n>1 else 0.
        assert ratio<=1+1e-8
        noise=np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(round(24/h),3))[:n]*c['noise_sigma_N']
        assert np.array_equal(a['noise'],noise)
        delta=-a['gap'];reconstructed=np.where(delta>0,np.maximum(0,scenario['k_N_m']*delta+40*a['delta_dot']),0)
        assert np.array_equal(reconstructed,a['Fn_true'])
        loaded=(a['gap']<0)&(a['Fn_true']>0);steady=(a['time']>=20)&(a['time']<24)
        pos=a['tcp'][:,:2]-c['centre_xy_m'];r=np.linalg.norm(pos,axis=1)
        er=np.column_stack([pos/r[:,None],np.zeros(n)]);et=np.cross([0.,0.,1.],er)
        direction=-(r-.08)[:,None]*er+(r*math.pi)[:,None]*et;direction/=np.linalg.norm(direction,axis=1)[:,None]
        signed=np.einsum('ij,ij->i',a['task_velocity'],direction)*1000
        desired=np.einsum('ij,ij->i',a['v_desired'],direction)*1000
        context=summary['first_failure']['context'] if summary['first_failure'] else None
        peak=float(max(a['Fn_true'].max(),a['Fn_true_end'].max(),context.get('Fn_true_end_N',0.) if context else 0.))
        touches=np.flatnonzero(loaded);ups=np.flatnonzero((a['Fd_N'][1:]==10)&(a['Fd_N'][:-1]==3))+1;downs=np.flatnonzero((a['Fd_N'][1:]==3)&(a['Fd_N'][:-1]==10))+1
        metrics=dict(id=name,k_N_m=scenario['k_N_m'],c_Ns_m=40.,replicates=1,status=summary['status'],source_commit=source['commit'],
            requested_end_s=24.,accepted_native=n,observed_integrated_native=summary['integrated_native'],observed_END_s=summary['integrated_native']*h,
            first_physical_touch_START_s=None if not len(touches) else float(a['time'][touches[0]]),
            first_touch_END_s=float(a['available_time'][np.flatnonzero((a['gap_end']<0)&(a['Fn_true_end']>0))[0]]) if np.any((a['gap_end']<0)&(a['Fn_true_end']>0)) else None,
            first_3_to_10_s=None if not len(ups) else float(a['time'][ups[0]]),transitions_3_to_10=len(ups),fallbacks_10_to_3=len(downs),
            initial_Fd_N=float(a['Fd_N'][0]),initial_Fc_world_N=a['Fc'][0].tolist(),initial_v_desired_m_s=a['v_desired'][0].tolist(),
            mode_dwell_accepted_s={str(i):int((a['mode']==i).sum())*h for i in [0,1,2]},
            force_10pm05_for_05s=sustained(abs(a['Fn_true']-10)<=.5,ticks),cold_and_touch_peak_observed_N=peak,
            steady_window_s=[20.,24.],steady_n=int(steady.sum()),steady_reason=None if steady.sum()==16000 else 'NOT_REACHED_EARLY_HARD_PHYSICAL_STOP',
            steady_Fn_true_N=stats(a['Fn_true'],steady),steady_Fn_true_error_N=stats(a['Fn_true']-10,steady),steady_Fn_measured_N=stats(a['Fn_measured'],steady),steady_Fn_measured_error_N=stats(a['Fn_measured']-10,steady),
            steady_signed_speed_mm_s=stats(signed,steady),steady_signed_speed_error_mm_s=stats(signed-10,steady),
            prefix_only_signed_speed_mm_s=stats(signed,np.ones(n,dtype=bool)),prefix_only_speed_error_to_actual_reference_mm_s=stats(signed-desired,np.ones(n,dtype=bool)),
            prefix_loaded_signed_speed_mm_s=stats(signed,loaded),prefix_loaded_speed_error_mm_s=stats(signed-desired,loaded),
            loaded_native_n=int(loaded.sum()),loaded_prefix_fraction=float(loaded.mean()),loaded_prefix_duration_s=int(loaded.sum())*h,
            radial_RMS_prefix_mm=float(np.sqrt(np.mean((r-.08)**2)))*1000,
            amplitude_limited_native=int(a['amplitude'].sum()),slew_limited_native=int(a['slew'].sum()),maximum_executed_slew_ratio=float(max(ratio,a['slew_ratio'].max())),solver_warnings=summary['solver_warnings'],
            tank_initial_J=60.,tank_minimum_J=float(min(a['tank_pre_J'].min(),a['tank_post_J'].min())),tank_output_correction_decisions=int(((a['beta_r_prime'][decisions]!=1)|(a['beta_n_prime'][decisions]!=1)).sum()),
            alpha_min=float(a['alpha'][decisions].min()),alpha_max=float(a['alpha'][decisions].max()),
            decision_count=len(decisions),Eq34_mismatches=mismatch,first_failure_native_tick=None if context is None else summary['first_failure']['native_tick'],first_failure_reason=None if context is None else summary['first_failure']['reason'],
            raw_path=str(p/'native'),first_failure_path=str(p/'FIRST_FAILURE.json') if context else None)
        rt.write(p/'METRICS.json',metrics);out.append(metrics)
        audits.append(dict(id=name,closed_chunk_hashes='PASS',native_clock='PASS',decision_count=len(decisions),Eq34_all_decisions='PASS',rotation_closed_form_max_error_m_s=maxfield,
                           force_law_max_error_N=maxfc,tank_recursion_max_error_J=maxenergy,whole_torque_ZOH='PASS',native_noise_exact='PASS',KV_exact='PASS',actual_slew_ratio=ratio,
                           accepted_vs_observed_distinct=True,first_failure_preserved=True))
        if name=='matched':
            ids=np.flatnonzero((ticks%20==0)&(ticks<=36000));buf=io.StringIO(newline='');w=csv.writer(buf,lineterminator='\n');w.writerow(['t_s','Fn_true_N','Fd_N'])
            for i in ids:w.writerow([f'{a["time"][i]:.8f}',f'{a["Fn_true"][i]:.8f}',f'{a["Fd_N"][i]:.8f}'])
            data=buf.getvalue().encode('utf-8');compressed=zlib.compress(data,9)
            (docs/'MATCHED_TRACE_PREFIX.csv').write_bytes(data);(docs/'MATCHED_TRACE_PREFIX.csv.zlib').write_bytes(compressed)
            trace=dict(data_rows=len(ids),last_time_s=float(a['time'][ids[-1]]),original_CSV_bytes=len(data),compressed_bytes=len(compressed),compressed_SHA256=hashlib.sha256(compressed).hexdigest())
    rt.write(docs/'NUMBERS_3.json',out);rt.write(docs/'CLOSED_AUDIT.json',dict(audits=audits,source_pins_unchanged=True,physics_reexecuted=0,trace=trace))
    rt.write(docs/'RAW_INDEX.json',dict(files=rawfiles,raw_bytes=sum(x['bytes'] for x in rawfiles)))
    fields=['id','k_N_m','status','observed_END_s','first_physical_touch_START_s','cold_and_touch_peak_observed_N','first_3_to_10_s','transitions_3_to_10','fallbacks_10_to_3','steady_n','steady_reason','loaded_native_n','amplitude_limited_native','slew_limited_native','tank_minimum_J']
    with (docs/'SUMMARY_3.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows([{k:r[k] for k in fields} for r in out])
    for row in out:print('AMANROW '+json.dumps(row,allow_nan=False,separators=(',',':')))
    payload=(docs/'MATCHED_TRACE_PREFIX.csv.zlib').read_bytes();encoded=base64.b64encode(payload).decode('ascii')
    print(f'AMHASH|trace|{len(payload)}|{hashlib.sha256(payload).hexdigest()}')
    for i in range(0,len(encoded),1024):print(f'AMX|trace|{i//1024:04d}|{encoded[i:i+1024]}')


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);args=ap.parse_args();analyse(args.out,args.docs)
