"""Closed native gain verification; reuse three previously verified results."""
from __future__ import annotations
import argparse,copy,hashlib,json,math,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from .sphere_common_hz_readout import one
from .sphere_speed_readout import native_speed_binding
from .sphere_force_readout import Stats
from .sphere_revised50_gain150 import ROOT,METHOD


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def augment(result):
    for item in (result.get('steady') or {}).values():
        item['std']=math.sqrt(max(0.,item['RMS']**2-item['mean']**2))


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


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);args=ap.parse_args()
    args.out=args.out.resolve();args.reference=args.reference.resolve();args.docs=args.docs.resolve()
    source=json.loads((args.out/'SOURCE.json').read_text())
    for p,want in source['files'].items():assert sha(ROOT/p)==want
    assert sha(args.reference/'SOURCE.json')==source['reference_source_SHA']
    c=json.loads((args.out/METHOD/'CONFIG.json').read_text());old=json.loads((args.reference/'revised50_500_1000/CONFIG.json').read_text())
    diff={k:dict(old=old[k],new=c[k]) for k in c if c[k]!=old[k]}
    assert set(c)==set(old) and set(diff)=={'method','d_normal_Ns_m','d_tangent_Ns_m'}
    assert json.loads((args.out/METHOD/'INITIAL.json').read_text())==json.loads((args.reference/'revised50_500_1000/INITIAL.json').read_text())
    result,_=one(args.out,METHOD);speed=native_speed_binding(args.out,METHOD);gain=effective_gains(args.out)
    if result['steady']:
        result['steady']['vt_error_mm_s']=speed['window_vt_error_mm_s']
        result['mean_speed_target_ratio']=result['steady']['vt_mm_s']['mean']/12.5
    result.update(d_normal_Ns_m=150.,d_tangent_Ns_m=150.,radial_gain_s=6.,penetration_gain_s=80.,
        target_speed_mm_s=12.5,source_commit=source['commit'],run_path=str((args.out/METHOD).resolve()),FF_usage=gain)
    result['loaded_radius_error_mm']['max_abs']=max(abs(result['loaded_radius_error_mm']['min']),abs(result['loaded_radius_error_mm']['max']))
    augment(result);refs=[];old_results=[]
    specs=[('amanhoud_500_1000','sphere_common_1000_500_v12p5_20261203','amanhoud_500_1000_METRICS.json',args.reference,150.),
           ('amanhoud_mirror50_500_1000','sphere_amanhoud_mirror50_1000_500_v12p5_20261203','METRICS.json',ROOT/'results/track-compliance/outputs/sphere_amanhoud_mirror50_1000_500_v12p5_20261203/attempt01',150.),
           ('revised50_500_1000','sphere_common_1000_500_v12p5_20261203','revised50_500_1000_METRICS.json',args.reference,400.)]
    for method,doc,file,path,D in specs:
        metric=ROOT/'docs'/doc/file;oldcfg=json.loads((path/method/'CONFIG.json').read_text())
        assert oldcfg['d_normal_Ns_m']==oldcfg['d_tangent_Ns_m']==D
        manifest=json.loads((ROOT/'docs'/doc/'MANIFEST.json').read_text())
        for evidence in [metric,path/method/'native/manifest.json']:
            pinned=next(v for v in manifest['files'] if v['path']==str(evidence.relative_to(ROOT)))
            assert evidence.stat().st_size==pinned['bytes'] and sha(evidence)==pinned['sha256']
        inherited=json.loads(metric.read_text());augment(inherited)
        inherited.update(d_normal_Ns_m=D,d_tangent_Ns_m=D);old_results.append(inherited)
        refs.append(dict(method=method,D_normal_Ns_m=D,D_tangent_Ns_m=D,metrics_path=str(metric),metrics_sha256=sha(metric),
            native_manifest_path=str(path/method/'native/manifest.json'),native_manifest_sha256=sha(path/method/'native/manifest.json'),new_physics=False))
    three=old_results[:2]+[result];paired=[old_results[2],result]
    for file,value in [('METRICS.json',result),('GAIN_BINDING.json',gain),('CONFIG_DIFF.json',diff),('SPEED_BINDING.json',speed),
        ('GAIN150_THREE_WAY.json',three),('REVISED_D400_VS_D150.json',paired),('INHERITED_REFERENCES.json',refs)]:
        (args.docs/file).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    keys=['method','d_normal_Ns_m','d_tangent_Ns_m','radial_gain_s','penetration_gain_s','status','n_steps','DS','tau','model_dt','ctrl_dt',
        'sim_end_s','held_tau_mismatch','held_aux_mismatch','target_speed_mm_s','first_touch_s','contact_exits_s','reentries','loaded_fraction',
        'loaded_radius_error_mm','loaded_net_angle_deg','first_circle_END_s','completed_circle','force_peak_N','force_peak_s','over15_duration_s',
        'steady','partial_fixed_window','slew_limited_control_updates','amplitude_limited_control_updates','max_control_slew_ratio','first_failure','source_commit','run_path']
    row={k:result[k] for k in keys};row['FF_usage']={k:gain[k] for k in ['FF_norm_steady_N','FF_enabled_fraction_steady','max_FF_dot_n_at_control_N','max_actuator_amplitude_ratio']}
    print('GAINROW '+json.dumps(row,separators=(',',':'),allow_nan=False),flush=True)
    compact=['method','d_normal_Ns_m','status','steady','loaded_radius_error_mm','loaded_net_angle_deg','first_circle_END_s','force_peak_N','force_peak_s','slew_limited_control_updates']
    for label,values in [('GAIN150_THREE_WAY',three),('REVISED_D400_VS_D150',paired)]:
        print(label+' '+json.dumps([{k:v[k] for k in compact} for v in values],separators=(',',':'),allow_nan=False),flush=True)
    print('GAIN_BINDING '+json.dumps(gain,separators=(',',':'),allow_nan=False),flush=True)


if __name__=='__main__':main()
