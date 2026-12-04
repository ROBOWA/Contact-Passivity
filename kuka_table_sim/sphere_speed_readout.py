"""Four CLOSED native comparisons; only two new speed scenarios are run."""
from __future__ import annotations
import argparse,json,math,hashlib
from pathlib import Path
import numpy as np
from .sphere_common_hz_readout import one
from .sphere_force_readout import Stats

ROOT=Path(__file__).resolve().parents[1]
METHODS=['amanhoud_500_1000','revised50_500_1000']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def native_speed_binding(out,name):
    p=out/name;c=json.loads((p/'CONFIG.json').read_text());man=json.loads((p/'native/manifest.json').read_text())
    centre=np.array(c['centre_xy_m']);S=np.r_[centre,c['circle_contact_height_m']-math.sqrt(c['sphere_radius_m']**2-c['radius_m']**2)]
    speed=c['speed_m_s'];target=speed*1000;velocity=Stats();error=Stats();force=Stats();force_error=Stats();effective=Stats();maxfield=0.
    for part in man['chunks']:
        f=p/part['path'];assert sha(f)==part['sha256']
        with np.load(f,allow_pickle=False) as a:
            tick=a['tick'];xy=a['point'][:,:2]-centre;r=np.linalg.norm(xy,axis=1)
            er=np.column_stack([xy/r[:,None],np.zeros(len(r))]);az=np.cross([0.,0.,1.],er);normal=a['normal']
            mer=er-normal*np.sum(er*normal,axis=1)[:,None];mer/=np.linalg.norm(mer,axis=1)[:,None]
            rho=np.linalg.norm(a['tcp']-S,axis=1);lift=rho/(rho-c['tool_radius_expected_m']);due=a['control_due']
            if name.startswith('amanhoud'):
                direction=-(r-c['radius_m'])[:,None]*mer+(r*math.pi)[:,None]*az;direction/=np.linalg.norm(direction,axis=1)[:,None]
                theta=np.where(a['Fref']==10,math.pi/2,(1-np.tanh(10*np.maximum(a['gap'],0)))*math.pi/2)
                fp=speed*(np.sin(theta)[:,None]*direction-np.cos(theta)[:,None]*normal)
                normpart=normal*np.sum(normal*fp,axis=1)[:,None];f=normpart+lift[:,None]*(fp-normpart)
                fn=-a['Fref'][:,None]/c['d_normal_Ns_m']*normal
                expected=a['beta_r'][:,None]*f+a['beta_n'][:,None]*fn
                maxfield=max(maxfield,float(np.max(abs(expected[due]-a['vd'][due]))))
                valid=due&(a['beta_r']>0)
                recovered=(a['vd'][valid]-a['beta_n'][valid,None]*fn[valid])/a['beta_r'][valid,None]
                n=normal[valid];radpart=n*np.sum(n*recovered,axis=1)[:,None]
                pointfield=radpart+(1-c['tool_radius_expected_m']/rho[valid])[:,None]*(recovered-radpart)
                effective.add(np.linalg.norm(pointfield,axis=1))
            else:
                expected=lift[:,None]*(speed*az-c['radial_gain_s']*(r-c['radius_m'])[:,None]*mer)
                maxfield=max(maxfield,float(np.max(abs(expected[due]-a['v_wipe'][due]))))
                effective.add(np.sum(a['v_wipe'][due]*az[due],axis=1)/lift[due])
            measured_speed=np.sum(a['contact_velocity']*az,axis=1)*1000
            mask=(tick>=10000)&(tick<60000)
            velocity.add(measured_speed[mask]);error.add(measured_speed[mask]-target)
            force.add(a['Fn_true'][mask]);force_error.add(a['Fn_true'][mask]-10)
    e=effective.result();assert maxfield<1e-12
    if e['n']:assert max(abs(e['min']-speed),abs(e['max']-speed))<1e-12
    return dict(config_speed_m_s=speed,effective_geometry_speed_m_s=e,max_command_field_reconstruction_error_m_s=maxfield,
        coupling='scales normalized approach/radial/tangent geometry' if name.startswith('amanhoud') else 'tangent scalar changes; radial gain unchanged; normalized FF direction follows resulting field',
        window_vt_mm_s=velocity.result(),window_vt_error_mm_s=error.result(),window_Fn_N=force.result(),window_Fn_error_N=force_error.result())


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);a=ap.parse_args()
    source=json.loads((a.out/'SOURCE.json').read_text())
    for rel,want in source['files'].items():assert sha(ROOT/rel)==want
    comparisons=[];old_results=[];allbindings={}
    for name in METHODS:
        newcfg=json.loads((a.out/name/'CONFIG.json').read_text());oldcfg=json.loads((a.reference/name/'CONFIG.json').read_text())
        assert {k for k in newcfg if newcfg[k]!=oldcfg[k]}=={'speed_m_s'} and set(newcfg)==set(oldcfg)
        assert json.loads((a.out/name/'INITIAL.json').read_text())==json.loads((a.reference/name/'INITIAL.json').read_text())
        new,_=one(a.out,name);old,_=one(a.reference,name)
        for out,res,label in [(a.out,new,'12p5'),(a.reference,old,'10')]:
            b=native_speed_binding(out,name);allbindings[name+'_'+label]=b
            if res['steady']:
                for k in ['mean','RMS']:
                    assert abs(res['steady']['Fn_N'][k]-b['window_Fn_N'][k])<1e-10
                    assert abs(res['steady']['vt_mm_s'][k]-b['window_vt_mm_s'][k])<1e-10
                res['steady']['vt_error_mm_s']=b['window_vt_error_mm_s']
                res['mean_speed_target_ratio']=res['steady']['vt_mm_s']['mean']/(b['config_speed_m_s']*1000)
            else:res['mean_speed_target_ratio']=None
            res['target_speed_mm_s']=b['config_speed_m_s']*1000
        baseline_path=ROOT/'docs/sphere_common_1000_500_20261203'/(name+'_METRICS.json')
        baseline=json.loads(baseline_path.read_text())
        for k in ['Fn_N','Fn_error_N','vt_mm_s','vt_error_mm_s']:
            assert abs(old['steady'][k]['mean']-baseline['steady'][k]['mean'])<1e-10
            assert abs(old['steady'][k]['RMS']-baseline['steady'][k]['RMS'])<1e-10
        new['source_commit']=source['commit'];new['runtime_source_commit']=source['runtime_commit']
        new['run_path']=str((a.out/name).resolve());new['loaded_radius_error_mm']['max_abs']=max(abs(new['loaded_radius_error_mm']['min']),abs(new['loaded_radius_error_mm']['max']))
        comparisons.append(dict(method=name,old_target_mm_s=10.,new_target_mm_s=12.5,
            old_mean_speed_mm_s=old['steady']['vt_mm_s']['mean'],new_mean_speed_mm_s=new['steady']['vt_mm_s']['mean'] if new['steady'] else None,
            old_speed_RMSE_mm_s=old['steady']['vt_error_mm_s']['RMS'],new_speed_RMSE_mm_s=new['steady']['vt_error_mm_s']['RMS'] if new['steady'] else None,
            old_force_RMSE_N=old['steady']['Fn_error_N']['RMS'],new_force_RMSE_N=new['steady']['Fn_error_N']['RMS'] if new['steady'] else None,
            old_radius_RMS_mm=old['loaded_radius_error_mm']['RMS'],new_radius_RMS_mm=new['loaded_radius_error_mm']['RMS'],
            old_loaded_sweep_deg=old['loaded_net_angle_deg'],new_loaded_sweep_deg=new['loaded_net_angle_deg']))
        (a.docs/(name+'_METRICS.json')).write_text(json.dumps(new,indent=2,allow_nan=False)+'\n');old_results.append(old)
        keys=['method','target_speed_mm_s','status','n_steps','DS','tau','model_dt','ctrl_dt','sim_end_s','held_tau_mismatch','held_aux_mismatch',
            'first_touch_s','contact_exits_s','reentries','loaded_fraction','first_settled','loaded_net_angle_deg','first_circle_END_s','completed_circle',
            'force_peak_N','force_peak_s','over15_duration_s','loaded_radius_error_mm','steady','mean_speed_target_ratio','slew_limited_control_updates',
            'amplitude_limited_control_updates','max_control_slew_ratio','first_failure','source_commit','run_path']
        print('VROW '+json.dumps({k:new[k] for k in keys},separators=(',',':'),allow_nan=False),flush=True)
    for file,obj in [('PAIRED_COMPARISON.json',comparisons),('OLD_NATIVE_RECHECK.json',old_results),('SPEED_BINDING.json',allbindings)]:
        (a.docs/file).write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
    print('PAIRED_COMPARISON '+json.dumps(comparisons,separators=(',',':')),flush=True)


if __name__=='__main__':main()
