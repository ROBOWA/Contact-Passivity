"""Closed-array comparison and same-input policy/FF replay; no integration."""
from __future__ import annotations
import argparse,copy,hashlib,json,math
from pathlib import Path
import numpy as np
from .sphere_common_hz_readout import one
from .sphere_speed_readout import native_speed_binding
from .sphere_force_readout import Stats
from .sphere_amanhoud_mirror50 import ROOT,METHOD,hz,sw


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def check_addon(out):
    path=out/METHOD;c=json.loads((path/'CONFIG.json').read_text())
    mc=json.loads((out/'MIRROR_CONFIG.json').read_text())
    author=sw.SphereAmanhoud(c);mirror=hz.ControlClockDS(mc)
    previous=None;last_query=None;prev_fn=0.;last_ff=None;commits=0;count=0;held_bad=0
    maxima={k:0. for k in ['original_vd','original_force','original_inward','original_parallel',
        'original_tank','mirror_module','mirror_formula','wrench_sum','FF_dot_n_control','FF_dot_n_held']}
    populations={k:dict(count=0,enabled=0,reverse=0,reverse_max_FF_N=0.,air=0,air_max_FF_N=0.,
        Ff=Stats(),aT=Stats(),chi=Stats(),ratio=Stats()) for k in ['all','steady']}
    def err(key,a,b):maxima[key]=max(maxima[key],float(np.max(abs(np.asarray(a)-np.asarray(b)))))
    man=json.loads((path/'native/manifest.json').read_text())
    for part in man['chunks']:
        with np.load(path/part['path'],allow_pickle=False) as z:a={k:z[k] for k in z.files}
        for i,k in enumerate(a['tick']):
            k=int(k);normal=a['normal'][i];P=np.eye(3)-np.outer(normal,normal)
            if k%2==0:
                p=a['point'][i];xy=p[:2]-c['centre_xy_m'];r=float(np.linalg.norm(xy));er=np.r_[xy/r,0.]
                mer=P@er;mer/=np.linalg.norm(mer);az=np.cross([0.,0.,1.],er)
                rho=float(np.linalg.norm(a['tcp'][i]-sw.sphere_center(c)))
                measured=np.zeros(3) if previous is None else previous['measured_force']
                g=dict(x=a['tcp'][i],v=a['task_velocity'][i],delta=-float(a['gap'][i]),
                    delta_dot=float(a['delta_dot'][i]),point=p,normal=normal,P=P,meridian=mer,
                    azimuth=az,lift_scale=rho/(rho-c['tool_radius_expected_m']),gap=float(a['gap'][i]),
                    r_contact=r,measured_force=measured,slip=a['material_slip'][i],tick=k//2,valid=k>0)
                original=author.decision(k,g,prev_fn)
                Fc=c['d_normal_Ns_m']*(original['vd']-g['v'])
                err('original_vd',original['vd'],a['vd'][i]);err('original_force',Fc,a['baseline_force_command_world'][i])
                err('original_parallel',P@Fc,a['baseline_parallel'][i])
                err('original_inward',-normal@Fc,a['normal_command_at_control'][i])
                for key,old in [('tank_pre_J','tank_pre'),('tank_post_J','tank_post'),('pr_W','pr'),('pn_W','pn'),('pd_W','pd')]:
                    err('original_tank',original[key],a[old][i])
                assert original['Fref']==a['Fref'][i]
                if previous is not None:
                    mirror.n=previous['normal'].copy()
                    mirror.commit({**previous,'tick':mirror.state['tick'],'valid':True},last_query)
                    commits+=1
                q=mirror.query(g);last_query=q
                for key,recorded in [('Fff','Fff'),('v_wipe','mirror_v_wipe'),('gates','mirror_gates'),
                    ('a_T','a_T'),('chi','chi'),('rho','rho'),('beta','mirror_beta'),('mu','mirror_mu'),
                    ('Fn_hat','mirror_Fn_hat'),('psi','mirror_psi'),('delta_c','mirror_delta_c'),('delta_star','mirror_delta_star')]:
                    err('mirror_module',q[key],a[recorded][i])
                assert mirror.state['tick']==a['mirror_state_tick'][i] and q['contact']==a['mirror_contact'][i]
                ell=q['v_wipe']/np.linalg.norm(q['v_wipe']);err('mirror_module',ell,a['mirror_ell'][i])
                vt=P@g['v'];forward=float(ell@vt);resistance=max(-float(ell@(P@measured)),0.)
                formula=.5*q['a_T']*q['chi']*resistance*ell;ff=a['Fff'][i];norm=float(np.linalg.norm(ff))
                err('mirror_formula',formula,ff);err('FF_dot_n_control',normal@ff,0.)
                err('wrench_sum',Fc+ff,a['force_command_world'][i])
                for label in ['all']+(['steady'] if 10000<=k<60000 else []):
                    pop=populations[label];pop['count']+=1;pop['enabled']+=int(norm>1e-12)
                    pop['Ff'].add(norm);pop['aT'].add(q['a_T']);pop['chi'].add(q['chi'])
                    if resistance>1e-12:pop['ratio'].add(norm/resistance)
                    if forward<=0:
                        pop['reverse']+=1;pop['reverse_max_FF_N']=max(pop['reverse_max_FF_N'],norm)
                    if g['delta']<=0:
                        pop['air']+=1;pop['air_max_FF_N']=max(pop['air_max_FF_N'],norm)
                last_ff=ff.copy()
            else:
                held_bad+=int(not np.array_equal(a['Fff'][i],last_ff))
                err('FF_dot_n_held',normal@a['Fff'][i],0.)
            previous=dict(measured_force=a['measured_force'][i].copy(),normal=normal.copy(),delta=-float(a['gap'][i]),
                delta_dot=float(a['delta_dot'][i]),slip=a['material_slip'][i].copy())
            prev_fn=float(a['Fn_measured'][i]);count+=1
    assert max(v for k,v in maxima.items() if k!='FF_dot_n_held')<1e-8 and held_bad==0
    result=dict(rows=count,mirror_commits=commits,held_FF_mismatch=held_bad,max_errors=maxima,
        replay='exact original SphereAmanhoud and exact ControlClockDS query/commit on recorded causal inputs',
        extra_FF_inside_original_tank=False,FF_values='requested additive world TCP wrench before total joint amplitude/slew limits',
        post_limit_separate_FF_wrench='not uniquely decomposed; no claim request equals independently realized endpoint force')
    for label,pop in populations.items():
        result[label]={k:v for k,v in pop.items() if not isinstance(v,Stats)}
        for key in ['Ff','aT','chi','ratio']:result[label][key]=pop[key].result()
        result[label]['enabled_fraction']=pop['enabled']/pop['count'] if pop['count'] else None
        assert pop['reverse_max_FF_N']<1e-12 and pop['air_max_FF_N']<1e-12
        result[label]['reverse_exercised']=pop['reverse']>0
    return result


def add_std(result):
    for item in (result.get('steady') or {}).values():
        item['std']=math.sqrt(max(0.,item['RMS']**2-item['mean']**2))


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--docs',type=Path,required=True);args=ap.parse_args()
    src=json.loads((args.out/'SOURCE.json').read_text())
    for rel,want in src['files'].items():assert sha(ROOT/rel)==want
    assert sha(args.reference/'SOURCE.json')==src['reference_source_SHA']
    config=json.loads((args.out/METHOD/'CONFIG.json').read_text());refc=json.loads((args.reference/'amanhoud_500_1000/CONFIG.json').read_text())
    assert set(config)==set(refc) and {k for k in config if config[k]!=refc[k]}=={'method'}
    assert json.loads((args.out/METHOD/'INITIAL.json').read_text())==json.loads((args.reference/'amanhoud_500_1000/INITIAL.json').read_text())
    new,_=one(args.out,METHOD);binding=native_speed_binding(args.out,METHOD)
    if new['steady']:
        new['steady']['vt_error_mm_s']=binding['window_vt_error_mm_s']
        new['mean_speed_target_ratio']=new['steady']['vt_mm_s']['mean']/12.5
    new['target_speed_mm_s']=12.5;new['source_commit']=src['commit'];new['run_path']=str((args.out/METHOD).resolve())
    new['loaded_radius_error_mm']['max_abs']=max(abs(new['loaded_radius_error_mm']['min']),abs(new['loaded_radius_error_mm']['max']))
    add_std(new);mirror=check_addon(args.out);new['mirror_FF']=mirror
    comparisons=[];inherited=[]
    for name in ['amanhoud_500_1000','revised50_500_1000']:
        path=ROOT/'docs/sphere_common_1000_500_v12p5_20261203'/(name+'_METRICS.json')
        old=json.loads(path.read_text());add_std(old)
        inherited.append(dict(method=name,metrics_path=str(path),metrics_sha256=sha(path),native_manifest_path=str(args.reference/name/'native/manifest.json'),native_manifest_sha256=sha(args.reference/name/'native/manifest.json'),new_physics=False))
        comparisons.append(old)
    comparisons.append(new)
    for filename,value in [('METRICS.json',new),('ADDON_REPLAY.json',mirror),('SPEED_BINDING.json',binding),('THREE_WAY_COMPARISON.json',comparisons),('INHERITED_REFERENCES.json',inherited)]:
        (args.docs/filename).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    keys=['method','target_speed_mm_s','status','n_steps','DS','tau','model_dt','ctrl_dt','sim_end_s','held_tau_mismatch',
        'first_touch_s','contact_exits_s','reentries','loaded_fraction','loaded_net_angle_deg','first_circle_END_s','completed_circle',
        'force_peak_N','force_peak_s','over15_duration_s','loaded_radius_error_mm','steady','mean_speed_target_ratio',
        'slew_limited_control_updates','amplitude_limited_control_updates','max_control_slew_ratio','first_failure','source_commit','run_path']
    row={key:new[key] for key in keys};row['mirror_FF']=dict(mean_requested_N=mirror['steady']['Ff']['mean'],max_requested_N=mirror['steady']['Ff']['max'],enabled_fraction=mirror['steady']['enabled_fraction'],max_abs_dot_n_at_control=mirror['max_errors']['FF_dot_n_control'],reverse_count=mirror['steady']['reverse'],reverse_max_FF_N=mirror['steady']['reverse_max_FF_N'],outside_original_tank=True)
    print('MROW '+json.dumps(row,separators=(',',':'),allow_nan=False),flush=True)
    fields=['method','status','force_peak_N','force_peak_s','loaded_net_angle_deg','first_circle_END_s','slew_limited_control_updates','steady']
    print('THREE_WAY '+json.dumps([{k:m[k] for k in fields} for m in comparisons],separators=(',',':'),allow_nan=False),flush=True)
    print('ADDON_REPLAY '+json.dumps(mirror,separators=(',',':'),allow_nan=False),flush=True)


if __name__=='__main__':main()
