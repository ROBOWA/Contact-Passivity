"""Stage10 opt-in speed, causal FT-noise, plant-only friction studies.

Run with ``python -m kuka_table_sim.stage10_model_axes --out PATH``.  Each
speed/contact source is physically reached from HOME by unchanged controls;
independent explicit mission budgets are assigned only at case admission.
Native short probes do not establish a continuous robust envelope.
"""
from dataclasses import asdict,replace
from pathlib import Path
import argparse,copy,csv,json,subprocess
import hashlib,shutil
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import CircleConfig
from .energy_state import HybridSnapshot
from .dual_fast_step import FastLimits,model_signature
from .dual_ledger import LedgerConfig
from .holding import Simulation
from .scene import ArmIndex,TimingConfig,load_model
from .stage8_circle import CenteredCircularForceController,_WarmupSlew,_elapsed_for_phase,GeometryObserver
from .stage10_sensing import normal_sensor_adapter,sensor_scope,tick_noise
from .stage5_applied import Predictor


def make_model_axis_sim(speed_multiplier=1.,friction_multiplier=1.,normal_stiffness_multiplier=1.):
    """Plant factor is installed before physical warmup, never after a snapshot."""
    if not all(np.isfinite(x) and x>0 for x in (speed_multiplier,friction_multiplier,normal_stiffness_multiplier)):
        raise ValueError('finite positive factors required')
    timing=TimingConfig();model=load_model(timing)
    pair=model.pair('tip_tabletop').id
    model.pair_friction[pair]*=friction_multiplier
    # Positive solref: k(r)=d(r)/(dw²*tc²*zeta²), b=2/(dw*tc).
    # At identical impedance/residual, changing zeta by 1/sqrt(kfactor)
    # scales the native virtual normal k only and keeps b fixed. This is not
    # a claim of a global linear spring or a certified elastic energy model.
    model.pair_solref[pair,1]/=np.sqrt(normal_stiffness_multiplier)
    circle=CircleConfig(radius_m=.1,period_s=30./speed_multiplier,force_amplitude_N=0.)
    ctl=CenteredCircularForceController(model,ArmIndex.from_model(model),timing.control_period,
        circle=circle,legacy_radius_m=.02,entry_shift_s=2.)
    sim=Simulation(model,timing,ctl);sim.oracle=_WarmupSlew(sim)
    return sim


def source_builder(speed_multiplier=1.,friction_multiplier=1.,normal_stiffness_multiplier=1.):
    def build(target_phase_rad,phase_index,config):
        sim=make_model_axis_sim(speed_multiplier,friction_multiplier,normal_stiffness_multiplier)
        ob=GeometryObserver(sim,LedgerConfig(20.,1.,.008,20.,.008));sim.power_observer=ob
        while sim.controller.circle_start is None:
            sim.advance(sim.timing.control_interval)
            if sim.data.time>15:raise RuntimeError('physical source contact acquisition failed')
        target=sim.controller.circle_start+_elapsed_for_phase(float(target_phase_rad),sim.controller.circle)
        count=round((target+sim.timing.control_period-float(sim.data.time))/sim.timing.control_period)
        if count<0:raise ValueError('target phase precedes physically acquired source')
        sim.advance(count*sim.timing.control_interval)
        sim.oracle=None
        snap=HybridSnapshot.capture(sim,ob.ledger.state.E_c,sim.data.qfrc_actuator.copy(),np.zeros(7))
        rows=ob.rows;a=ob.arrays();recent=a['t']>=float(sim.data.time)-.5
        # Source construction audit, not a supervisor-admitted mission.
        settings=dict(speed_multiplier=speed_multiplier,friction_multiplier=friction_multiplier)
        if normal_stiffness_multiplier!=1.:settings['normal_stiffness_multiplier']=normal_stiffness_multiplier
        meta=dict(model_axis=settings,
            controlled_from_home=True,no_state_teleport=True,source_scope='native controlled warmup; mission admission separately verified',
            commanded_radius_m=.1,commanded_diameter_m=.2,period_s=30./speed_multiplier,
            commanded_tangent_speed_m_s=.1*2*np.pi/(30./speed_multiplier),
            physical_source_phase_rad=float(sim.controller.circle_phase),
            source_time_s=float(sim.data.time),plant_pair_friction=sim.model.pair_friction[sim.model.pair('tip_tabletop').id].tolist(),
            plant_pair_solref=sim.model.pair_solref[sim.model.pair('tip_tabletop').id].tolist(),
            normal_stiffness_multiplier=normal_stiffness_multiplier,
            stiffness_scope='native virtual normal coefficient at equal impedance/residual, damping b fixed; not global constant physical spring',
            warmup_observation_samples=len(rows),source_model_sha256=model_signature(sim.model),
            whole_warmup_force_peak_N=float(a['task_force'][:,2].max()),
            whole_warmup_joint_speed_peak_rad_s=float(abs(a['qvel']).max()),
            whole_warmup_torque_utilization=float(np.max(abs(a['tau_a'])/sim.arm.torque_limit)),
            recent_half_second_force_range_N=[float(a['task_force'][recent,2].min()),float(a['task_force'][recent,2].max())],
            recent_half_second_force_RMS_error_N=float(np.sqrt(np.mean((a['task_force'][recent,2]-10.)**2))),
            recent_half_second_tangent_speed_mean_m_s=float(np.linalg.norm(a['tcp_v'][recent,:2],axis=1).mean()),
            recent_half_second_path_RMS_m=float(np.sqrt(np.mean(np.sum((a['tcp'][recent,:2]-a['reference'][recent,:2])**2,axis=1)))),
            whole_warmup_tool_edge_margin_min_m=float(a['footprint_margin_m'].min()),
            recent_half_second_tool_edge_margin_min_m=float(a['footprint_margin_m'][recent].min()))
        return sim,snap,ob,meta
    return build


def frozen_contact_predictor(sim,hand,case,config):
    """Independent approximate prediction: nominal friction, solref .021s.

    Truth plant may have a different friction factor.  Copying is private; no
    live model is modified.  Verification remains the actual changed plant.
    """
    branch=copy.copy(sim);branch.model=copy.deepcopy(sim.model)
    nominal=load_model(sim.timing);pair=branch.model.pair('tip_tabletop').id
    branch.model.pair_friction[pair]=nominal.pair_friction[nominal.pair('tip_tabletop').id]
    branch.model.pair_solref[pair]=nominal.pair_solref[nominal.pair('tip_tabletop').id]
    # Shared core already applies case.force_calibration before this factory.
    return Predictor(branch,hand=hand,
        normal_time_scale=case.predictor_scale,
        limits=replace(FastLimits(),force_low_N=config.Track_force_low_N))


def _write(path,obj):
    def default(v):
        if isinstance(v,np.ndarray):return v.tolist()
        if isinstance(v,np.generic):return v.item()
        if isinstance(v,Path):return str(v)
        raise TypeError(type(v).__name__)
    path.write_text(json.dumps(obj,default=default,indent=2,allow_nan=False)+'\n')


def export_index(folder,rows):
    """Compact actual-data table; raw case evidence remains authoritative."""
    folder=Path(folder);table=[]
    for row in rows:
        r=row['result'];m=r.get('metrics',{});case=r.get('case',{})
        e=case.get('extras',{});settings=r.get('source_record',{}).get('extras',{}).get('model_axis',{})
        events=r.get('events',[])
        category=('admission_refusal_no_QP' if r.get('physical_horizon_s',m.get('physical_horizon_s',0))==0 else
            'guard_protection' if any('guard' in q['kind'] for q in events) else
            'candidate_failure_with_verified_fallback' if any(q['kind']=='candidate_failure' for q in events) else
            'actual_QP_intervention' if m.get('applied_QP_steps_over_01Nm',0)>0 else 'verified_zero_correction')
        item=dict(axis=row['axis'],case_id=row['case_id'],speed_multiplier=settings.get('speed_multiplier',1.),
            plant_friction_multiplier=settings.get('friction_multiplier',1.),
            plant_normal_stiffness_multiplier=settings.get('normal_stiffness_multiplier',1.),
            noise_sigma_N=e.get('normal_sensor_noise',{}).get('sigma_N',0.),
            seed=e.get('normal_sensor_noise',{}).get('seed'),phase_rad=r.get('phase_rad'),
            outcome=r.get('outcome'),category=category,first_failure=r.get('first_failure'),
            first_unexpected_failure=r.get('first_unexpected_failure'),
            actual_horizon_s=m.get('physical_horizon_s'),native_samples=m.get('native_rows'),
            QP_applied_over_01Nm_ms=m.get('applied_QP_steps_over_01Nm'),delta_peak_Nm=m.get('max_delta_tau_Nm'),
            force_RMS_N=m.get('track_force_RMS_N'),force_min_N=m.get('Fn_min_N'),force_max_N=m.get('Fn_max_N'),
            path_RMS_mm=None if m.get('track_path_RMS_m') is None else 1000*m['track_path_RMS_m'],
            min_bE_J=m.get('min_bE_J'),min_BH_mJ=1000*m.get('min_BH_J',np.nan),
            debit_prediction_error_J=m.get('model_prefix_debit_error_max_J'),
            torque_utilization=m.get('actual_torque_utilization'),slew_utilization=m.get('slew_utilization'),
            ledger_error_J=m.get('ledger_error_J'),point_power_error_W=m.get('power_identity_error_W'),
            wall_s=r.get('wall_s'),artifact_dir=r.get('artifact_dir'))
        tickfile=Path(r.get('artifact_dir',''))/'ticks.json'
        ticks=json.loads(tickfile.read_text()) if tickfile.is_file() else []
        track=[q for q in ticks if q.get('mode')=='Track']
        item.update(Track_ms=len(track),requested_Track_ms=round(case.get('track_s',0.)/.001),
            task_Track_complete=bool(r.get('final_mode')=='Track' and len(track)>=round(case.get('track_s',0.)/.001)),
            final_mode=r.get('final_mode'),human_signed_outgoing_work_mJ=1000*m.get('human_net_work_J',0.))
        physical=Path(r.get('artifact_dir',''))/'physical_log.npz'
        if physical.is_file() and ticks:
            with np.load(physical,allow_pickle=False) as z:
                if len(z['t'])==4*len(ticks):
                    mask=np.repeat(np.array([q.get('mode')=='Track' for q in ticks]),4)
                    phase=np.repeat(np.array([q.get('phase',0.) for q in ticks]),4)
                    if mask.any():
                        tangent=np.c_[-np.sin(phase),np.cos(phase),np.zeros(len(phase))]
                        vt=np.sum(z['verified_tool_velocity']*tangent,axis=1)[mask]
                        force=z['task_force'][mask,2]
                        item.update(Track_native_force_RMS_N=float(np.sqrt(np.mean((force-10.)**2))),
                            Track_native_force_min_N=float(force.min()),Track_native_force_max_N=float(force.max()),
                            Track_tangent_speed_mean_mm_s=1000*float(vt.mean()),
                            Track_tangent_speed_min_mm_s=1000*float(vt.min()),
                            positive_outgoing_work_all_modes_mJ=1000*float(np.maximum(z['p_H'],0.).sum()*.00025))
        if 'normal_sensor_noise'in e and track:
            ns=e['normal_sensor_noise'];eps=np.array([tick_noise(q['t_s'],ns['sigma_N'],ns['seed']) for q in track])
            item.update(actual_injected_noise_RMS_N=float(np.sqrt(np.mean(eps**2))),actual_noise_samples=len(eps),
                actual_injected_noise_peak_N=float(abs(eps).max()))
        table.append(item)
    _write(folder/'compact_results.json',dict(rows=table,scope='finite admitted native short cases; no uniform envelope'))
    names=list(dict.fromkeys(k for r in table for k in r))
    with (folder/'compact_results.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=names);w.writeheader()
        for r in table:w.writerow({k:json.dumps(v) if isinstance(v,(dict,list)) else v for k,v in r.items()})
    if table:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True,constrained_layout=True)
        x=np.arange(len(table));labels=[r['case_id']+(f"\nTrack {r.get('Track_ms',0)}ms; fallback" if not r.get('task_Track_complete',True) else '') for r in table]
        for ax,key,label,color in zip(axs,('Track_native_force_RMS_N','delta_peak_Nm','min_BH_mJ'),
                ('Native Track force RMS [N]','Actual peak correction [Nm]','Minimum H bank [mJ]'),('C0','C1','C2')):
            ax.bar(x,[r.get(key) or 0. for r in table],color=color);ax.set_ylabel(label);ax.grid(alpha=.2)
        axs[1].axhline(.01,color='black',ls='--',lw=.8,label='meaningful correction threshold');axs[1].legend()
        axs[2].set_xticks(x,labels,rotation=65,ha='right',fontsize=7)
        fig.suptitle('Stage10: independently admitted short native probes (finite scope)')
        fig.savefig(folder/'compact_results.png',dpi=150);plt.close(fig)
    return table


def audit_sensor_case(folder,sigma_N,seed,require_causal=False):
    """Independent saved-tick check of causal scalar sample corruption."""
    folder=Path(folder);ticks=json.loads((folder/'ticks.json').read_text())
    track=[r for r in ticks if r.get('mode')=='Track' and 'qp' in r]
    errors=[];future=[];missing=[];observed=[];ages=[]
    for r in track:
        x=r.get('nominal_sensor_injection')
        if x is None:missing.append(r['t_s']);continue
        expected=tick_noise(r['t_s'],sigma_N,seed)
        delta=np.asarray(x['controller_ft_corrected_N'])-np.asarray(x['uncorrupted_ft_corrected_N'])
        errors.append(float(np.max(abs(delta-np.array([0.,0.,expected])))))
        errors.append(abs(float(x['noise_N'])-expected))
        observed.append(float(x['noise_N']))
        ages.append(float(r['t_s']-x['source_time_s']))
        if x['source_time_s']>r['t_s']+1e-12:future.append(r['t_s'])
    checks=dict(all_actual_Track_QP_rows_logged=not missing,no_future_measurement=not future,
        exact_counter_noise_and_only_normal_channel=max(errors,default=0.)<=1e-12)
    if require_causal:
        config=json.loads((folder/'config.json').read_text())
        checks.update(single_actual_tick_per_proposal=all(r.get('planned_prefix_steps')==1 for r in track),
            strict_case_interface_enabled=config['case']['extras'].get('maximum_plan_steps')==1,
            explicitly_causal_case=config['case']['extras'].get('noise_forecast_mode')=='causal')
    report=dict(passed=all(checks.values()),checks=checks,actual_Track_QP_rows=len(track),
        actual_logged_noise_samples=len(observed),sigma_N=sigma_N,seed=seed,
        decision_scope='strict one-actual-tick causal planning' if require_causal else 'individual sample alignment only; forecast scope separately qualified',
        maximum_injection_identity_error_N=max(errors,default=0.),
        empirical_noise_RMS_N=float(np.sqrt(np.mean(np.asarray(observed)**2))) if observed else None,
        observed_sensor_age_range_s=[min(ages),max(ages)] if ages else None,
        missing_rows=missing,future_rows=future,
        scope='saved actual admitted controller ticks; physical native ledger parity audited separately by shared core')
    _write(folder/'sensor_audit.json',report);return report


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--axis',choices=('all','speed','noise','mismatch'),default='all')
    p.add_argument('--mismatch-parameter',choices=('friction','stiffness'),default='friction')
    p.add_argument('--screen-only',action='store_true');p.add_argument('--track-s',type=float,default=.24)
    p.add_argument('--phases',default='0,7.5');p.add_argument('--seed-list',default='17,29')
    p.add_argument('--ramp-s',type=float,default=.05);p.add_argument('--hold-s',type=float,default=.10)
    p.add_argument('--onset-delay-s',type=float,default=.02)
    p.add_argument('--noise-sigmas',default='0,.1,.3,.6')
    p.add_argument('--noise-forecast-mode',choices=('causal','known_tape'),default='causal',
        help='causal replans exactly one actual tick; known_tape is a labeled deterministic forecast diagnostic')
    p.add_argument('--source-cache-root',type=Path,help='Reuse hash-verified complete controlled source records, never an evolving run')
    a=p.parse_args(argv);a.out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    frozen=a.out/'sources_at_start';frozen.mkdir();source_manifest={}
    # Archive the full local package, including opt-in caller edits outside
    # Stage10.  This is local source provenance, never printed or uploaded.
    for path in sorted(Path(__file__).parent.glob('*.py')):
        target=frozen/path.name;shutil.copyfile(path,target)
        source_manifest[path.name]=dict(sha256=hashlib.sha256(target.read_bytes()).hexdigest(),bytes=target.stat().st_size)
    _write(a.out/'source_manifest.json',source_manifest)
    from .stage10_stress_core import prepare_sources,run_applied_case
    from .stage10_stress_inputs import StressCase
    from .stage9_study import configured_rounds
    config=configured_rounds();offsets=tuple(float(x) for x in a.phases.split(','))
    pulse=dict(ramp_s=a.ramp_s,hold_s=a.hold_s,onset_delay_s=a.onset_delay_s)
    source_sets={};rows=[];scopes=[]
    def sources(speed=1.,friction=1.,stiffness=1.):
        key=(speed,friction,stiffness)
        if key not in source_sets:
            matched=None
            if a.source_cache_root:
                from .stage10_stress_core import load_source
                for index in sorted(a.source_cache_root.glob('**/sources.json')):
                    candidates=json.loads(index.read_text()).get('sources',[])
                    if (len(candidates)==len(offsets) and all(
                        r.get('extras',{}).get('model_axis',{}).get('speed_multiplier')==speed
                        and r.get('extras',{}).get('model_axis',{}).get('friction_multiplier')==friction
                        and r.get('extras',{}).get('model_axis',{}).get('normal_stiffness_multiplier',1.)==stiffness
                        and abs(r['extras'].get('source_nominal_offset_s',np.inf)-offset)<1e-12
                        for r,offset in zip(candidates,offsets))):
                        for record in candidates:load_source(record)
                        matched=candidates;break
            source_sets[key]=(matched if matched is not None else prepare_sources(
                a.out/f'sources_v{speed:g}_mu{friction:g}_k{stiffness:g}',config=config,offsets_s=offsets,
                source_builder=source_builder(speed,friction,stiffness)))
        return source_sets[key]
    jobs=[]
    if a.axis in ('all','speed'):
        for speed in (.5,1.,1.5,2.):
            for record in sources(speed):
                jobs.append(('speed',record,StressCase(f'speed_{speed:g}x_p{record["phase_index"]}',
                    magnitude_N=.2,track_s=a.track_s,phase_index=record['phase_index'],
                    extras=dict(speed_multiplier=speed),**pulse),None))
    if a.axis in ('all','mismatch'):
        for factor in (.6,.8,1.,1.2,1.4):
            parameter=a.mismatch_parameter
            for record in sources(friction=factor if parameter=='friction' else 1.,stiffness=factor if parameter=='stiffness' else 1.):
                jobs.append(('mismatch',record,StressCase(f'{parameter}_{factor:g}x_p{record["phase_index"]}',
                    magnitude_N=.2,track_s=a.track_s,phase_index=record['phase_index'],
                    extras=dict(mismatch_parameter=parameter,plant_multiplier=factor,predictor_multiplier=1.),**pulse),None))
    if a.axis in ('all','noise'):
        sigmas=tuple(float(x) for x in a.noise_sigmas.split(','))
        for sigma in sigmas:
            for seed in tuple(int(x) for x in a.seed_list.split(',')):
                for record in sources():
                    extra=dict(normal_sensor_noise=dict(sigma_N=sigma,seed=seed),noise_forecast_mode=a.noise_forecast_mode)
                    if a.noise_forecast_mode=='causal':extra['maximum_plan_steps']=1
                    jobs.append(('noise',record,StressCase(f'noise_{sigma:g}N_seed{seed}_p{record["phase_index"]}',
                        magnitude_N=.2,track_s=a.track_s,phase_index=record['phase_index'],
                        extras=extra,**pulse),normal_sensor_adapter))
        scopes=[dict(sensor_scope(s,int(seed)),forecast_mode=a.noise_forecast_mode) for s in sigmas for seed in a.seed_list.split(',')]
    _write(a.out/'configuration.json',dict(source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        argv=vars(a),config=asdict(config),jobs=[dict(axis=ax,case=asdict(c)) for ax,_,c,_ in jobs],
        sensor_scopes=scopes,credits='zero verified lower bound',scope='finite short native original-plant certified probes; not robust deployment'))
    for axis,record,case,adapter in jobs:
        folder=a.out/case.case_id
        if a.screen_only:
            from .stage10_stress_core import screen_case
            result=screen_case(record,case,folder,config=config)
        else:
            result=run_applied_case(record,case,folder,config=config,
                predictor_factory=frozen_contact_predictor,nominal_adapter=adapter)
        rows.append(dict(axis=axis,case_id=case.case_id,result=result))
        _write(a.out/'progress.json',dict(completed=len(rows),total=len(jobs),rows=rows,wall_seconds=perf_counter()-began))
        print(json.dumps(dict(case_id=case.case_id,axis=axis,completed=len(rows),total=len(jobs))),flush=True)
    _write(a.out/'results.json',dict(rows=rows,wall_seconds=perf_counter()-began,finished=True))
    export_index(a.out,rows)


if __name__=='__main__':main()
