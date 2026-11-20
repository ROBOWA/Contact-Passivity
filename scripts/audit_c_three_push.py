"""Read actual continuous three-push results; no closed-loop simulation calls."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

import mujoco
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a'
A=Path('/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage11_three_pushes_updated_09ce00a')
DT=.00025


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def plain(x):
    if isinstance(x,np.ndarray):return plain(x.tolist())
    if isinstance(x,np.generic):return plain(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    if isinstance(x,dict):return {k:plain(v) for k,v in x.items()}
    if isinstance(x,(tuple,list)):return [plain(v) for v in x]
    return x
def write(p,v):p.write_text(json.dumps(plain(v),indent=2,allow_nan=False)+'\n')
def read(p):return json.loads(p.read_text())


def freeze_off():
    assert (A/'engine_result.json').exists(),'A closed-loop run has not finished'
    scenario=read(A/'scenario.json');assert scenario['source_commit']=='09ce00a528a7f326b489e076f538d1dd352319ed'
    assert sha(A/'scenario.json')==sha(OUT/'frozen_A_recipe/scenario.json')
    assert sha(A/'run_scenario.py')==sha(OUT/'frozen_A_recipe/run_scenario.py')
    for name,expected in scenario['executed_source_sha256'].items():
        assert sha(A/'executed_sources'/Path(name).name)==expected
        blob=subprocess.check_output(['git','show',scenario['source_commit']+':'+name],cwd=ROOT)
        assert hashlib.sha256(blob).hexdigest()==expected
    target=OUT/'runs/OFF'
    if target.exists():
        for name,record in read(OUT/'OFF_REUSE.json')['copied_files'].items():assert sha(target/name)==record['sha256']
        print('OFF already frozen');return
    pending=OUT/'runs/OFF.copying';pending.mkdir();(pending/'run').mkdir()
    records={};references={}
    for source in sorted((A/'run').iterdir()):
        if not source.is_file():continue
        # Future-only large proofs stay at their original immutable paths;
        # all ACTUAL rows/config/history/model/inputs needed for audit are copied.
        if source.name.startswith(('task_credit_post_','recovery_planned_')) and source.suffix=='.npz':
            references[str(source)]=dict(bytes=source.stat().st_size,sha256=sha(source));continue
        before=sha(source);dest=pending/'run'/source.name;shutil.copyfile(source,dest)
        assert sha(source)==sha(dest)==before
        records['run/'+source.name]=dict(bytes=dest.stat().st_size,sha256=before)
    for name in ['scenario.json','engine_result.json']:
        shutil.copyfile(A/name,pending/name);assert sha(A/name)==sha(pending/name)
        records[name]=dict(bytes=(pending/name).stat().st_size,sha256=sha(pending/name))
    pending.rename(target)
    write(OUT/'OFF_REUSE.json',dict(source_A=str(A),source_commit=scenario['source_commit'],
        reused_actual_completed_run=True,copied_files=records,referenced_future_proofs=references,
        scope='original exact A current result is field OFF; no duplicated full OFF closed-loop run'))
    print('Frozen A OFF',len(records),'files')


def load(arm):
    path=OUT/'runs'/arm/'run';raw=dict(np.load(path/'physical_log.npz',allow_pickle=False))
    ticks=read(path/'ticks.json');inputs=read(path/'inputs.json');cfg=read(path/'config.json')['config']
    summary=read(path/'summary_engine.json') if (path/'summary_engine.json').exists() else read(path/'summary.json')
    assert len(raw['t'])==4*len(ticks)
    modes=np.repeat([r['mode'] for r in ticks],4)
    force=raw['human_force'];norm=np.linalg.norm(force,axis=1)
    unit=np.divide(force,norm[:,None],out=np.zeros_like(force),where=norm[:,None]>0)
    parallel=np.einsum('ij,ij->i',unit,raw['human_velocity'])
    u=np.clip((norm-.1)/.9,0,1);activation=u**3*(10-15*u+6*u*u)
    gain=np.divide(activation*.04*np.tanh(.01*norm/.04),norm,out=np.zeros_like(norm),where=norm>0)
    target=gain[:,None]*force
    identity=float(abs(raw['p_H']+np.einsum('ij,ij->i',force,raw['human_velocity'])).max());assert identity<1e-12
    assert np.max(abs(force[:,2]))<1e-12,'A planar input law must remain planar'
    transfers=read(path/'transfers.json');paid=sum(r['delta_J'] for r in transfers)
    credit=float(raw['c_T'].sum()*DT);initial=np.load(path/'initial.npz',allow_pickle=False)
    E0=float(initial['energy']);H0=float(initial['B_H'])
    closure_E=float(raw['E_c'][-1]-E0+raw['P_a'].sum()*DT-raw['delta_U_g_J'].sum()+raw['spill_E_J'].sum()+paid-credit)
    closure_H=float(raw['B_H'][-1]-H0+raw['p_H'].sum()*DT+raw['spill_H_J'].sum()-paid)
    assert max(abs(closure_E),abs(closure_H))<1e-8,(arm,closure_E,closure_H)
    model=mujoco.MjModel.from_binary_path(str(path/'native_model.mjb'));data=mujoco.MjData(model)
    data.qpos[:]=raw['q_end'][-1];mujoco.mj_kinematics(model,data)
    body=model.body(cfg['human_body']).id
    endpoint=data.xpos[body]+data.xmat[body].reshape(3,3)@cfg['human_local']
    point_all=np.vstack((raw['human_point'],endpoint))
    actual_active_records=[]
    if arm=='ON':
        from kuka_table_sim.force_field import ForceFieldConfig,ForceObservation,validate_record
        for k,row in enumerate(ticks):
            obj=row.get('qp',{}).get('objective')
            if obj and obj['field']['active']:
                i=4*k;sample=ForceObservation(float(raw['t'][i]),cfg['human_body'],tuple(cfg['human_local']),tuple(force[i]),'simulated_current_force')
                validate_record(obj,ForceFieldConfig(enabled=True),sample,obj['snapshot_sha256'],raw['tau_a'][i])
                actual_active_records.append(dict(t_s=float(raw['t'][i]),w_effective=obj['field']['w_effective'],mode=row['mode'],status=row['qp']['status']))
    np.savez_compressed(OUT/str('derived_'+arm+'.npz'),t=raw['t'],force=force,force_norm=norm,velocity=raw['human_velocity'],
        target=target,parallel=parallel,point=raw['human_point'],mode=modes,E=raw['b_E'],H=raw['B_H'],Fn=raw['task_force'][:,2],
        reference_phase=raw['reference_phase_rad'])
    return dict(arm=arm,path=path,a=raw,ticks=ticks,inputs=inputs,cfg=cfg,modes=modes,norm=norm,parallel=parallel,target=target,
        rounds=read(path/'rounds.json'),summary=summary,active_records=actual_active_records,point_all=point_all,
        accounting=dict(initial_E_c_J=E0,initial_H_J=H0,credited_task_J=credit,paid_E_to_H_J=paid,
            E_closure_J=closure_E,H_closure_J=closure_H,human_power_identity_max_W=identity,
            min_available_E_J=float(raw['b_E'].min()),min_H_mJ=float(raw['B_H'].min()*1000),max_table_Fn_N=float(raw['task_force'][:,2].max())))


def transitions(run,start,end):
    t=run['a']['t'];mode=run['modes'];ids=np.flatnonzero((t>=start-1e-9)&(t<end-1e-9))
    return [dict(time_s=float(t[i]),mode=str(mode[i])) for i in ids if i==ids[0] or mode[i]!=mode[i-1]] if len(ids) else []


def stats(run,mask,axis):
    a=run['a'];ids=np.flatnonzero(mask)
    if not len(ids):return dict(samples=0,duration_s=0.)
    active=mask&(run['norm']>1e-6);field=mask&(run['norm']>.1)
    ix=np.flatnonzero(active);increments=run['point_all'][ids+1]-run['point_all'][ids]
    result=dict(samples=len(ids),duration_s=len(ids)*DT,force_peak_N=float(run['norm'][ids].max()),
        applied_force_active_s=float(active.sum()*DT),field_above_deadband_s=float(field.sum()*DT),
        realized_force_direction_signed_travel_mm=float(run['parallel'][active].sum()*DT*1000),
        field_deadband_signed_travel_mm=float(run['parallel'][field].sum()*DT*1000),
        positive_direction_fraction=float(np.mean(run['parallel'][active]>0)) if len(ix) else None,
        above_0p1mm_s_fraction=float(np.mean(run['parallel'][active]>.0001)) if len(ix) else None,
        diagnostic_target_RMS_mm_s=float(np.sqrt(np.mean(np.sum((a['human_velocity'][active]-run['target'][active])**2,axis=1)))*1000) if len(ix) else None,
        fixed_axis_displacement_mm=float(increments.sum(axis=0)@axis*1000),
        point_displacement_world_mm=increments.sum(axis=0)*1000,
        peak_table_Fn_N=float(a['task_force'][ids,2].max()),over15_s=float(np.sum(a['task_force'][ids,2]>15)*DT),
        min_available_E_J=float(a['b_E'][ids].min()),min_H_mJ=float(a['B_H'][ids].min()*1000),
        reference_phase_advance_rad=float(a['reference_phase_rad'][ids[-1]]-a['reference_phase_rad'][ids[0]]),
        travel_by_actual_mode_mm={str(m):float(run['parallel'][active&(run['modes']==m)].sum()*DT*1000) for m in np.unique(run['modes'][ids])})
    return result


def push(run,name):
    ep=next((e for e in run['inputs'] if e['name']==name),None)
    if ep is None:return dict(name=name,reached=False,reason=run['summary'].get('first_failure') or 'not admitted before end of actual prefix')
    a=run['a'];t=a['t'];start,end=ep['time_s'],ep['end_s'];observed=float(a['t_end'][-1])
    axis=np.array(ep['anchor_final'])-ep['anchor'];axis[2]=0.
    if np.linalg.norm(axis)<1e-12:axis=np.array(ep['anchor_offset_world_m']);axis[2]=0.
    if np.linalg.norm(axis)<1e-12:axis=np.array([1.,0,0])
    axis=axis/np.linalg.norm(axis)
    nexts=[e['time_s'] for e in run['inputs'] if e['time_s']>start+1e-6];round_end=min(nexts+[observed])
    window=(t>=start-1e-9)&(t<min(end,observed)-1e-9)
    post=(t>=end-1e-9)&(t<round_end-1e-9)
    gate=next((g for g in run['rounds'] if g['name']==name),{})
    track=np.flatnonzero(post&(run['modes']=='Track'))
    resumed=np.flatnonzero(post&(run['modes']=='Track')&(a['reference_rate_rad_s']>.1))
    full=np.flatnonzero(post&(a['B_H_start']>=.008-1e-12))
    return dict(name=name,reached=True,start_s=start,protocol_end_s=end,actual_observed_end_s=min(end,observed),complete_interaction=observed>=end-1e-9,
        fixed_axis_world=axis,axis_definition='planar anchor displacement; fallback planar initial anchor offset; +X only if both zero',
        input=ep,admission=gate,interaction=stats(run,window,axis),round_including_recovery=stats(run,window|post,axis),
        post_release=stats(run,post,axis),mode_chronology=transitions(run,start,round_end),
        first_post_release_Track_s=float(t[track[0]]) if len(track) else None,
        first_post_release_Track_with_phase_rate_over0p1_s=float(t[resumed[0]]) if len(resumed) else None,
        first_post_release_full_H_s=float(t[full[0]]) if len(full) else None,
        actual_active_field_candidates=[r for r in run['active_records'] if start-1e-9<=r['t_s']<end-1e-9])


def compare(off,on,p0,p1):
    if not p0['reached'] or not p1['reached']:return dict(comparable=False,reason='one arm never reached this push')
    starts=[p0['start_s'],p1['start_s']];runs=[off,on];duration=min(p0['actual_observed_end_s']-starts[0],p1['actual_observed_end_s']-starts[1])
    # Independent onset alignment is explicit; identical .25ms relative grid.
    indices=[];exit_at=duration
    for r,start in zip(runs,starts):
        ids=np.flatnonzero((r['a']['t']>=start-1e-9)&(r['a']['t']<start+duration-1e-9));indices.append(ids)
        bad=ids[r['modes'][ids]!='Track']
        if len(bad):exit_at=min(exit_at,float(r['a']['t'][bad[0]]-start))
    n=min(len(ids) for ids in indices);relative=np.arange(n)*DT;common=relative<exit_at-1e-9
    active=[r['norm'][ids[:n]]>1e-6 for r,ids in zip(runs,indices)];intersection=common&active[0]&active[1]
    result=dict(comparable=True,alignment='each run relative to its OWN actual push onset; not identical absolute times/realized forces',
        common_Track_interval_relative_s=[0.,exit_at],common_Track_duration_s=float(common.sum()*DT),active_intersection_s=float(intersection.sum()*DT),arms={})
    for r,p,ids,own in zip(runs,[p0,p1],indices,active):
        masks={}
        for label,m in [('all_common_Track',common),('own_force_active_Track',common&own),('both_force_active_intersection_Track',intersection)]:
            mask=np.zeros(len(r['a']['t']),bool);mask[ids[:n][m]]=True;masks[label]=stats(r,mask,np.array(p['fixed_axis_world']))
        result['arms'][r['arm']]=masks
    return result


def audit():
    off,on=load('OFF'),load('ON');records={r['arm']:[push(r,n) for n in ['weak','medium','strong']] for r in [off,on]}
    comparisons={n:compare(off,on,records['OFF'][i],records['ON'][i]) for i,n in enumerate(['weak','medium','strong'])}
    result=dict(scope='two continuous actual histories; no reset or fabricated round; field OFF diagnostic target uses OFF actual current force',
        active_sample_definition='||actual human force||>1e-6N inside actual prescribed input window; field-active subset >.1N separately',
        arms={r['arm']:dict(summary=r['summary'],accounting=r['accounting'],pushes=records[r['arm']],actual_active_field_candidates=len(r['active_records'])) for r in [off,on]},
        common_Track=comparisons,source_hashes={r['arm']:{n:sha(r['path']/n) for n in ['physical_log.npz','ticks.json','inputs.json','rounds.json','config.json','initial.npz','native_model.mjb']} for r in [off,on]})
    write(OUT/'METRICS.json',result)
    flat=[]
    for arm in ['OFF','ON']:
        for p in records[arm]:
            m=p.get('interaction',{});full=p.get('round_including_recovery',{})
            flat.append(dict(arm=arm,push=p['name'],reached=p['reached'],start_s=p.get('start_s'),force_peak_N=m.get('force_peak_N'),
                force_active_s=m.get('applied_force_active_s'),signed_travel_mm=m.get('realized_force_direction_signed_travel_mm'),
                fixed_displacement_mm=m.get('fixed_axis_displacement_mm'),Fn_peak_with_post_N=full.get('peak_table_Fn_N'),
                min_E_with_post_J=full.get('min_available_E_J'),min_H_with_post_mJ=full.get('min_H_mJ'),Track_after_release_s=p.get('first_post_release_Track_s')))
    with (OUT/'TABLE.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    print(json.dumps(plain(flat),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--freeze-off',action='store_true');args=parser.parse_args()
    freeze_off() if args.freeze_off else audit()
