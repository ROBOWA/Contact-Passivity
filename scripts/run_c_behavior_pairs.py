"""Four bounded C-only native runs, two processes maximum, pinned source/input.

--prepare freezes inputs/configs and exact source. --run launches four cases
without changing source. Worker records only successfully committed snapshots.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from time import perf_counter


ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/behavior_pairs'
A=Path('/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_contact_policy_fixes')
PIN='7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96'


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,v):Path(p).write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
def head():return subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
def assigned():
    assert Path.cwd().resolve()==ROOT and ROOT.name=='track-compliance'
    assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='track/compliance'
    subprocess.run(['git','merge-base','--is-ancestor',PIN,'HEAD'],check=True)


def prepare():
    from kuka_table_sim.force_field import ForceFieldConfig
    from kuka_table_sim.stage13_study import GridConfig
    import numpy as np
    assert not subprocess.check_output(['git','status','--porcelain=v1'],text=True)
    assert json.loads((A/'COMMIT.json').read_text())['commit']==PIN
    manifest=json.loads((A/'ARTIFACTS.json').read_text())['files']
    index=A/'matched_final/sources.json';assert sha(index)==manifest['matched_final/sources.json']['sha256']
    copies=json.loads(index.read_text());assets=OUT/'inputs';assets.mkdir(exist_ok=False)
    inputs=[]
    for name in ['native_model.mjb','sites.json','S4_D1/anchor.npz','S4_D1/source.json','S3_D3/anchor.npz','S3_D3/source.json']:
        source=A/'matched_final/inputs'/name;target=assets/name;target.parent.mkdir(exist_ok=True)
        evidence=manifest.get(str(source.relative_to(A)))
        if evidence is None:evidence=next(v for v in copies.values() if isinstance(v,dict) and v.get('copy')==str(source))
        assert sha(source)==evidence['sha256']
        shutil.copyfile(source,target);assert sha(target)==sha(source)
        inputs.append(dict(source=str(source),copy=str(target),sha256=sha(target)))
    frozen=OUT/'frozen_source';frozen.mkdir(exist_ok=False)
    sources={}
    for p in sorted((ROOT/'kuka_table_sim').glob('*.py')):
        shutil.copyfile(p,frozen/p.name);sources['kuka_table_sim/'+p.name]=sha(p)
    shutil.copyfile(__file__,frozen/Path(__file__).name);sources['scripts/'+Path(__file__).name]=sha(__file__)
    sites=json.loads((assets/'sites.json').read_text())['sites'];runs=[]
    for pair,site_id,source_id,direction in [('S4_oblique','S4','S4_D1',(1.,-2.,3.)),('S3_normal','S3','S3_D3',(0.,0.,1.))]:
        site=sites[site_id]
        with np.load(assets/source_id/'anchor.npz',allow_pickle=False) as z:
            be=float(z['energy'])-float(z['E_min']);bh=float(z['B_H'])
        for enabled in [False,True]:
            key=pair+('_ON' if enabled else '_OFF')
            cfg=GridConfig(case_id=key,site_id=site_id,direction_id=pair,phase_id='A-frozen-main',
                force_field=ForceFieldConfig(enabled=enabled),c_full_3d=True,
                contact_governor=True,native_force_upper_advisory=True,
                tool_speed_m_s=None,Track_force_low_N=None,include_yield_followup=False,
                component_anchor_path=str(assets/source_id/'anchor.npz'),site_catalog_path=str(assets/'sites.json'),
                shared_native_model=str(assets/'native_model.mjb'),human_body=site['body'],
                human_local=tuple(site['local_m']),human_surface_normal_local=tuple(site['normal_local']),
                b_E0_J=be,B_H0_J=bh,maximum_s=2.,
                planar_direction_policy='world',planar_direction_world=direction,
                planar_K_N_m=120.,planar_D_Ns_m=15.,planar_offset_m=.01,
                planar_ramp_s=.25,planar_hold_s=.8,
                input_variant='C-full-3D-paired-law-slow-envelope')
            runs.append(dict(key=key,pair=pair,enabled=enabled,config=asdict(cfg),
                out=str(OUT/'runs'/key),source_id=source_id,config_sha256=hashlib.sha256(json.dumps(asdict(cfg),sort_keys=True).encode()).hexdigest()))
    for pair in ['S4_oblique','S3_normal']:
        configs=[dict(r['config']) for r in runs if r['pair']==pair]
        for c in configs:c.pop('force_field');c.pop('case_id')
        assert configs[0]==configs[1]
    write(OUT/'PLAN.json',dict(source_commit=head(),integrated_A=PIN,checkpoint1='4742f3484cc3e72c6cb715c7b6abd0775036d38c',
        seed=None,deterministic=True,timeout_s=900.,maximum_concurrent_processes=2,
        sources=sources,inputs=inputs,runs=runs,
        scope='new C 3D paired hand laws, not A planar data; default C weight/gain; no priority/budget changes'))


def assert_source(plan):
    assert head()==plan['source_commit']
    assert not subprocess.check_output(['git','status','--porcelain=v1'],text=True)
    assert all(sha(ROOT/n)==s for n,s in plan['sources'].items())


def worker(plan,key):
    from kuka_table_sim.force_field import ForceFieldConfig
    from kuka_table_sim.stage13_study import GridConfig,initialize
    from kuka_table_sim.stage9_study import run
    from kuka_table_sim.full3d_input import make_episode
    from kuka_table_sim.energy_state import HybridSnapshot
    from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
    import kuka_table_sim.demo_runtime as runtime
    assert_source(plan);record=next(r for r in plan['runs'] if r['key']==key)
    values=dict(record['config']);values['force_field']=ForceFieldConfig(**values['force_field']);cfg=GridConfig(**values)
    out=Path(record['out']);captures=OUT/'executed_states'/key;captures.mkdir(parents=True,exist_ok=False)
    original=runtime.commit_batch;captured=[];t0=None
    thresholds=(.34,.7,1.3)
    def commit(prepared,**kwargs):
        nonlocal t0
        sim=prepared.sim;s=FastSnapshot.capture(sim,sim.power_observer.ledger)
        if t0 is None:t0=float(sim.data.time)
        capture=record['enabled'] and len(captured)<3 and float(sim.data.time)-t0>=thresholds[len(captured)]
        if capture:
            snapshot=HybridSnapshot.capture(sim,s.E_c,s.previous,sim.power_observer.human.base)
            info=dict(time_s=float(sim.data.time),relative_s=float(sim.data.time)-t0,
                source_snapshot_sha256=snapshot_signature(s),mode=prepared.policy_modes[0],phase=prepared.cert.phases[prepared.cursor],
                command_Nm=prepared.cert.commands[prepared.cursor].tolist(),
                successor_snapshot_sha256=snapshot_signature(prepared.cert.snapshots[prepared.cursor+1]),
                native_certificate_feasible=prepared.cert.feasible,
                objective=json.loads(prepared.cert.objective_records[prepared.cursor]) if prepared.cursor<len(prepared.cert.objective_records) else None,
                hand=sim.power_observer.known_hand.to_dict(),limits=asdict(prepared.cert._prefix_replay.limits),config=asdict(cfg))
        result=original(prepared,**kwargs)
        if capture:
            path=captures/f'state_{len(captured)}.npz'
            snapshot.save(path,B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap,q_home=sim.q_home)
            info.update(path=str(path),sha256=sha(path),actual_committed=True,
                committed_native_rows=len(result.native_rows),bit_identical=result.metadata['all_native_prefixes_bit_identical'])
            captured.append(info);write(captures/'states.json',captured)
        return result
    runtime.commit_batch=commit
    started=perf_counter()
    summary=run(out,cfg,initialize_fn=lambda c:initialize(c,out),episode_factory=make_episode)
    assert_source(plan)
    write(out/'EXECUTION.json',dict(source_commit=head(),source_hashes=plan['sources'],config_sha256=record['config_sha256'],
        deterministic=True,seed=None,wall_s=perf_counter()-started,finished=True,
        summary_prefix_verified=summary.get('prefix_verified',False),summary_failure=summary.get('first_failure'),
        observation_scope='finite observation; runner full-mission passed is a separate field'))
    print(json.dumps(dict(key=key,prefix_verified=summary.get('prefix_verified'),failure=summary.get('first_failure'),
        end_time_s=summary.get('end_time_s'),final_mode=summary.get('final_mode'))),flush=True)


def launch(plan):
    assert_source(plan);logs=ROOT/'results/track-compliance/logs';(OUT/'runs').mkdir(exist_ok=False)
    def run_one(record):
        key=record['key'];cmd=[sys.executable,'-B',str(Path(__file__).resolve()),'--worker',key]
        log=logs/('behavior_pairs_'+key+'.log');started=perf_counter()
        status=dict(key=key,command=cmd,log=str(log),timeout_s=plan['timeout_s'])
        with log.open('w') as stream:
            try:
                r=subprocess.run(cmd,cwd=ROOT,env=dict(os.environ,PYTHONPATH=str(ROOT),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'),
                    stdout=stream,stderr=subprocess.STDOUT,timeout=plan['timeout_s'])
                status.update(exit_code=r.returncode,timed_out=False)
            except subprocess.TimeoutExpired:status.update(exit_code=None,timed_out=True)
        status['wall_s']=perf_counter()-started;write(OUT/(key+'_process.json'),status)
        print(json.dumps(status),flush=True);return status
    with ThreadPoolExecutor(max_workers=2) as pool:statuses=list(pool.map(run_one,plan['runs']))
    write(OUT/'process_results.json',statuses);assert_source(plan)
    return int(any(r['exit_code']!=0 for r in statuses))


def main():
    assigned();p=argparse.ArgumentParser();p.add_argument('--prepare',action='store_true');p.add_argument('--run',action='store_true');p.add_argument('--worker')
    a=p.parse_args()
    if a.prepare:prepare();return 0
    plan=json.loads((OUT/'PLAN.json').read_text())
    if a.worker:worker(plan,a.worker);return 0
    if a.run:return launch(plan)
    p.error('select --prepare, --run or --worker')


if __name__=='__main__':raise SystemExit(main())
