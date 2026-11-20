"""Run C's opt-in field on the frozen current A three-push continuous recipe.

Only ownership/path/config plumbing and observational checkpoints adapt A's
runner. Its planar hand law, initial state, admission, accounting and policies
remain unchanged. Execution modules are the separately frozen A+C staging tree.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a'
EXEC=OUT/'execution'


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def adapted_source():
    source=(OUT/'frozen_A_recipe/run_scenario.py').read_text()
    substitutions=[
      ("from kuka_table_sim.stage13_study import GridConfig", "from kuka_table_sim.stage13_study import GridConfig\nfrom kuka_table_sim.force_field import ForceFieldConfig"),
      ("p.add_argument('--contact-policy-fixes'", "p.add_argument('--c-field',action='store_true');p.add_argument('--contact-policy-fixes'"),
      ("assert cwd.name=='track-failure'", "assert cwd.name=='track-compliance'"),
      ("assert head=='09ce00a528a7f326b489e076f538d1dd352319ed'", "assert head==os.environ['C_EXECUTION_WRAPPER_COMMIT']"),
      ("strip()=='track/failure'", "strip()=='track/compliance'"),
      ("source_hashes={str(f):sha(f) for f in Path('kuka_table_sim').glob('*.py')}", "source_hashes={'kuka_table_sim/'+f.name:sha(f) for f in (Path(__file__).resolve().parent/'kuka_table_sim').glob('*.py')}"),
      ("for f in Path('kuka_table_sim').glob('*.py'):", "for f in (Path(__file__).resolve().parent/'kuka_table_sim').glob('*.py'):"),
      ("cfg=GridConfig(**values)", "values['force_field']=ForceFieldConfig(enabled=a.c_field)\ncfg=GridConfig(**values)"),
      ("policy=dict(source_commit=head,", "policy=dict(source_A_commit='09ce00a528a7f326b489e076f538d1dd352319ed',source_C_field_commit='ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3',source_commit=head,"),
      ("hand=CompositeHand((),body=config.human_body,local=config.human_local)", "sim.controller.force_field_config=config.force_field\n hand=CompositeHand((),body=config.human_body,local=config.human_local)"),
    ]
    for old,new in substitutions:
        assert source.count(old)==1,(old,source.count(old));source=source.replace(old,new)
    # Save selected successfully executed sources only. No command or observer
    # state is changed by this hook, and no rejected branch is labeled actual.
    hook='''
import kuka_table_sim.stage9_study as _engine
from kuka_table_sim.continuous_demo import state as _state
from kuka_table_sim.demo_runtime import controller_state_hash as _controller_hash
_original_batch_commit=_engine.batch_commit
_captured=set()
def _recorded_commit(sim,cert,cursor,count,**kwargs):
 before=_state(sim);ob=sim.power_observer;start_rows=len(ob.rows)
 program=ob.known_hand;round_number=len(program.episodes)
 save=round_number not in _captured
 snapshot=HybridSnapshot.capture(sim,before.E_c,before.previous,ob.human.base) if save else None
 result=_original_batch_commit(sim,cert,cursor,count,**kwargs)
 actual=ob.rows[start_rows:]
 if save and any(np.linalg.norm(r['human_force'])>.1 for r in actual):
  folder=root/'executed_states';folder.mkdir(exist_ok=True)
  path=folder/f'round_{round_number}_active_source.npz'
  snapshot.save(path,B_H=before.B_H,E_min=before.E_min,E_cap=before.E_cap,H_cap=before.H_cap,q_home=sim.q_home)
  write(path.with_suffix('.json'),dict(actual_source_time_s=float(before.state[0]),actual_native_start_row=start_rows,
   actual_native_rows=len(actual),round_number=round_number,hand=program.to_dict(),snapshot_sha256=sha(path),
   scope='source of successfully committed actual interval; no rejected or imposed state'))
  _captured.add(round_number)
 return result
_engine.batch_commit=_recorded_commit
'''
    source=source.replace("raw=run(root/'run',cfg,initialize_fn=initialize,episode_factory=episode)",hook+"\nraw=run(root/'run',cfg,initialize_fn=initialize,episode_factory=episode)")
    return source


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--arm',choices=['ON','OFF'],default='ON')
    p.add_argument('--prepare-only',action='store_true');args=p.parse_args()
    source=adapted_source();target=EXEC/'run_c_recipe.py'
    if target.exists():assert target.read_text()==source
    else:target.write_text(source)
    if args.prepare_only:print('Prepared',target,sha(target));return
    frozen=json.loads((OUT/'EXECUTION_SOURCE.json').read_text())
    for name,expected in frozen['source_sha256'].items():assert sha(EXEC/name)==expected,name
    head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    branch=subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip();assert branch=='track/compliance'
    run=OUT/'runs'/args.arm
    if run.exists():raise FileExistsError(run)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONPATH=str(EXEC),C_EXECUTION_WRAPPER_COMMIT=head,
             MPLCONFIGDIR=str(OUT/'mplconfig'))
    command=[os.sys.executable,'-B',str(target),'--out',str(run),'--archive',str(OUT/'inputs/archive'),
             '--contact-policy-fixes','--task-credit-in-run']
    if args.arm=='ON':command.append('--c-field')
    (OUT/'runs').mkdir(exist_ok=True)
    invocation=dict(arm=args.arm,wrapper_commit=head,command=command,execution_source=frozen,
        deterministic=True,seed=None,scope='full continuous A current scenario; C field flag only per arm')
    (OUT/f'{args.arm}_INVOCATION.json').write_text(json.dumps(invocation,indent=2)+'\n')
    process=subprocess.Popen(command,cwd=ROOT,env=env)
    (OUT/f'{args.arm}_PROCESS.json').write_text(json.dumps(dict(pid=process.pid,state='running',invocation=f'{args.arm}_INVOCATION.json'),indent=2)+'\n')
    code=process.wait()
    for name,expected in frozen['source_sha256'].items():assert sha(EXEC/name)==expected,name
    (OUT/f'{args.arm}_PROCESS.json').write_text(json.dumps(dict(pid=process.pid,state='exited',exit_code=code),indent=2)+'\n')
    raise SystemExit(code)


if __name__=='__main__':main()
