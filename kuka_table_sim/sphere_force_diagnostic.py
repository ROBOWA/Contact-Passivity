"""One cold Amanhoud sphere run; only the 15 N reaction limit is observational.

The original plant, commands, sensor/FT gate, single tank, IK, clocks, torque
limits and all other guards are reused. This is a tracking diagnostic, not a
pass of the original force-limit acceptance. No closed physical postchecker
which rejects the deliberately observed force exceedance is invoked.
"""
from __future__ import annotations
import argparse,ast,hashlib,json,os,platform,subprocess,sys
from pathlib import Path
import numpy as np
import mujoco
from . import sphere_wiping as sw

ROOT=sw.ROOT
FROZEN='dd108f67351543644059942179aefcd79c450f6f'


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--reference',type=Path,required=True)
    args=ap.parse_args()
    if args.out.exists():raise FileExistsError(args.out)
    old=json.loads((args.reference/'SOURCE.json').read_text())
    if old['commit']!=FROZEN:raise ValueError('wrong frozen reference')
    for rel,want in old['files'].items():
        if rel not in ['kuka_table_sim/sphere_wiping.py','kuka_table_sim/revised_ds_experiment.py']:
            if sw.rt.sha(ROOT/rel)!=want:raise ValueError('source drift: '+rel)
    # All frozen module-level controller/geometry/IK functions are byte/AST bound.
    old_sw=subprocess.check_output(['git','show',FROZEN+':kuka_table_sim/sphere_wiping.py'],cwd=ROOT,text=True)
    now_sw=(ROOT/'kuka_table_sim/sphere_wiping.py').read_text()
    def protected(s):
        return {n.name:ast.dump(n,include_attributes=False) for n in ast.parse(s).body
                if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name!='run_case'}
    if protected(old_sw)!=protected(now_sw):raise ValueError('frozen sphere controller/geometry drift')
    c=json.loads((args.reference/'CONFIG.json').read_text())
    cfg=ROOT/'configs/sphere_wiping_20261203.json'
    if cfg.read_bytes()!=(args.reference/'CONFIG.json').read_bytes():raise ValueError('base config drift')
    if c['duration_s']!=60. or c['native_dt_s']!=.00025 or c['Fn_hard_N']!=15.:raise ValueError('fixed bounds drift')
    fs=os.statvfs(ROOT);free=fs.f_bavail*fs.f_frsize
    if free<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('insufficient storage')
    args.out.mkdir(parents=True)
    sw.rt.write(args.out/'CONFIG.json',c)
    sw.rt.write(args.out/'POLICY.json',dict(schema='C-sphere-force-observation-v1',
        normal_force_limit_N=15.,normal_force_action='record_only',all_other_guards='unchanged',
        original_acceptance_pass=False,reference=str(args.reference.resolve()),duration_s=60.,
        native_limit=240000,revised_reference_reused=True,free_before_bytes=free))
    paths=[ROOT/rel for rel in old['files']]+[Path(__file__)]
    sw.rt.write(args.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        frozen_controller_commit=FROZEN,files={str(p.relative_to(ROOT)):sw.rt.sha(p) for p in paths},
        pid=os.getpid(),pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),
        argv=sys.argv,python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__,
        original_source_SHA=sw.rt.sha(args.reference/'SOURCE.json')))
    sw.rt.write(args.out/'STATUS.json',dict(state='STARTING',physics_run_calls=0))
    common=sw.make_common_initial(c);sw.rt.write(args.out/'COMMON_INITIAL.json',common)
    common=json.loads((args.out/'COMMON_INITIAL.json').read_text())
    old_common=json.loads((args.reference/'COMMON_INITIAL.json').read_text())
    if common!=old_common:raise ValueError('cold IK/common initial mismatch')
    sw.rt.write(args.out/'STATUS.json',dict(state='RUNNING',physics_run_calls=1))
    print('START one Amanhoud cold sphere diagnostic; 15N record-only; other guards unchanged',flush=True)
    result=sw.run_case(c,'amanhoud_200_500',args.out/'amanhoud_200_500',common,normal_force_record_only=True)
    sw.rt.write(args.out/'STATUS.json',dict(state='CLOSED',physics_run_calls=1,results=[result]))
    print('CLOSED',result['status'],result['accepted_native'],None if result['first_failure'] is None else result['first_failure']['reason'],flush=True)
    return 0 if result['status']=='COMPLETE' else 2


if __name__=='__main__':raise SystemExit(main())
