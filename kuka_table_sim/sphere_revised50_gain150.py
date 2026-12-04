"""One missing cold Revised50 gain-matched run; inherited runtime unchanged."""
from __future__ import annotations
import argparse,copy,json,os,platform,subprocess,sys
from pathlib import Path
import numpy as np
import mujoco
from . import sphere_common_hz as hz

ROOT=hz.ROOT
METHOD='revised50_D150_500_1000'


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    if a.out.exists():raise FileExistsError(a.out)
    c=json.loads(a.config.read_text());old=json.loads((a.reference/'CONFIG.json').read_text())
    changed={k for k in c if c[k]!=old[k]}
    if set(c)!=set(old) or changed!={'d_normal_Ns_m','d_tangent_Ns_m'}:raise ValueError('only two D fields may change')
    if any(old[k]!=400. or c[k]!=150. for k in changed):raise ValueError('expected D400 to D150')
    if c['speed_m_s']!=.0125 or c['QP_enabled'] or c['Brake_enabled']:raise ValueError('scenario mismatch')
    source=json.loads((a.reference/'SOURCE.json').read_text())
    for rel,want in source['files'].items():
        if hz.sw.rt.sha(ROOT/rel)!=want:raise ValueError('inherited source drift: '+rel)
    old_case=json.loads((a.reference/'revised50_500_1000/CONFIG.json').read_text())
    expected=copy.deepcopy(c);expected.update(method=METHOD,outer_rate_hz=500,inner_rate_hz=500,physics_rate_hz=1000,tank_enabled=False)
    if set(expected)!=set(old_case) or {k for k in expected if expected[k]!=old_case[k]}!=changed|{'method'}:raise ValueError('resolved condition drift')
    common=json.loads((a.reference/'COMMON_INITIAL.json').read_text());initial=json.loads((a.reference/'revised50_500_1000/INITIAL.json').read_text())
    fs=os.statvfs(ROOT);free=fs.f_bavail*fs.f_frsize
    if free<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('storage preflight')
    a.out.mkdir(parents=True);hz.sw.rt.write(a.out/'CONFIG.json',c);hz.sw.rt.write(a.out/'COMMON_INITIAL.json',common)
    hz.sw.rt.write(a.out/'SCENARIO.json',dict(method=METHOD,new_physics_trajectories=1,duration_s=60,
        reference=str(a.reference.resolve()),changed_config={k:dict(old=old[k],new=c[k]) for k in sorted(changed)},
        runtime='unchanged sphere_common_hz.run_case non-author branch',normal_force_action='record_only',retries=0))
    files={**source['files'],str(Path(__file__).relative_to(ROOT)):hz.sw.rt.sha(Path(__file__)),str(a.config.resolve().relative_to(ROOT)):hz.sw.rt.sha(a.config)}
    hz.sw.rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        runtime_commit=source['runtime_commit'],reference_run_commit=source['commit'],files=files,
        reference_source_SHA=hz.sw.rt.sha(a.reference/'SOURCE.json'),pid=os.getpid(),
        pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=sys.argv,
        python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__,free_before_bytes=free))
    hz.sw.rt.write(a.out/'STATUS.json',dict(state='RUNNING',method=METHOD))
    print('START',METHOD,'D_normal',c['d_normal_Ns_m'],'D_tangent',c['d_tangent_Ns_m'],flush=True)
    result=hz.run_case(c,METHOD,a.out/METHOD,common,initial)
    hz.sw.rt.write(a.out/'STATUS.json',dict(state='CLOSED',physics_trajectories=1,results=[result]))
    print('CLOSED',METHOD,result['status'],result['accepted_native'],result['first_failure'],flush=True)
    return 0 if result['status']=='COMPLETE' else 2


if __name__=='__main__':raise SystemExit(main())
