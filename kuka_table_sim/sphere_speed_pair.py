"""One paired12.5mm/s scenario using the byte-identical1k/500Hz runtime."""
from __future__ import annotations
import argparse,hashlib,json,os,platform,subprocess,sys
from pathlib import Path
import numpy as np
import mujoco
from . import sphere_common_hz as hz

ROOT=hz.ROOT


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    if a.out.exists():raise FileExistsError(a.out)
    old=json.loads((a.reference/'CONFIG.json').read_text());c=json.loads(a.config.read_text())
    assert set(old)==set(c) and {k for k in c if c[k]!=old[k]}=={'speed_m_s'}
    assert old['speed_m_s']==.01 and c['speed_m_s']==.0125
    oldsource=json.loads((a.reference/'SOURCE.json').read_text())
    for rel,want in oldsource['files'].items():
        if hz.sw.rt.sha(ROOT/rel)!=want:raise ValueError('paired runtime/source drift: '+rel)
    common=json.loads((a.reference/'COMMON_INITIAL.json').read_text())
    reference_initial=json.loads((a.reference/hz.METHODS[0]/'INITIAL.json').read_text())
    assert reference_initial==json.loads((a.reference/hz.METHODS[1]/'INITIAL.json').read_text())
    measured_old=sum(p.stat().st_blocks*512 for p in a.reference.rglob('*') if p.is_file())
    projection=256*1024*1024
    fs=os.statvfs(ROOT);free=fs.f_bavail*fs.f_frsize
    if free<projection+c['minimum_remaining_free_bytes']:raise RuntimeError('observed-schema storage forecast plus unchanged reserve fails')
    a.out.mkdir(parents=True);hz.sw.rt.write(a.out/'CONFIG.json',c);hz.sw.rt.write(a.out/'COMMON_INITIAL.json',common)
    hz.sw.rt.write(a.out/'RUN_PLAN.json',dict(speed_m_s=.0125,physics_runs=2,duration_s_each=60,native_dt_s=.001,control_dt_s=.002,
        changed_controller_config_paths=['speed_m_s'],full_native_schema_unchanged=True,observed_old_allocated_bytes=measured_old,
        conservative_new_log_projection_bytes=projection,unchanged_runtime_free_reserve_bytes=c['minimum_remaining_free_bytes'],free_before_bytes=free,
        storage_note='Operational forecast uses measured same-schema runs; original config forecast metadata retained. All runtime physical/storage guards unchanged.',
        reference=str(a.reference.resolve()),normal_force_action='record_only',other_guards='unchanged',
        speed_coupling='Amanhoud scales normalized geometry including approach/radial/tangent; revised changes tangent scalar and direction-dependent FF while radial gain is unchanged.'))
    paths=[Path(__file__),a.config.resolve()]+[ROOT/p for p in oldsource['files']]
    hz.sw.rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        runtime_commit=oldsource['commit'],files={str(p.relative_to(ROOT)):hz.sw.rt.sha(p) for p in dict.fromkeys(paths)},
        reference_source_SHA=hz.sw.rt.sha(a.reference/'SOURCE.json'),pid=os.getpid(),
        pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=sys.argv,
        python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__))
    results=[]
    for name in hz.METHODS:
        hz.sw.rt.write(a.out/'STATUS.json',dict(state='RUNNING',next_method=name,results=results))
        print('START',name,'speed_m_s',c['speed_m_s'],flush=True)
        res=hz.run_case(c,name,a.out/name,common,reference_initial);results.append(res)
        print('CLOSED',name,res['status'],res['accepted_native'],None if res['first_failure'] is None else res['first_failure']['reason'],flush=True)
    hz.sw.rt.write(a.out/'STATUS.json',dict(state='CLOSED',physics_trajectories=len(results),results=results))
    return 0 if all(x['status']=='COMPLETE' for x in results) else 2


if __name__=='__main__':raise SystemExit(main())
