"""Stage8 enlarged, phase-aligned continuous run (offline native simulation).

The legacy scenario remains ``python -m kuka_table_sim.continuous_demo``.
No state from a recovery diagnostic is inserted into this full run.
"""
import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import subprocess
import shutil

from .continuous_demo import DemoConfig, run


def enlarged_config(scale=1.25, *, maximum_s=90., policy='verified_capture'):
    from .stage8_circle import prepare_enlarged_entry
    from .stage3_supervised_study import prepare_entry
    old, _, _ = prepare_entry()
    new, _, _ = prepare_enlarged_entry(scale)
    old_phase = float(old.controller.circle_phase)
    new_phase = float(new.controller.circle_phase)
    old_w = 2*__import__('math').pi/old.controller.circle.period_s
    new_w = 2*__import__('math').pi/new.controller.circle.period_s
    # Same nominal reference phase at each onset. Individual push time profiles
    # (duration/ramp/hold/K/D/local point) are unchanged by this clock mapping.
    original = DemoConfig()
    mapped = {key: (old_phase+old_w*getattr(original, key)-new_phase)/new_w
              for key in ('weak_start_s', 'medium_start_s', 'strong_start_s')}
    config = replace(original, circle_scale=scale, recovery_policy=policy,
                     maximum_s=maximum_s, **mapped)
    return config, dict(old_phase_rad=old_phase, new_phase_rad=new_phase,
        old_initial_time_s=float(old.data.time), new_initial_time_s=float(new.data.time),
        old_circle=asdict(old.controller.circle), new_circle=asdict(new.controller.circle),
        old_reference_origin_m=old.controller.x_ref.tolist(),
        new_reference_origin_m=new.controller.x_ref.tolist(),
        original_onset_offsets_s={k:getattr(original,k) for k in mapped},
        mapped_onset_offsets_s=mapped,
        rule='(old_initial_phase + old_omega*old_offset - new_initial_phase)/new_omega; actual fast dispatch rounded upward to next tick',
        unchanged_push_parameters=['K','D','offset','local point','ramp','hold','anchor template'],
        scope='reference phase alignment; actual velocities and link anchor positions recomputed from actual simulated geometry at each onset')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--scale',type=float,default=1.25)
    p.add_argument('--maximum-s',type=float,default=90.)
    p.add_argument('--recovery-policy',default='verified_capture')
    p.add_argument('--stop-after-recovery',action='store_true')
    a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    config,alignment=enlarged_config(a.scale,maximum_s=a.maximum_s,policy=a.recovery_policy)
    # Adjacent provenance exists even when initialization/certification fails.
    provenance=a.out.with_name(a.out.name+'_invocation.json')
    source=Path(__file__)
    sources=a.out.with_name(a.out.name+'_sources')
    sources.mkdir(parents=True,exist_ok=False)
    source_hashes={}
    for path in source.parent.glob('*.py'):
        shutil.copyfile(path,sources/path.name)
        source_hashes[path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
    provenance.write_text(json.dumps(dict(config=asdict(config),alignment=alignment,
        code_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        driver_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        executed_sources=str(sources),source_sha256=source_hashes,
        initial_state='new continuous controlled warm-up; no diagnostic anchor or in-run reset'),indent=2)+'\n')
    result=run(a.out,config,stop_after_recovery=a.stop_after_recovery)
    return 0 if result.get('passed') else 2


if __name__=='__main__':raise SystemExit(main())
