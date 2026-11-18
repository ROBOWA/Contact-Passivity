"""Exact 200 mm native supervisor run with unchanged 3 J available budget.

One 30 s nominal turn is scheduled before the old-equivalent weak phase.
Actual raw guards may terminate earlier; no hypothetical circle is dispatched.
"""
import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

from .continuous_demo import run
from .stage8_study import enlarged_config


def exact_config(primary_brake_ms=80):
    config,alignment=enlarged_config(5.)
    period=alignment['new_circle']['period_s']
    assert alignment['new_circle']['radius_m']==.100 and period==30.
    keys=('weak_start_s','medium_start_s','strong_start_s')
    mapped={key:getattr(config,key)-period for key in keys}
    if primary_brake_ms not in (80,120):raise ValueError('declared 80 or 120 ms primary strategy required')
    durations=(.08,.12,.16,.24,.32) if primary_brake_ms==80 else (.12,.08,.16,.24,.32)
    config=replace(config,**mapped,brake_durations_s=durations)
    alignment['original_two_turn_onset_offsets_s']=alignment['original_onset_offsets_s']
    alignment['original_onset_offsets_s']={key:value-6. for key,value in alignment['original_onset_offsets_s'].items()}
    alignment['mapped_onset_offsets_s']=mapped
    alignment['nominal_turns_before_weak_planned']=1
    alignment['removed_nominal_turns']=1
    alignment['primary_brake_ms']=primary_brake_ms
    alignment['brake_policy_scope']='Ordered fully verified same-quintic candidates; 120 ms primary is the declared contact/slew handoff refinement, not a guard-margin change.'
    alignment['budget_scope']='Original bE=3 J/Ecap=4 J; nominal measurement lap is not an admission. Raw guard may precede first scheduled push.'
    return config,alignment


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--primary-brake-ms',type=int,choices=(80,120),default=80)
    a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    config,alignment=exact_config(a.primary_brake_ms)
    sources=a.out.with_name(a.out.name+'_sources');sources.mkdir(parents=True,exist_ok=False)
    hashes={}
    for path in Path(__file__).parent.glob('*.py'):
        shutil.copyfile(path,sources/path.name);hashes[path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
    a.out.with_name(a.out.name+'_invocation.json').write_text(json.dumps(dict(
        config=asdict(config),alignment=alignment,executed_sources=str(sources),source_sha256=hashes,
        code_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        bridge_receipt='278dfb37-e2c8-4419-82e7-dac94242495a',
        initial_state='actual controlled original-centre radius100mm entry; no in-run reset',
        scope='finite deterministic native simulation; no 200mm full-event success inferred from smaller circles'),indent=2)+'\n')
    result=run(a.out,config)
    return 0 if result.get('passed') else 2


if __name__=='__main__':raise SystemExit(main())
