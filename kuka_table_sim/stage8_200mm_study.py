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


def exact_config(primary_brake_ms=80,available_capacity_J=None,maximum_s=90.,brake_strategy='joint_quintic'):
    config,alignment=enlarged_config(5.)
    period=alignment['new_circle']['period_s']
    assert alignment['new_circle']['radius_m']==.100 and period==30.
    keys=('weak_start_s','medium_start_s','strong_start_s')
    mapped={key:getattr(config,key)-period for key in keys}
    if primary_brake_ms not in (80,120):raise ValueError('declared 80 or 120 ms primary strategy required')
    durations=(.08,.12,.16,.24,.32) if primary_brake_ms==80 else (.12,.08,.16,.24,.32)
    config=replace(config,**mapped,brake_durations_s=durations,
        b_E_cap_J=available_capacity_J,maximum_s=maximum_s,brake_strategy=brake_strategy)
    alignment['original_two_turn_onset_offsets_s']=alignment['original_onset_offsets_s']
    alignment['original_onset_offsets_s']={key:value-6. for key,value in alignment['original_onset_offsets_s'].items()}
    alignment['mapped_onset_offsets_s']=mapped
    alignment['nominal_turns_before_weak_planned']=1
    alignment['removed_nominal_turns']=1
    alignment['primary_brake_ms']=primary_brake_ms
    alignment['brake_strategy']=brake_strategy
    alignment['brake_policy_scope']='Ordered fully verified same-quintic candidates; 120 ms primary is the declared contact/slew handoff refinement, not a guard-margin change.'
    alignment['budget_scope']='Initial bE=3 J/BH=4.2mJ; controller upper capacity is independently configured and retains only actual returned energy. Nominal sizing is diagnostic, never admission.'
    return config,alignment


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--primary-brake-ms',type=int,choices=(80,120),default=80)
    p.add_argument('--available-capacity-J',type=float,default=None)
    p.add_argument('--maximum-s',type=float,default=90.)
    p.add_argument('--brake-strategy',choices=('joint_quintic','yield_damping'),default='joint_quintic')
    a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    config,alignment=exact_config(a.primary_brake_ms,a.available_capacity_J,a.maximum_s,a.brake_strategy)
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
    # The shared historical runner reports a two-turn generic demo. This
    # scenario explicitly schedules one turn; finalize ONLY reporting after
    # all physical and event checks, preserving the generic report and data.
    if (a.out/'summary.json').is_file():
        from .stage8_one_lap_summary import finalize_stage8_one_lap_summary
        result=finalize_stage8_one_lap_summary(a.out)
        print(json.dumps(dict(stage8_one_lap_scope_pass=result.get('passed',False),
            report_only_adjustment='authorized_one_lap_reporting' in result),sort_keys=True))
    return 0 if result.get('passed') else 2


if __name__=='__main__':raise SystemExit(main())
