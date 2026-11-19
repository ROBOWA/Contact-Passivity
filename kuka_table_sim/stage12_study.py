"""Opt-in short native planar-push/no-Track-force-floor components.

Actual Stage11 physical/controller/settled banks are causally reconstructed;
each independent trial freshly certifies its changed input/limits and waits a
new .300s inactive dwell. No historical trace is relabeled as a new execution.
"""
import argparse
from dataclasses import asdict,dataclass,replace
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import shlex
import sys

import numpy as np

from .stage11_study import GravityProximalConfig,initialize as base_initialize
from .stage12_planar import make_episode,PRIOR_STRONG_DIRECTION_WORLD
from .stage9_study import run,write
from .current_experiment_policy import (CURRENT_TRACK_FORCE_FLOOR_N,
    CURRENT_TCP_SPEED_LIMIT_M_S,add_policy_arguments,policy_config_values)


@dataclass(frozen=True)
class PlanarConfig(GravityProximalConfig):
    Track_force_low_N: float | None=CURRENT_TRACK_FORCE_FLOOR_N
    tool_speed_m_s: float | None=CURRENT_TCP_SPEED_LIMIT_M_S
    episode_names: tuple=('strong',)
    strong_start_s: float=.301
    maximum_s: float=7.
    planar_direction_policy: str='prior_strong'
    planar_prior_direction_world: tuple=PRIOR_STRONG_DIRECTION_WORLD
    planar_direction_world: tuple=(1.,0.,0.)
    planar_inward_preference: bool=False
    planar_K_N_m: float=120.
    planar_D_Ns_m: float=15.
    planar_offset_m: float=.01
    planar_ramp_s: float=.25
    planar_hold_s: float=.8
    planar_anchor_follow_fraction: float=0.
    planar_anchor_kind: str='quintic'
    input_variant: str='stage12-known-planar-link4-KV-no-Track-force-floor'


def initialize(config,out):
    from .energy_state import HybridSnapshot
    path=Path(config.component_anchor_path);entry=HybridSnapshot.load(path)
    with np.load(path,allow_pickle=False) as a:
        bh=float(a['B_H']);emin=float(a['E_min'])
    if float(entry.energy)-emin!=config.b_E0_J or bh!=config.B_H0_J:
        raise ValueError('component must retain actual source settled banks')
    if bh!=config.H_cap_J or bh!=.008:raise ValueError('source must actually have full8mJ H')
    sim,program=base_initialize(config,out)
    sim.initialization_scope=('Stage12 independent COMPONENT re-admission of actual Stage11 physical/controller/previous-applied-torque '
        'and SAME settled banks; fresh supervisor, inactive dwell and changed-limit/input joint certification; no in-run reset')
    sim.stage9_entry_metadata.update(scope=sim.initialization_scope,
        actual_seed_available_E_J=config.b_E0_J,actual_seed_BH_J=config.B_H0_J,
        source=json.loads(path.with_name('source.json').read_text()),
        requested_Track_force_lower_N=config.Track_force_low_N,
        original_controller_target_N=10.,commanded_diameter_m=.2)
    return sim,program


def summarize(out,raw,config):
    out=Path(out)
    if (out/'summary.json').exists():shutil.copyfile(out/'summary.json',out/'legacy_runner_summary.json')
    events=json.loads((out/'events.json').read_text()) if (out/'events.json').exists() else []
    inputs=json.loads((out/'inputs.json').read_text()) if (out/'inputs.json').exists() else []
    h=[e for e in events if e.get('kind')=='human_guard_brake']
    failures=[e for e in events if e.get('kind')=='candidate_failure']
    steps=raw.get('actual_native_rows',0);prefix=bool(raw.get('prefix_verified',False))
    ended=bool(inputs and float(raw.get('end_time_s',0.))>=max(e['end_s'] for e in inputs)-1e-9)
    result=dict(raw,schema='stage12-actual-short-component-v1',
        component=True,completed_full_mission=False,experiment_prefix_valid=bool(prefix and raw.get('first_failure') is None),
        passed=bool(prefix and raw.get('first_failure') is None),input_window_completed=ended,
        actual_H_guard_observed=bool(h),first_H_guard=h[0] if h else None,
        candidate_failure_events=failures,Track_force_low_N=config.Track_force_low_N,
        actual_source_available_E_J=config.b_E0_J,actual_source_BH_J=config.B_H0_J,
        scope='new actually applied native closed-loop component with fresh changed-input/limit certificate; H guard is an observed outcome, not a forced acceptance condition')
    if steps:
        with np.load(out/'physical_log.npz',allow_pickle=False) as a:
            result.update(actual_actuator_work_J=float(a['P_a'].sum()*.00025),
                signed_gravity_exchange_J=float(a['delta_U_g_J'].sum()),
                controller_residual_work_J=float(a['W_E_debit_J'].sum()),
                controller_accounting='gravity_settled')
    write(out/'summary.json',result);write(out/'stage12_summary.json',result)
    write(out/'checkpoint.json',dict(status='actual_component_complete' if result['passed'] else 'failed_component_retained',
        passed=result['passed'],actual_H_guard_observed=bool(h),first_failure=result.get('first_failure'),
        input_window_completed=ended))
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--anchor',type=Path,default=Path('results/stage12_planar_no_force_floor_20261119/anchor_prethird/anchor.npz'))
    p.add_argument('--policy',choices=('prior_strong','opposition','tangent','radial','world'),default='prior_strong')
    p.add_argument('--direction',type=float,nargs=3,default=(1.,0.,0.));p.add_argument('--inward-preference',action='store_true')
    p.add_argument('--K',type=float,default=120.);p.add_argument('--D',type=float,default=15.)
    p.add_argument('--offset-mm',type=float,default=10.);p.add_argument('--ramp',type=float,default=.25);p.add_argument('--hold',type=float,default=.8)
    p.add_argument('--follow',type=float,default=0.);p.add_argument('--maximum-s',type=float,default=7.)
    add_policy_arguments(p);a=p.parse_args(argv)
    with np.load(a.anchor,allow_pickle=False) as z:
        be=float(z['energy'])-float(z['E_min']);bh=float(z['B_H'])
    config=PlanarConfig(component_anchor_path=str(a.anchor.resolve()),b_E0_J=be,B_H0_J=bh,
        **policy_config_values(a),
        planar_direction_policy=a.policy,planar_direction_world=tuple(a.direction),planar_inward_preference=a.inward_preference,
        planar_K_N_m=a.K,planar_D_Ns_m=a.D,planar_offset_m=a.offset_mm*.001,
        planar_ramp_s=a.ramp,planar_hold_s=a.hold,planar_anchor_follow_fraction=a.follow,maximum_s=a.maximum_s)
    frozen=a.out.with_name(a.out.name+'_sources');frozen.mkdir(parents=True,exist_ok=False);hashes={}
    for f in Path(__file__).parent.glob('*.py'):
        shutil.copyfile(f,frozen/f.name);hashes[f.name]=hashlib.sha256(f.read_bytes()).hexdigest()
    write(a.out.with_name(a.out.name+'_invocation.json'),dict(config=asdict(config),source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        accepted_baseline='b0aeed63a90d861d4d25dd37088f5b04c7d6e539',executed_sources=str(frozen.resolve()),source_sha256=hashes,
        reproduction='python -m kuka_table_sim.stage12_study '+shlex.join(sys.argv[1:] if argv is None else argv)))
    raw=run(a.out,config,initialize_fn=lambda cfg:initialize(cfg,a.out),episode_factory=make_episode)
    result=summarize(a.out,raw,config)
    print(json.dumps({k:result.get(k) for k in ('passed','actual_H_guard_observed','first_H_guard','first_failure','duration_s','final_mode','minimum_balances_J')}))
    return 0 if result['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
