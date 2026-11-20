"""Small opt-in matched site/direction grid: new actual native components.

No controller law/default, force bound, reserve margin or stored old evidence
is changed. Each distinct body/local port/input receives fresh admission.
"""
import argparse
from dataclasses import asdict,dataclass
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import shlex
import sys

import mujoco
import numpy as np

from .stage12_study import PlanarConfig,summarize
from .stage12_planar import make_episode
from .stage9_study import run,write
from .energy_state import HybridSnapshot
from .circular_reference import make_circle_sim
from .demo_hands import CompositeHand
from .demo_runtime import RuntimeContactLedger
from .dual_ledger import LedgerConfig
from .paid_recovery import PaidRecovery,RecoveryConfig
from .dual_fast_step import model_signature
from .current_experiment_policy import add_policy_arguments,policy_config_values
from .force_field import ForceFieldConfig


@dataclass(frozen=True)
class GridConfig(PlanarConfig):
    native_force_upper_advisory: bool=False
    contact_governor: bool=False
    c_full_3d: bool=False
    case_id: str='S4_D1'
    site_id: str='S4'
    direction_id: str='D1'
    phase_id: str='main'
    site_catalog_path: str=''
    shared_native_model: str=''
    maximum_s: float=1.65
    input_variant: str='stage13-matched-known-planar-material-port-grid'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def initialize(config,out):
    path=Path(config.component_anchor_path);entry=HybridSnapshot.load(path)
    with np.load(path,allow_pickle=False) as a:
        bh=float(a['B_H']);emin=float(a['E_min']);ecap=float(a['E_cap']);hcap=float(a['H_cap'])
    if float(entry.energy)-emin!=config.b_E0_J or bh!=config.B_H0_J or bh!=.008:
        raise ValueError('retain actual source banks and full8mJ human admission')
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    if config.contact_governor:
        from .contact_governor import ContactGovernedCircle
        sim.controller=ContactGovernedCircle.from_controller(sim.controller,float(sim.data.time))
    if config.force_field.enabled:sim.controller.force_field_config=config.force_field
    program=CompositeHand((),body=config.human_body,local=config.human_local)
    paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
        no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,
        eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(float(entry.energy),emin,bh,ecap,hcap,
        config.controller_accounting,config.gravity_reference_z,
        native_force_upper_advisory=config.native_force_upper_advisory),paid,program)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    out=Path(out);shared=Path(config.shared_native_model)
    native=mujoco.MjModel.from_binary_path(str(shared))
    if model_signature(sim.model)!=model_signature(native):raise ValueError('shared native model differs from actual plant')
    os.link(shared,out/'native_model.mjb')
    write(out/'native_model.json',dict(path=str((out/'native_model.mjb').resolve()),sha256=sha(shared),
        model_signature=model_signature(sim.model),shared_immutable_owned_model=str(shared.resolve()),
        gravity=sim.model.opt.gravity,body_gravcomp=sim.model.body_gravcomp))
    catalog=json.loads(Path(config.site_catalog_path).read_text());site=catalog['sites'][config.site_id]
    if site['body']!=config.human_body or not np.array_equal(site['local_m'],config.human_local):
        raise ValueError('catalog actual material point differs from actor')
    write(out/'human_contact_site.json',dict(site_id=config.site_id,body=config.human_body,
        local_m=config.human_local,surface_normal_local=config.human_surface_normal_local,
        geometry_audit=str(Path(config.site_catalog_path).resolve()),geometry_audit_sha256=sha(config.site_catalog_path),
        mesh_name=site['mesh_name'],geom_id=site['geom_id'],face_index=site['face_index'],
        visual_surface_ray_check=site['visual_surface_ray_check'],
        scope='actual fixed body-local exposed visual-mesh material point; native collision envelope separately audited; virtual bilateral '+('full-3D' if config.c_full_3d else 'planar')+' hand'))
    sim.initialization_scope=('Stage13 independent actual-source component: same physical/controller/previous-torque and source banks; '
        'new actual body/local actor+observer, fresh supervisor/dwell+paired certificate, no in-run reset')
    sim.stage9_entry_metadata=dict(case_id=config.case_id,site_id=config.site_id,direction_id=config.direction_id,
        phase_id=config.phase_id,anchor=str(path.resolve()),anchor_sha256=sha(path),
        source=json.loads(path.with_name('source.json').read_text()),actual_source_available_E_J=config.b_E0_J,
        actual_source_BH_J=bh,site_catalog_sha256=sha(config.site_catalog_path),scope=sim.initialization_scope)
    write(out/'case.json',dict(case_id=config.case_id,site_id=config.site_id,direction_id=config.direction_id,
        phase_id=config.phase_id,body=config.human_body,local_m=config.human_local,
        direction_world=config.planar_direction_world,config=asdict(config)))
    return sim,program


def prepare_plan(root):
    root=Path(root);root.mkdir(parents=True,exist_ok=True)
    catalog_path=root/'sites.json';sites=json.loads(catalog_path.read_text())['sites']
    source=Path('results/stage12_planar_no_force_floor_20261119/prior120_no_floor/inputs.json')
    reference=json.loads(source.read_text())[0]
    tangent=np.asarray(reference['reference_tangent_world'],float);radial=np.asarray(reference['reference_radial_world'],float)
    directions={'D1':-tangent,'D2':(-tangent-radial)/np.sqrt(2.),'D3':-radial}
    labels={'D1':'opposing task tangent','D2':'opposing+inward-radial oblique','D3':'inward radial / lateral'}
    main=Path('results/stage12_planar_no_force_floor_20261119/anchor_prethird/anchor.npz').resolve()
    other=Path('results/stage12_planar_no_force_floor_20261119/anchor_phase50_v2/anchor.npz').resolve()
    model=root/'shared_native_model.mjb'
    if not model.exists():shutil.copyfile('results/stage11_gravity_proximal_20261119/continuous_gravity_link4/native_model.mjb',model)
    cases=[]
    for sid in ('S3','S4','S5'):
        for did in ('D1','D2','D3'):
            cid=sid+'_'+did
            cases.append(dict(case_id=cid,site_id=sid,direction_id=did,direction_label=labels[did],
                phase_id='main',anchor=str(main),run_path=str((root/'runs'/cid).resolve()),
                site=sites[sid],direction_world=directions[did].tolist(),maximum_s=1.65))
    cases.append(dict(case_id='S4_D2_P50',site_id='S4',direction_id='D2',direction_label=labels['D2'],
        phase_id='phase50',anchor=str(other),run_path=str((root/'runs/S4_D2_P50').resolve()),
        site=sites['S4'],direction_world=directions['D2'].tolist(),maximum_s=1.65))
    plan=dict(schema='stage13-matched-grid-plan-v1',accepted_baseline='c2fecf8f1466804cd79e021b5d817acb6321d2df',
        cases=cases,site_catalog=str(catalog_path.resolve()),site_catalog_sha256=sha(catalog_path),
        shared_native_model=str(model.resolve()),model_sha256=sha(model),
        direction_basis=dict(source=str(source.resolve()),sha256=sha(source),time_s=reference['installed_s'],
            tangent=tangent.tolist(),radial=radial.tolist(),rule='COMMON frozen world vectors, no per-site flip or strength adjustment'),
        common_input=dict(K_N_m=120.,D_Ns_m=15.,offset_m=.01,ramp_s=.25,hold_s=.8,release_s=.25),
        nominal=dict(commanded_diameter_m=.2,force_target_N=10.,period_s=30.,
            Track_force_low_N=GridConfig().Track_force_low_N,tool_speed_m_s=GridConfig().tool_speed_m_s),
        phase_comparison='same S4 point and D2 WORLD vector/gains/window; actual source pose/phase/E differs, H8mJ remains identical')
    write(root/'plan.json',plan);return plan


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--plan',type=Path,default=Path('results/stage13_site_direction_20261119/plan.json'))
    p.add_argument('--prepare',action='store_true');p.add_argument('--case')
    p.add_argument('--out',type=Path,help='new case output path override; original plan/artifacts remain unchanged')
    p.add_argument('--contact-policy-fixes',action='store_true',help='A-only opt-in SEARCH reference and native-upper advisory; affine15 N retained; zero credits')
    p.add_argument('--maximum-s',type=float,help='explicit bounded observation duration override')
    p.add_argument('--c-force-field',action='store_true',help='C opt-in material-point velocity field at Level2; enables A policies')
    p.add_argument('--c-full-3d',action='store_true',help='C full-world 3D simulator fixture; preserves planar default')
    p.add_argument('--c-direction',type=float,nargs=3,help='explicit C full-3D world input direction')
    add_policy_arguments(p);a=p.parse_args(argv)
    if a.prepare:
        if a.out:p.error('--out is a case-run override, not a plan destination; use --plan for --prepare')
        plan=prepare_plan(a.plan.parent);print(json.dumps(dict(plan=str(a.plan.resolve()),cases=[c['case_id'] for c in plan['cases']])));return 0
    if not a.case:p.error('--case required')
    if (a.c_force_field or a.c_full_3d) and (a.tcp_speed_policy!='disabled' or a.keep_track_floor):
        p.error('C configuration requires disabled supplemental TCP gate and positive Track force floor')
    if a.c_direction is not None and not a.c_full_3d:p.error('--c-direction requires --c-full-3d')
    plan=json.loads(a.plan.read_text());case=next(c for c in plan['cases'] if c['case_id']==a.case)
    out=Path(case['run_path']) if a.out is None else a.out;site=case['site']
    if a.out is not None:case=dict(case,run_path=str(out.resolve()))
    with np.load(case['anchor'],allow_pickle=False) as z:be=float(z['energy'])-float(z['E_min']);bh=float(z['B_H'])
    config=GridConfig(case_id=case['case_id'],site_id=case['site_id'],direction_id=case['direction_id'],phase_id=case['phase_id'],
        native_force_upper_advisory=a.contact_policy_fixes or a.c_force_field or a.c_full_3d,
        contact_governor=a.contact_policy_fixes or a.c_force_field or a.c_full_3d,
        c_full_3d=a.c_full_3d,force_field=ForceFieldConfig(enabled=a.c_force_field),
        **policy_config_values(a),
        site_catalog_path=plan['site_catalog'],shared_native_model=plan['shared_native_model'],
        component_anchor_path=case['anchor'],b_E0_J=be,B_H0_J=bh,maximum_s=case['maximum_s'] if a.maximum_s is None else a.maximum_s,
        human_body=site['body'],human_local=tuple(site['local_m']),human_surface_normal_local=tuple(site['normal_local']),
        planar_direction_policy='world',planar_direction_world=tuple(a.c_direction or case['direction_world']))
    frozen=out.with_name(out.name+'_sources');frozen.mkdir(parents=True,exist_ok=False);hashes={}
    for f in Path(__file__).parent.glob('*.py'):
        shutil.copyfile(f,frozen/f.name);hashes[f.name]=sha(f)
    write(out.with_name(out.name+'_invocation.json'),dict(case=case,config=asdict(config),
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        executed_sources=str(frozen.resolve()),source_sha256=hashes,plan_sha256=sha(a.plan),
        reproduction='python -m kuka_table_sim.stage13_study '+shlex.join(sys.argv[1:] if argv is None else argv)))
    if a.c_full_3d:
        from .full3d_input import make_episode as episode_factory
    else:episode_factory=make_episode
    raw=run(out,config,initialize_fn=lambda cfg:initialize(cfg,out),episode_factory=episode_factory)
    result=summarize(out,raw,config)
    write(out/'stage13_summary.json',dict(result,case_id=a.case,site_id=case['site_id'],direction_id=case['direction_id'],
        phase_id=case['phase_id'],scope='new independent short actual native grid component; rendering active intervals only does not imply a continuous mission'))
    print(json.dumps({k:result.get(k) for k in ('passed','first_failure','duration_s','final_mode','minimum_balances_J','actual_H_guard_observed')}))
    return 0 if result['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
