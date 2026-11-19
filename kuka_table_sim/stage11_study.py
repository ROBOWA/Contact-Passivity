"""Opt-in conservative-gravity, physical-link4 three-round native study.

Full missions use controlled HOME entry. Components explicitly re-admit their
declared3J/8mJ at an archived actual physical/controller state; no in-run reset.
"""
import argparse,hashlib,json,shutil,subprocess
from dataclasses import dataclass,replace,asdict
from pathlib import Path
import mujoco
import numpy as np
from .stage10_enhanced import EnhancedConfig
from . import stage9_study as runner
from .stage11_proximal import make_episode
from .demo_hands import CompositeHand
from .demo_runtime import RuntimeContactLedger
from .dual_ledger import LedgerConfig
from .energy_state import HybridSnapshot
from .circular_reference import make_circle_sim
from .paid_recovery import PaidRecovery,RecoveryConfig
from .dual_fast_step import model_signature


@dataclass(frozen=True)
class GravityProximalConfig(EnhancedConfig):
    controller_accounting: str='gravity_settled'
    gravity_reference_z: float=-.55
    human_body: str='link4'
    human_local: tuple=(.0035663333701911916,.036660331846798816,.11215833317286493)
    human_surface_normal_local: tuple=(.040201133628837815,.16956727681715078,.9846983332410856)
    medium_direction_policy: str='null_inward'
    medium_direction_world: tuple=(0.,1.,0.)
    medium_opposition_fraction: float=0.
    medium_K_N_m: float=100.
    medium_D_Ns_m: float=3.
    medium_cross_offset_m: float=.020
    medium_anchor_kind: str='linear'
    medium_anchor_follow_fraction: float=1.
    medium_anchor_retreat_m: float=0.
    medium_ramp_s: float=.2
    medium_hold_s: float=.4
    component_anchor_path: str | None=None
    maximum_s: float=95.
    input_variant: str='physical-link4-gravity-settled-known-hand'


def initialize(config,out):
    if config.component_anchor_path:
        path=Path(config.component_anchor_path);entry=HybridSnapshot.load(path)
        sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
        sim.initialization_scope='COMPONENT fresh3J/8mJ admission at archived actual physical/controller state; fresh supervisor/dwell/cert; no in-run assignment'
        sim.stage9_entry_metadata=dict(anchor=str(path.resolve()),anchor_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            original_saved_controller_account_energy_J=float(entry.energy),new_declared_available_E_J=config.b_E0_J,
            scope=sim.initialization_scope)
    else:
        sim,_=runner.initialize(config)
        sim.initialization_scope='controlled HOME-to-200mm circle then explicit3J/8mJ gravity-settled mission admission; no in-run reset'
    program=CompositeHand((),body=config.human_body,local=config.human_local)
    paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
        no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,
        eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    cfg=LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,1.+config.b_E_cap_J,config.H_cap_J,
        config.controller_accounting,config.gravity_reference_z)
    obs=RuntimeContactLedger(sim,cfg,paid,program);sim.power_observer=obs;sim.disturbance=obs.human.apply
    out=Path(out);model_path=out/'native_model.mjb';mujoco.mj_saveModel(sim.model,str(model_path),None)
    runner.write(out/'native_model.json',dict(path=str(model_path.resolve()),sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
        model_signature=model_signature(sim.model),gravity=sim.model.opt.gravity,body_gravcomp=sim.model.body_gravcomp,
        controller_accounting=config.controller_accounting,gravity_reference_z=config.gravity_reference_z))
    geometry=Path('results/stage11_gravity_proximal_20261119/geometry/anchor_geometry_v3.json')
    runner.write(out/'human_contact_site.json',dict(body=config.human_body,local_m=config.human_local,
        surface_normal_local=config.human_surface_normal_local if config.human_body=='link4' else None,
        geometry_audit=str(geometry.resolve()) if config.human_body=='link4' else None,
        geometry_audit_sha256=hashlib.sha256(geometry.read_bytes()).hexdigest() if config.human_body=='link4' and geometry.exists() else None,
        scope=('fixed body-local link4 point on exposed visual mesh triangle; native collision envelope conservative and separate'
               if config.human_body=='link4' else 'original Stage10 known link5 material point retained for cross-link comparison; no new surface-normal claim')))
    return sim,program


def protocol_summary(out,raw,config,component):
    """Stage9 requires E termination; this protocol also allows healthy horizon."""
    out=Path(out)
    if (out/'summary.json').exists():shutil.copyfile(out/'summary.json',out/'stage9_summary.json')
    checks=raw.get('checks',{});hard=raw.get('prefix_verified',False)
    rounds=json.loads((out/'rounds.json').read_text()) if (out/'rounds.json').exists() else []
    requested=len(config.episode_names);actual=sum(bool(r.get('actual_gate_pass')) for r in rounds)
    terminal=bool(raw.get('terminal_latched'))
    reached=float(raw.get('duration_s',0.))>=config.maximum_s-1e-8 or terminal
    all_rounds=actual==requested
    result=dict(raw,controller_accounting=config.controller_accounting,
        physical_actuator_work_J=raw.get('controller_work_J'),
        gravity_settlement_scope=('actual native signedUg_end−Ug_start once beforecaps; task/robot verified credits unchangedzero'
            if config.controller_accounting=='gravity_settled' else
            'legacy whole actual actuator work; no gravitational exchange enters this diagnostic account'),
        component=bool(component),protocol_completed=bool(not component and raw.get('first_failure') is None and hard and all_rounds and reached),
        requested_observation_s=config.maximum_s,actual_gated_rounds=actual,requested_gated_rounds=requested,
        E_terminal_required=False,finite_horizon_scope='natural actual guard if reached; otherwise healthy declared observation with verified joint continuation')
    if (out/'physical_log.npz').exists():
        with np.load(out/'physical_log.npz') as a:
            if 'delta_U_g_J' in a:
                result.update(signed_gravity_exchange_J=float(a['delta_U_g_J'].sum()),
                    controller_residual_work_J=float(a['W_E_debit_J'].sum()),
                    residual_rate_min_max_W=[float(a['P_E_residual'].min()),float(a['P_E_residual'].max())],
                    instantaneousG_minus_discreteUg_work_J=float((a['P_g_instantaneous']*.00025-a['delta_U_g_J']).sum()))
    result['completed']=result['protocol_completed']
    result['passed']=bool(result['protocol_completed'] if not component else hard and raw.get('first_failure') is None)
    runner.write(out/'summary.json',result);runner.write(out/'stage11_summary.json',result)
    runner.write(out/'checkpoint.json',dict(status='complete_finite_protocol' if result['passed'] else 'verified_component_or_failed_prefix',
        passed=result['passed'],component=bool(component),protocol_completed=result['protocol_completed'],first_failure=result.get('first_failure')))
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--anchor',type=Path);p.add_argument('--shadow',action='store_true')
    p.add_argument('--body',choices=('link4','link5'),default='link4');p.add_argument('--site-index',type=int,default=0)
    p.add_argument('--K',type=float,default=100.);p.add_argument('--D',type=float,default=3.)
    p.add_argument('--offset-mm',type=float,default=20.);p.add_argument('--ramp',type=float,default=.2);p.add_argument('--hold',type=float,default=.4)
    p.add_argument('--policy',choices=('null_inward','radial','opposition','world'),default='null_inward')
    p.add_argument('--direction',type=float,nargs=3,default=(0.,1.,0.));p.add_argument('--opposition-fraction',type=float,default=0.)
    p.add_argument('--follow',type=float,default=1.);p.add_argument('--maximum-s',type=float);p.add_argument('--episode',choices=('medium','strong'),default='medium')
    p.add_argument('--retreat-mm',type=float,default=0.)
    p.add_argument('--strong-scale',type=float,default=1.);p.add_argument('--accounting',choices=('gravity_settled','actuator_work'),default='gravity_settled')
    a=p.parse_args(argv);geometry=json.loads(Path('results/stage11_gravity_proximal_20261119/geometry/anchor_geometry_v3.json').read_text())
    site=geometry['candidates'][a.site_index]
    c=GravityProximalConfig(controller_accounting=a.accounting,human_body=a.body,
        human_local=tuple(site['local_m']) if a.body=='link4' else (0.,.04,.12),
        human_surface_normal_local=tuple(site['normal_local']),medium_K_N_m=a.K,medium_D_Ns_m=a.D,
        medium_cross_offset_m=a.offset_mm*.001,medium_direction_policy=a.policy,medium_direction_world=tuple(a.direction),
        medium_opposition_fraction=a.opposition_fraction,medium_ramp_s=a.ramp,medium_hold_s=a.hold,
        medium_anchor_follow_fraction=a.follow,medium_anchor_retreat_m=a.retreat_mm*.001,strong_strength_scale=a.strong_scale)
    if a.anchor:
        c=replace(c,component_anchor_path=str(a.anchor.resolve()),episode_names=() if a.shadow else (a.episode,),
            medium_start_s=.301,strong_start_s=.301,maximum_s=a.maximum_s if a.maximum_s is not None else 2.)
    elif a.shadow:raise ValueError('shadow requires an explicit same-start component anchor')
    elif a.maximum_s is not None:c=replace(c,maximum_s=a.maximum_s)
    sources=a.out.with_name(a.out.name+'_sources');sources.mkdir(parents=True,exist_ok=False);hashes={}
    for f in Path(__file__).parent.glob('*.py'):
        shutil.copyfile(f,sources/f.name);hashes[f.name]=hashlib.sha256(f.read_bytes()).hexdigest()
    runner.write(a.out.with_name(a.out.name+'_invocation.json'),dict(config=asdict(c),executed_sources=str(sources.resolve()),source_sha256=hashes,
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),baseline_commit='310499699353c3b472eaa74711215950fd40965c',
        scope='matched component re-admission' if a.anchor else 'uninterrupted controlled-entry full mission',
        reproduction='python -m kuka_table_sim.stage11_study '+' '.join(__import__('sys').argv[1:])))
    raw=runner.run(a.out,c,initialize_fn=lambda cfg:initialize(cfg,a.out),episode_factory=make_episode)
    result=protocol_summary(a.out,raw,c,bool(a.anchor));print(json.dumps({k:result.get(k) for k in ('passed','component','protocol_completed','first_failure','duration_s','final_mode','minimum_balances_J','controller_residual_work_J')}))
    return 0 if result['passed'] else 2

if __name__=='__main__':raise SystemExit(main())
