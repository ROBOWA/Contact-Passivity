"""Opt-in oblique known-hand demo, reusing strict Stage9 dispatch/accounting.

Component probes re-admit a CAUSALLY reconstructed actual baseline state.
The full mission always starts from the original controlled HOME entry.
"""
import argparse,hashlib,json,shutil,subprocess
from dataclasses import dataclass,replace,asdict
from pathlib import Path
import mujoco
import numpy as np
from . import stage9_study as strict
from .spring_hand import QuinticAnchor,SmoothHandAnchor
from .demo_hands import CompositeHand
from .oracle_physics import HumanPort,restore_state
from .energy_state import HybridSnapshot
from .circular_reference import make_circle_sim
from .demo_runtime import RuntimeContactLedger
from .dual_ledger import LedgerConfig
from .paid_recovery import PaidRecovery,RecoveryConfig
from .demo_hand_calibration import LinearAnchor


@dataclass(frozen=True)
class EnhancedConfig(strict.RoundsConfig):
    include_yield_followup: bool=False
    # The moving oblique hand can keep driving the fixed damping law beyond
    # .64s.  These are additional verified policies, not a looser terminal set.
    brake_durations_s: tuple=(.08,.12,.16,.24,.32,.64,1.2,1.6)
    medium_K_N_m: float=120.
    medium_D_Ns_m: float=5.
    medium_opposition_offset_m: float=.004
    medium_cross_offset_m: float=.015
    medium_anchor_follow_fraction: float=1.
    medium_anchor_kind: str='quintic'
    medium_ramp_s: float=.2
    medium_hold_s: float=.6
    component_anchor_path: str | None=None
    input_variant: str='oblique_known_spring_anchor'


def enhanced_episode(sim,name,config):
    if name!='medium':return strict.make_episode(sim,name,config)
    data=mujoco.MjData(sim.model);restore_state(sim.model,data,strict.state(sim).state);mujoco.mj_step1(sim.model,data)
    port=HumanPort(sim.model,'link5',(0.,.04,.12));point,velocity,*_=port.sample(data,np.zeros(3))
    if np.linalg.norm(velocity)<1e-9:
        raise ValueError('oblique input requires a nonzero actual admitted material-point velocity')
    vhat=velocity/np.linalg.norm(velocity);phase=float(sim.controller.circle_phase)+sim.controller.circle.orientation_rad
    tangent=np.array([-np.sin(phase),np.cos(phase),0.]);radial=np.array([np.cos(phase),np.sin(phase),0.])
    cross=radial-(radial@vhat)*vhat
    if np.linalg.norm(cross)<1e-6:cross=np.cross(np.array([0.,0.,1.]),vhat)
    cross=cross/np.linalg.norm(cross)
    offset=-config.medium_opposition_offset_m*vhat+config.medium_cross_offset_m*cross
    start=float(data.time)+sim.timing.control_period;duration=2*config.medium_ramp_s+config.medium_hold_s
    initial=point+offset;final=initial+config.medium_anchor_follow_fraction*velocity*duration
    if config.medium_anchor_kind=='quintic':anchor=QuinticAnchor(initial,final,start,duration)
    elif config.medium_anchor_kind=='linear':anchor=LinearAnchor(initial,config.medium_anchor_follow_fraction*velocity,start,duration)
    else:raise ValueError('anchor kind must be quintic or linear')
    hand=SmoothHandAnchor(anchor,config.medium_K_N_m,config.medium_D_Ns_m,start=start,
        ramp=config.medium_ramp_s,hold=config.medium_hold_s,body=port.body_name,local=port.local)
    return hand,dict(name=name,time_s=start,end_s=hand.end,point=point,velocity=velocity,
        installed_s=float(data.time),anchor_state_sample_s=float(data.time),pending_install_delay_s=sim.timing.control_period,
        K=hand.K0,D=hand.D0,ramp_s=hand.ramp,hold_s=hand.hold,
        anchor=initial,anchor_final=final,anchor_duration_s=duration,
        body=port.body_name,local=port.local,reference_phase_rad=phase,
        reference_tangent_world=tangent,reference_radial_world=radial,
        onset_velocity_direction_world=vhat,cross_direction_world=cross,
        anchor_offset_world_m=offset,opposition_offset_m=config.medium_opposition_offset_m,
        cross_offset_m=config.medium_cross_offset_m,anchor_follow_fraction=config.medium_anchor_follow_fraction,
        anchor_kind=config.medium_anchor_kind,
        direction_scope='known C2 moving spring-damper anchor; actual force direction varies with measured point/velocity, not a constant wrench',
        strength_scope='K/D/offset are declared input settings; stronger claim requires measured force/progress/deviation')


def component_initialize(config):
    path=Path(config.component_anchor_path);entry=HybridSnapshot.load(path)
    with np.load(path) as z:BH=float(z['B_H']);Emin=float(z['E_min']);Ecap=float(z['E_cap']);Hcap=float(z['H_cap'])
    sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
    hand=CompositeHand(())
    paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
        no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(float(entry.energy),Emin,BH,Ecap,Hcap),paid,hand)
    sim.disturbance=sim.power_observer.human.apply
    sim.initialization_scope='component re-admission of actual baseline Track physical/controller/accounts; fresh same-start supervisor/contact timer/certificate; no in-run resets'
    sim.stage9_entry_metadata=dict(anchor=str(path.resolve()),anchor_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        source=json.loads(path.with_name('source.json').read_text()),scope=sim.initialization_scope)
    return sim,hand


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--anchor',type=Path);p.add_argument('--shadow',action='store_true')
    p.add_argument('--K',type=float,default=120.);p.add_argument('--D',type=float,default=5.)
    p.add_argument('--opposition-mm',type=float,default=4.);p.add_argument('--cross-mm',type=float,default=15.)
    p.add_argument('--follow',type=float,default=1.);p.add_argument('--ramp',type=float,default=.2);p.add_argument('--hold',type=float,default=.6)
    p.add_argument('--anchor-kind',choices=('quintic','linear'),default='quintic')
    p.add_argument('--maximum-s',type=float);a=p.parse_args(argv)
    c=EnhancedConfig(medium_K_N_m=a.K,medium_D_Ns_m=a.D,medium_opposition_offset_m=a.opposition_mm*.001,
        medium_cross_offset_m=a.cross_mm*.001,medium_anchor_follow_fraction=a.follow,
        medium_ramp_s=a.ramp,medium_hold_s=a.hold,medium_anchor_kind=a.anchor_kind)
    if a.anchor:
        with np.load(a.anchor) as z:initial_bE=float(z['energy'])-float(z['E_min'])
        c=replace(c,component_anchor_path=str(a.anchor.resolve()),b_E0_J=initial_bE,episode_names=() if a.shadow else ('medium',),
            medium_start_s=.301,maximum_s=1.6 if a.maximum_s is None else a.maximum_s)
    elif a.shadow:raise ValueError('a matched shadow requires an explicit component anchor')
    elif a.maximum_s is not None:c=replace(c,maximum_s=a.maximum_s)
    sources=a.out.with_name(a.out.name+'_sources');sources.mkdir(parents=True,exist_ok=False)
    hashes={}
    for f in Path(__file__).parent.glob('*.py'):shutil.copyfile(f,sources/f.name);hashes[f.name]=hashlib.sha256(f.read_bytes()).hexdigest()
    strict.write(a.out.with_name(a.out.name+'_invocation.json'),dict(config=asdict(c),executed_sources=str(sources.resolve()),source_sha256=hashes,
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),baseline_commit='3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67',
        scope='matched no-human component shadow' if a.shadow else 'component actual closed-loop probe' if a.anchor else 'uninterrupted enhanced full mission',
        reproduction='python -m kuka_table_sim.stage10_enhanced '+' '.join(__import__('sys').argv[1:])))
    result=strict.run(a.out,c,initialize_fn=component_initialize if a.anchor else None,episode_factory=enhanced_episode)
    return 0 if result.get('passed') or a.anchor and result.get('prefix_verified') else 2

if __name__=='__main__':raise SystemExit(main())
