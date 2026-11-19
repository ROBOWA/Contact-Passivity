"""Production strategy regression on the exact audited active C8 boundary."""
from dataclasses import replace
from pathlib import Path
import hashlib,json
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig,AugmentedBrakeState
from kuka_table_sim.compliant_yield import requested_yield_torque
from kuka_table_sim.continuous_demo import DemoConfig,ContinuationCache,state,controller_energy_cap
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.dual_fast_step import FastReplay,snapshot_signature
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
from kuka_table_sim.recovery_certificate import RouteIdentity

FIXTURE=Path(__file__).parent/'fixtures'/'stage8_capacity_boundary'


def restored():
    provenance=json.loads((FIXTURE/'provenance.json').read_text())
    for name,row in provenance['files'].items():
        assert hashlib.sha256((FIXTURE/name).read_bytes()).hexdigest()==row['sha256']
    saved=HybridSnapshot.load(FIXTURE/'actual_source_anchor.npz')
    sim=saved.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=saved.previous
    cfg=DemoConfig(**json.loads((FIXTURE/'config.json').read_text())['config'])
    hand=CompositeHand.from_dict(json.loads((FIXTURE/'known_main_program.json').read_text()))
    with np.load(FIXTURE/'actual_source_anchor.npz') as z:BH=float(z['B_H'])
    observer=RuntimeContactLedger(sim,LedgerConfig(float(saved.energy),1.,BH,controller_energy_cap(cfg),cfg.H_cap_J),
        PaidRecovery(PaidConfig()),hand,carry_previous_known=True)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    with np.load(FIXTURE/'candidate_commands.npz') as z:commands=z['commands'].copy()
    return sim,hand,cfg,commands,provenance


def fingerprint(sim):
    obs=sim.power_observer
    return (snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,
        sim.n_control_updates,len(obs.rows),repr(vars(obs.ledger)),repr(vars(obs.paid)),obs.known_hand.fingerprint())


def test_default_quintic_matches_pre_extension_native_failure_bit_for_bit():
    sim,hand,cfg,commands,provenance=restored();before=fingerprint(sim)
    assert cfg.brake_strategy==BrakeConfig().strategy=='joint_quintic'
    current=state(sim);replay=FastReplay(sim,hand=hand,sim_truth=True,limits=BrakeConfig().limits)
    for tau in commands:
        result=replay.replay(current,tau);assert result.accepted
        b=result.trace['balances'][-1]
        current=replace(current,state=result.final_state,E_c=float(b[0]+current.E_min),B_H=float(b[1]),previous=result.trace['tau_a'][-1])
    old=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=2.5)).plan(
        AugmentedBrakeState(current,float(current.state[0])))
    assert not old.feasible and old.first_failure['row']=='tool_speed_m_s:0'
    assert old.first_failure['residual']==pytest.approx(7.0149573800804e-5,abs=1e-14)
    for name,values in (('commands',old.commands),('requested',old.requested_commands)):
        assert hashlib.sha256(values.tobytes()).hexdigest()==provenance['legacy_commands_sha256'][name]
    for name,digest in provenance['legacy_native_sha256'].items():
        assert hashlib.sha256(old.trace[name].tobytes()).hexdigest()==digest
    assert before==fingerprint(sim)


@pytest.fixture(scope='module')
def selected():
    sim,hand,cfg,commands,_=restored();before=fingerprint(sim)
    cfg=replace(cfg,brake_strategy='yield_damping',brake_durations_s=(.08,.12,.16,.24,.32))
    built,error=ContinuationCache().build(sim,hand,commands,cfg)
    assert error is None and built is not None,error
    assert before==fingerprint(sim)
    return sim,hand,cfg,commands,built,before


def test_production_full_reactive_cache_selects_320ms_after_real_entry_rejections(selected):
    sim,hand,cfg,commands,built,before=selected
    assert built['selected_brake_duration_s']==.32
    trials=built['brake_candidate_trials'];assert len(trials)==5
    assert all(not t['accepted'] for t in trials[:4]) and trials[-1]['accepted']
    assert all(t['first_failure']['first_failure']['kind']=='brake_handoff_not_stopped' for t in trials[:4])
    cert=built['cert'];terminal=cert.terminal
    assert cert.feasible and cert.prefix_steps==10
    assert cert.phases.count('Delay')==1 and cert.phases.count('Brake')==320 and cert.phases.count('Yield')==2500
    assert terminal.metadata['yield_entry_time_s']==pytest.approx(61.641,abs=1e-9)
    assert terminal.metadata['handoff_joint_speed_max_rad_s']==pytest.approx(.028436600408656816,abs=1e-12)
    assert terminal.metadata['handoff_p_H_W']<0.
    assert before==fingerprint(sim)


def test_selected_strategy_uses_exact_same_piY_request_in_every_brake_and_yield_step(selected):
    sim,hand,cfg,commands,built,before=selected
    cert=built['cert'];common=cert._common
    assert common.config.strategy=='yield_damping'
    for k,phase in enumerate(cert.phases):
        if phase not in ('Brake','Yield'):continue
        d,*_=common._evaluate(cert.snapshots[k])
        expected=requested_yield_torque(common.model,d,common.replay.arm,common.yield_config)
        np.testing.assert_array_equal(cert.requested_commands[k],expected)
    assert before==fingerprint(sim)


def test_realized_slew_physical_bounds_zero_floors_cap9_and_paired_prefix_reserves(selected):
    sim,hand,cfg,commands,built,before=selected
    c=built['cert'];limits=c._common.config.limits;trace=c.trace
    np.testing.assert_array_equal(trace['tau_a'],np.repeat(c.commands,4,axis=0))
    previous=np.vstack([c.snapshots[0].previous,c.commands[:-1]])
    assert np.max(abs(c.commands-previous)-np.array(limits.slew_Nm_s)*.001)<=1e-7
    assert np.max(abs(c.commands)-sim.arm.torque_limit)<=1e-7
    assert np.min(trace['balances'])>0.
    assert np.max(trace['balances'][:,0])<=8. and np.max(trace['balances'][:,1])<=.006
    assert all(s.E_cap==9. and s.E_min==1. and s.H_cap==.006 for s in c.snapshots)
    assert trace['Fn'].max()<15. and np.linalg.norm(trace['tool_v'],axis=1).max()<.2
    assert np.abs(trace['v']).max()<2.
    assert abs(trace['ledger_error']).max()<1e-12
    y=trace['phase']=='Yield'
    assert trace['pH'][y].max()<=1e-7
    assert np.maximum(trace['pH'][y],0).sum()*.00025<1e-10
    np.testing.assert_array_equal(c.remaining_reserves(0),np.maximum(0,
        (c.snapshots[0].balances-trace['balances']).max(axis=0)))
    assert before==fingerprint(sim)


def test_strategy_is_bound_to_certificate_configuration_identity(selected):
    sim,hand,cfg,commands,built,before=selected
    c=built['cert'];identity=c.identity
    other=CommonBrakeRollout(sim,hand=c._common.hand,config=replace(c._common.config,strategy='joint_quintic'))
    changed=RouteIdentity.capture(other,hand_trace_id=identity.hand_trace_id,
        reference_id=identity.reference_id,pending_id=identity.pending_id)
    assert changed.configuration_sha256!=identity.configuration_sha256
    assert before==fingerprint(sim)
