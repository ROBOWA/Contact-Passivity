"""Actual rejected successor: complete cache selection, not a mocked preview.

The compact fixture is trusted locally generated native/controller state. Its
causal past was independently replayed bit-for-bit; the full 25 mm run is not rerun here.
The test replays the ten archived candidate steps and full finite common tail.
"""
from pathlib import Path
from dataclasses import replace
import json
import hashlib
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.continuous_demo import DemoConfig,ContinuationCache,state
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,controller_state_hash
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig

FIXTURE=Path(__file__).parent/'fixtures'/'stage8_brake_candidates'


def restored():
    provenance=json.loads((FIXTURE/'provenance.json').read_text())
    for name,record in provenance['files'].items():
        assert hashlib.sha256((FIXTURE/name).read_bytes()).hexdigest()==record['sha256']
    anchor=HybridSnapshot.load(FIXTURE/'actual_source_anchor.npz')
    sim=anchor.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=anchor.previous
    config=DemoConfig(**json.loads((FIXTURE/'config.json').read_text())['config'])
    hand=CompositeHand.from_dict(json.loads((FIXTURE/'known_main_program.json').read_text()))
    with np.load(FIXTURE/'actual_source_anchor.npz') as z:BH=float(z['B_H'])
    observer=RuntimeContactLedger(sim,LedgerConfig(float(anchor.energy),1.,BH,
        1.+config.b_E0_J,config.H_cap_J),PaidRecovery(PaidConfig()),hand,carry_previous_known=True)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    with np.load(FIXTURE/'candidate_commands.npz') as z:commands=z['commands'].copy()
    return sim,hand,commands,config


def fingerprint(sim):
    obs=sim.power_observer
    return (snapshot_signature(state(sim)),controller_state_hash(sim.controller),sim.n_steps,
        sim.n_control_updates,len(obs.rows),repr(vars(obs.ledger.state)),repr(vars(obs.paid)))


def test_real_cache_rejects_80_and_admits_one_complete_120ms_joint_route():
    sim,hand,commands,config=restored();before=fingerprint(sim)
    config=replace(config,brake_durations_s=(.08,.12,.16,.24,.32))
    cache=ContinuationCache();built,error=cache.build(sim,hand,commands,config)
    assert error is None and built is not None
    assert before==fingerprint(sim)
    trials=built['brake_candidate_trials']
    assert len(trials)==2 and not trials[0]['accepted'] and trials[1]['accepted']
    failure=trials[0]['first_failure']
    assert failure['stage']=='pre_continued_push_brake'
    assert failure['first_failure']['kind']=='brake_handoff_not_stopped'
    assert failure['first_failure']['joint_speed_max_rad_s']==pytest.approx(.04816144906477871,abs=1e-12)
    assert built['selected_brake_duration_s']==.12
    cert=built['cert'];terminal=cert.terminal
    assert cert.feasible and cert.prefix_steps==10
    assert cert.phases.count('Delay')==1 and cert.phases.count('Brake')==120
    assert cert.phases.count('Yield')==2500
    assert cert._common.config.brake_duration_s==.12
    assert terminal.metadata['yield_entry_time_s']==pytest.approx(29.969,abs=1e-9)
    assert terminal.metadata['handoff_joint_speed_max_rad_s']<.03
    assert terminal.metadata['max_positive_p_H_Yield_W']<=1e-7
    assert min(cert.trace['balances'].min(axis=0))>0
    assert cert.trace['Fn'].max()<15.
    assert abs(cert.trace['ledger_error']).max()<1e-12
    np.testing.assert_array_equal(cert.remaining_reserves(0),np.maximum(0,
        (cert.snapshots[0].balances-cert.trace['balances']).max(axis=0)))
    assert len(cache.history)==1 and cache.history[0]['trials']==trials
    # Exact same augmented state/model/program/queue/config returns same proof.
    cached,error=cache.build(sim,hand,commands,config)
    assert error is None and cached is built and cache.hits==1
    assert before==fingerprint(sim)
