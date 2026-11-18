"""Transactional native batch equality and pre-actuation drift rejection."""
import copy
from dataclasses import replace
import json
from time import perf_counter

import mujoco
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.demo_runtime import prepare_batch,commit_batch,batch_commit,BatchRejected,_controller_hash,RuntimeContactLedger,try_batch_commit,try_commit_batch
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature,execute_verified_candidate
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig,KnownHumanForce
from kuka_table_sim.energy_state import controller_bytes,controller_from_bytes
from kuka_table_sim.holding import Simulation
from kuka_table_sim.oracle_physics import integration_state
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route
from kuka_table_sim.scene import ArmIndex
from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig


@pytest.fixture(scope='module')
def source():
    sim=make_circle_sim(record=False)
    sim.advance(sim.steps_for(12.))
    # Explicit independent fixture initialization at the known circle sample.
    human=KnownHumanForce(sim)
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1),human=human)
    sim.disturbance=human.apply
    return sim


def clone(source):
    sim=Simulation.__new__(Simulation)
    sim.model=copy.deepcopy(source.model);sim.data=mujoco.MjData(sim.model)
    mujoco.mj_copyData(sim.data,sim.model,source.data)
    sim.timing=copy.deepcopy(source.timing);sim.arm=ArmIndex.from_model(sim.model)
    sim.q_home=source.q_home.copy();sim.n_steps=source.n_steps;sim.n_control_updates=source.n_control_updates
    sim.controller=controller_from_bytes(controller_bytes(source.controller),sim.model)
    sim.recorder=sim.oracle=None
    hand=source.power_observer.human.force_fn
    force=sim.data.qfrc_applied.copy();sim.data.qfrc_applied[:]=0
    human=KnownHumanForce(sim,hand);sim.data.qfrc_applied[:]=force
    sim.power_observer=DualLedgerObserver(sim,copy.deepcopy(source.power_observer.config),human=human)
    sim.power_observer.ledger=copy.deepcopy(source.power_observer.ledger)
    sim.disturbance=human.apply
    return sim


def certificate(sim):
    common=CommonBrakeRollout(sim,hand=sim.power_observer.human.force_fn,config=BrakeConfig(yield_duration_s=.08))
    identity=RouteIdentity.capture(common,hand_trace_id='structured-runtime-hand',reference_id='runtime-common',pending_id='one-held-fast-step')
    cert=certify_route(common,FastSnapshot.capture(sim,sim.power_observer.ledger),np.empty((0,7)),identity=identity)
    assert cert.feasible,cert.first_failure
    return cert


def test_batch_matches_every_native_row_state_and_controller_of_single_step_path(source):
    actual=clone(source);baseline=clone(source);cert=certificate(actual);count=100
    started=perf_counter()
    result=batch_commit(actual,cert,0,count)
    batch_seconds=perf_counter()-started;started=perf_counter()
    for k in range(count):
        state=FastSnapshot.capture(baseline,baseline.power_observer.ledger)
        verified=cert.step(k,state,cert.identity)
        execute_verified_candidate(baseline,state,cert.commands[k],verified,hand=None)
    baseline_seconds=perf_counter()-started
    np.testing.assert_array_equal(integration_state(actual.model,actual.data),integration_state(baseline.model,baseline.data))
    assert _controller_hash(actual.controller)==_controller_hash(baseline.controller)
    assert result.native_steps==400 and result.metadata['all_native_prefixes_bit_identical']
    for a,b in zip(actual.power_observer.rows,baseline.power_observer.rows):
        for key in ['q','qvel','tau_a','P_a','p_H','human_force','task_force','b_E','B_H','spill_E_J','spill_H_J','ledger_error']:
            np.testing.assert_array_equal(a[key],b[key])
    print(json.dumps(dict(profile_fast_steps=count,batch_total_s=batch_seconds,
        strict_per_step_total_s=baseline_seconds,speedup=baseline_seconds/batch_seconds,
        batch_timings_s=result.seconds,all_native_prefixes_equal=True)))


@pytest.mark.parametrize('change',['model','hand','config','reference','queue'])
def test_public_drift_rejects_before_actuation(source,change):
    sim=clone(source);cert=certificate(sim);queue=np.zeros((2,7))
    prepared=prepare_batch(sim,cert,0,10,pending_commands=queue)
    steps=sim.n_steps;energy=sim.power_observer.ledger.state.E_c
    if change=='model':sim.model.opt.gravity[0]+=.01
    elif change=='hand':sim.power_observer.human.force_fn=lambda t,p,v:np.zeros(3)
    elif change=='config':sim.power_observer.config=replace(sim.power_observer.config,H_cap=.2)
    elif change=='reference':sim.controller.circle_phase+=.001
    else:queue[0,0]=1.
    with pytest.raises(BatchRejected):commit_batch(prepared)
    assert sim.n_steps==steps and sim.power_observer.ledger.state.E_c==energy
    assert not sim.power_observer.rows


def test_private_execution_drift_never_overwrites_changed_public_model(source,monkeypatch):
    import kuka_table_sim.demo_runtime as runtime
    sim=clone(source);cert=certificate(sim);prepared=prepare_batch(sim,cert,0,10)
    original=runtime._execute_owned_block;steps=sim.n_steps
    def injected(p):
        result=original(p)
        sim.model.opt.gravity[0]+=.01  # Explicit concurrent-change injection.
        return result
    monkeypatch.setattr(runtime,'_execute_owned_block',injected)
    with pytest.raises(BatchRejected,match='before commit'):commit_batch(prepared)
    assert sim.n_steps==steps and not sim.power_observer.rows
    assert sim.model.opt.gravity[0]==.01  # External edit is not reset/overwritten.


def test_callback_override_is_not_executed(source):
    sim=clone(source);cert=certificate(sim);called=[]
    sim.power_observer.pre=lambda *args:called.append('called')
    with pytest.raises(BatchRejected,match='observer callback'):prepare_batch(sim,cert,0,10)
    assert not called


def test_prepared_block_is_single_use_and_range_checked(source):
    sim=clone(source);cert=certificate(sim)
    with pytest.raises(BatchRejected):prepare_batch(sim,cert,0,len(cert.commands)+1)
    prepared=prepare_batch(sim,cert,0,3)
    commit_batch(prepared)
    with pytest.raises(BatchRejected,match='consumed'):commit_batch(prepared)


def nominal_route(sim,count=8,*,correction=None,records=None):
    planning=clone(sim);common=CommonBrakeRollout(planning,config=BrakeConfig(yield_duration_s=.08))
    initial=FastSnapshot.capture(sim,sim.power_observer.ledger);commands=[]
    for _ in range(count):
        snapshot=FastSnapshot.capture(planning,planning.power_observer.ledger)
        data,*_=common._evaluate(snapshot)
        controller=controller_from_bytes(controller_bytes(planning.controller),planning.model)
        request=controller.compute(data)
        proposed=request if correction is None else request+np.asarray(correction)
        actual=apply_torque_limits(proposed,snapshot.previous,planning.arm.torque_limit,
            np.asarray(common.config.limits.slew_Nm_s),.001)
        controller.filter_intervened=bool(np.max(abs(actual-request))>1e-10)
        verified=common.replay.replay(snapshot,actual)
        assert verified.accepted
        planning.controller=controller
        execute_verified_candidate(planning,snapshot,actual,verified,hand=None)
        commands.append(actual)
        if records is not None:
            records.append(dict(filter_intervened=controller.filter_intervened,
                f_int=controller.f_int,tan_int=controller.tan_int.copy(),rot_int=controller.rot_int.copy()))
    identity=RouteIdentity.capture(common,hand_trace_id='none',reference_id='causal-nominal-runtime',pending_id='ready-queue')
    cert=certify_route(common,initial,np.asarray(commands),identity=identity,prefix_phase='Track')
    assert cert.feasible,cert.first_failure
    return cert,planning


def test_nominal_batch_causally_recomputes_reference_and_matches_augmented_controller(source):
    actual=clone(source);cert,planning=nominal_route(actual)
    result=batch_commit(actual,cert,0,8)
    assert result.fast_steps==8
    assert _controller_hash(actual.controller)==_controller_hash(planning.controller)
    assert actual.controller.circle_phase>source.controller.circle_phase


def test_guard_can_freeze_reference_while_ready_pending_torques_execute(source):
    actual=clone(source);cert,_=nominal_route(actual);phase=actual.controller.circle_phase
    queue=cert.commands[:8].copy()
    with pytest.raises(BatchRejected,match='ready-command queue'):
        prepare_batch(actual,cert,0,8,policy_modes='pending')
    batch_commit(actual,cert,0,8,policy_modes='pending',pending_commands=queue)
    assert actual.controller.circle_phase==phase
    assert snapshot_signature(FastSnapshot.capture(actual,actual.power_observer.ledger))==snapshot_signature(cert.snapshots[8])


def test_prepared_policy_mode_edit_is_rejected(source):
    actual=clone(source);cert=certificate(actual);prepared=prepare_batch(actual,cert,0,2)
    prepared.policy_modes=('fixed_yield','fixed_yield')
    with pytest.raises(BatchRejected,match='specification changed'):commit_batch(prepared)


def test_composite_program_uses_private_canonical_copy_and_independent_contact(source):
    actual=clone(source);common=CommonBrakeRollout(actual)
    state=FastSnapshot.capture(actual,actual.power_observer.ledger)
    _,point,_,_=common._evaluate(state);t=float(actual.data.time)
    hand=CompositeHand((SmoothHandAnchor(QuinticAnchor(point+[0,0,.005],point+[0,0,.005],t+1.,.2),
        40.,5.,start=t+.3,ramp=.1,hold=.1),))
    paid=PaidRecovery(RecoveryConfig(max_contact_gap_s=.0003))
    actual.power_observer=RuntimeContactLedger(actual,actual.power_observer.config,paid,hand)
    actual.disturbance=actual.power_observer.human.apply
    common=CommonBrakeRollout(actual,hand=hand,config=BrakeConfig(yield_duration_s=.8))
    identity=RouteIdentity.capture(common,hand_trace_id=hand.fingerprint(),reference_id='fixed-Composite-yield',pending_id='held')
    cert=certify_route(common,FastSnapshot.capture(actual,actual.power_observer.ledger),np.empty((0,7)),identity=identity)
    assert cert.feasible,cert.first_failure
    batch_commit(actual,cert,0,len(cert.commands))
    assert actual.power_observer.known_hand is hand
    assert actual.power_observer.paid.contact is not None
    assert not actual.power_observer.paid.contact.contact_active
    assert max(np.linalg.norm(r['human_force']) for r in actual.power_observer.rows)>.01


def test_augmented_controller_schedule_is_checked_not_imposed(source):
    actual=clone(source);baseline=clone(source);cert=certificate(actual);schedule=[controller_bytes(baseline.controller)]
    for k in range(3):
        state=FastSnapshot.capture(baseline,baseline.power_observer.ledger)
        verified=cert.step(k,state,cert.identity)
        execute_verified_candidate(baseline,state,cert.commands[k],verified,hand=None)
        schedule.append(controller_bytes(baseline.controller))
    result=batch_commit(actual,cert,0,3,controller_states=schedule)
    assert result.metadata['controller_schedule_checked']
    assert _controller_hash(actual.controller)==_controller_hash(baseline.controller)
    altered=clone(source);bad=[_controller_hash(source.controller)]*4
    steps=altered.n_steps
    with pytest.raises(BatchRejected,match='scheduled fast state'):
        batch_commit(altered,cert,0,3,controller_states=bad)
    assert altered.n_steps==steps and not altered.power_observer.rows


def test_candidate_mode_preserves_reference_for_preaccepted_torque_route(source):
    actual=clone(source);cert,planning=nominal_route(actual,4)
    batch_commit(actual,cert,0,4,policy_modes='candidate')
    assert _controller_hash(actual.controller)==_controller_hash(planning.controller)


def test_corrected_candidate_sets_previous_intervention_flag_and_freezes_integrators(source):
    actual=clone(source);records=[]
    # Explicit small torque-correction regression injection, not a study/tuning.
    correction=np.array([.005,0.,0.,0.,0.,0.,0.])
    cert,planning=nominal_route(actual,8,correction=correction,records=records)
    assert all(r['filter_intervened'] for r in records)
    for row in records[1:]:
        assert row['f_int']==records[0]['f_int']
        np.testing.assert_array_equal(row['tan_int'],records[0]['tan_int'])
        np.testing.assert_array_equal(row['rot_int'],records[0]['rot_int'])
    batch_commit(actual,cert,0,8,policy_modes='candidate')
    assert actual.controller.filter_intervened
    assert _controller_hash(actual.controller)==_controller_hash(planning.controller)


def test_consecutive_blocks_keep_native_work_history_without_a_reset(source):
    actual=clone(source);cert=certificate(actual)
    for cursor in [0,10,20]:batch_commit(actual,cert,cursor,10)
    assert len(actual.power_observer.rows)==120
    assert actual.n_steps==source.n_steps+120
    assert snapshot_signature(FastSnapshot.capture(actual,actual.power_observer.ledger))==snapshot_signature(cert.snapshots[30])
    assert max(abs(v) for v in actual.power_observer.ledger.closure())<1e-10
    assert actual.power_observer.rows[39]['t_end']==actual.power_observer.rows[40]['t']
    assert actual.power_observer.rows[79]['t_end']==actual.power_observer.rows[80]['t']


def test_nonthrowing_attempt_reports_only_actual_commits_and_preserves_rejections(source):
    actual=clone(source);cert=certificate(actual)
    accepted=try_batch_commit(actual,cert,0,3)
    assert accepted.committed and accepted.fast_steps_applied==3
    assert accepted.result is not None
    assert accepted.summary()['uncommitted_rejection'] is False
    prepared=prepare_batch(actual,cert,3,3)
    steps=actual.n_steps;actual.model.opt.gravity[0]+=.01
    rejected=try_commit_batch(prepared)
    assert not rejected.committed and rejected.fast_steps_applied==0 and rejected.result is None
    assert rejected.summary()['uncommitted_rejection']
    assert rejected.summary()['public_snapshot_unchanged']
    assert actual.n_steps==steps and actual.model.opt.gravity[0]==.01


def test_nonthrowing_attempt_does_not_hide_unexpected_fault(source,monkeypatch):
    import kuka_table_sim.demo_runtime as runtime
    actual=clone(source);cert=certificate(actual)
    def unexpected(p):raise RuntimeError('explicit unexpected test fault')
    monkeypatch.setattr(runtime,'_execute_owned_block',unexpected)
    with pytest.raises(RuntimeError,match='unexpected test fault'):
        try_batch_commit(actual,cert,0,3)
