"""Exact native prefix + joint termination coverage, not a state neighborhood."""
from dataclasses import replace

import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.common_brake import AugmentedBrakeState, BrakeConfig, CommonBrakeRollout
from kuka_table_sim.dual_fast_step import FastReplay, FastLimits, snapshot_signature,execute_verified_candidate
from kuka_table_sim.dual_ledger import DualLedgerObserver, LedgerConfig
from kuka_table_sim.recovery_certificate import RouteIdentity, certify_route,rebase_certificate
from kuka_table_sim.spring_hand import AnchorState,QuinticAnchor,SmoothHandAnchor


@pytest.fixture(scope='module')
def entry():
    sim=make_circle_sim(record=False)
    observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1))
    sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    return sim,observer,AugmentedBrakeState.capture(sim,observer.ledger).snapshot


def identity(common,prefix=None,**kw):
    values=dict(hand_trace_id='known-no-hand-v1',reference_id='sampled-held-torque-prefix-v1',
                pending_id='one-native-previous-command')
    values.update(kw)
    return RouteIdentity.capture(common,prefix_replay=prefix,**values)


@pytest.fixture(scope='module')
def certificate(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim)
    ident=identity(common)
    result=certify_route(common,state,np.tile(state.previous,(4,1)),identity=ident,
                        immediate_brake_indices=[0,4],ledger_independent_policy=True)
    assert result.feasible,result.first_failure
    return common,result


def test_whole_route_has_paired_terminal_coverage_and_isolated_source(entry,certificate):
    sim,observer,state=entry;_,cert=certificate
    assert cert.prefix_steps==4 and len(cert.commands)==165
    assert cert.phases[:4]==('Recover',)*4 and cert.phases[-80:]==('Yield',)*80
    assert len(cert.snapshots)==len(cert.commands)+1
    assert cert.terminal.feasible
    np.testing.assert_array_equal(cert.trace['debit'],state.balances-cert.trace['balances'])
    assert snapshot_signature(AugmentedBrakeState.capture(sim,observer.ledger).snapshot)==snapshot_signature(state)
    assert cert.metadata['immediate_brake_not_implied_at_other_boundaries']
    assert not cert.metadata['arbitrary_recontact_covered']


def test_every_boundary_cached_result_is_the_same_native_step(certificate):
    common,cert=certificate
    for k in [0,3,4,60,len(cert.commands)-1]:
        source=cert.snapshots[k]
        assert cert.check_boundary(k,source,cert.identity).valid
        saved=cert.step(k,source,cert.identity)
        fresh=common.replay.replay(source,cert.commands[k])
        assert fresh.accepted
        np.testing.assert_array_equal(saved.final_state,fresh.final_state)
        np.testing.assert_array_equal(saved.trace['balances'],fresh.trace['balances'])
        np.testing.assert_array_equal(saved.trace['debit'],fresh.trace['debit'])
        assert saved.snapshot_sha256==snapshot_signature(source)
        assert saved.sim_truth and saved.hand_identity==id(common.hand)


def test_changed_actual_balance_previous_time_or_revision_is_never_reused(certificate):
    _,cert=certificate;s=cert.snapshots[0]
    altered=replace(s,B_H=s.B_H+1e-9)
    assert not cert.check_boundary(0,altered,cert.identity).valid
    altered=replace(s,previous=s.previous+1e-9)
    assert not cert.check_boundary(0,altered,cert.identity).valid
    altered=replace(s,state=s.state+1e-9)
    with pytest.raises(ValueError,match='not_exact'):
        cert.step(0,altered,cert.identity)
    for field in ['hand_trace_id','reference_id','pending_id']:
        changed=replace(cert.identity,**{field:'changed-v2'})
        assert not cert.check_boundary(0,s,changed).valid
    assert not cert.check_boundary(len(cert.commands),cert.snapshots[-1],cert.identity).valid


def test_configuration_drift_is_rejected_even_with_an_old_supplied_identity(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    cert=certify_route(common,state,np.empty((0,7)),identity=ident)
    assert cert.feasible
    common.config=replace(common.config,joint_stop_speed_rad_s=.02)
    check=cert.check_boundary(0,state,ident)
    assert not check.valid and check.reason=='live_model_or_configuration_changed'


def test_reserve_rebases_signed_prefixes_and_expiry(certificate):
    _,cert=certificate
    for cursor in [0,3,12,100,len(cert.commands)]:
        future=cert.trace['balances'][4*cursor:]
        expected=(np.maximum(0.,np.max(cert.snapshots[cursor].balances-future,axis=0))
                  if len(future) else np.zeros(2))
        np.testing.assert_array_equal(cert.remaining_reserves(cursor),expected)
    with pytest.raises(ValueError):cert.remaining_reserves(-1)


def test_immediate_brake_is_only_promised_at_separately_checked_boundaries(certificate):
    _,cert=certificate
    assert cert.immediate_brake(0,cert.snapshots[0],cert.identity).feasible
    assert cert.immediate_brake(4,cert.snapshots[4],cert.identity).feasible
    with pytest.raises(ValueError,match='not certified'):
        cert.immediate_brake(1,cert.snapshots[1],cert.identity)


def test_callback_prefix_and_actual_slew_processing(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    calls=[]
    def policy(index,snapshot):
        calls.append(index)
        return snapshot.previous+np.array([.5,0.,0.,0.,0.,0.,0.])
    cert=certify_route(common,state,policy,identity=ident,prefix_steps=2,prefix_phase='Track')
    assert cert.feasible,cert.first_failure
    assert calls==[0,1]
    np.testing.assert_allclose(cert.commands[0]-state.previous,[.3,0.,0.,0.,0.,0.,0.],atol=1e-12)
    assert cert.requested_commands[0,0]-cert.commands[0,0]==pytest.approx(.2)
    assert cert.phases[0]=='Track'


def test_prefix_hard_rejection_does_not_become_an_admissible_route(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim)
    strict=FastReplay(sim,sim_truth=True,limits=replace(FastLimits(),force_high_N=9.))
    ident=identity(common,strict)
    cert=certify_route(common,state,state.previous[None,:],identity=ident,prefix_replay=strict)
    assert not cert.feasible and cert.first_failure['kind']=='physical_prefix'
    assert cert.first_failure['row'].startswith('force_')
    assert len(cert.commands)==0 and cert.terminal is None
    assert not cert.check_boundary(0,state,ident).valid


def test_failed_terminal_or_negative_initial_budget_never_admitted(entry):
    sim,_,state=entry
    common=CommonBrakeRollout(sim,config=BrakeConfig(joint_stop_speed_rad_s=0.))
    ident=identity(common)
    cert=certify_route(common,state,np.empty((0,7)),identity=ident)
    assert not cert.feasible and cert.first_failure['kind']=='terminal_continuation_failed'
    assert cert.first_failure['detail']['kind']=='brake_handoff_not_stopped'
    common=CommonBrakeRollout(sim);ident=identity(common)
    cert=certify_route(common,replace(state,B_H=-1e-12),np.empty((0,7)),identity=ident)
    assert not cert.feasible and cert.first_failure['kind']=='initial_floor_crossing'
    assert len(cert.commands)==0


def test_approximate_model_cannot_be_relabelled_exact_physical_coverage(entry):
    sim,_,state=entry
    common=CommonBrakeRollout(sim,normal_time_scale=1.05,sim_truth=False)
    ident=identity(common)
    with pytest.raises(ValueError,match='sim truth'):
        certify_route(common,state,np.empty((0,7)),identity=ident)


def test_trace_command_and_snapshot_storage_cannot_be_modified(certificate):
    _,cert=certificate
    for array in [cert.commands,cert.requested_commands,cert.trace['balances'],cert.snapshots[0].state]:
        with pytest.raises(ValueError):array.flat[0]=0.


def test_augmented_reference_state_must_match_when_boundary_ids_are_declared(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    cert=certify_route(common,state,state.previous[None,:],identity=ident,
                       boundary_state_ids=['circle-phase-A','circle-phase-B'])
    assert cert.feasible
    assert not cert.check_boundary(0,state,ident).valid
    assert cert.check_boundary(0,state,ident,boundary_state_id='circle-phase-A').valid
    assert not cert.check_boundary(0,state,ident,boundary_state_id='circle-phase-B').valid
    assert cert.boundary_state_ids[-1]=='circle-phase-B'  # Frozen in Brake/Yield.


def test_in_place_native_model_drift_invalidates_live_reuse(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    cert=certify_route(common,state,np.empty((0,7)),identity=ident)
    assert cert.feasible
    common.model.opt.gravity[0]+=.01
    assert not cert.check_boundary(0,state,ident).valid


def test_known_active_hand_has_separately_verified_immediate_brake_branches(entry):
    sim,_,state=entry
    _,point,velocity,_=CommonBrakeRollout(sim)._evaluate(state)
    anchor=AnchorState(point-.005*velocity/np.linalg.norm(velocity),np.zeros(3),np.zeros(3))
    hand=SmoothHandAnchor(lambda t:anchor,40.,5.,start=11.,ramp=.2,hold=3.)
    common=CommonBrakeRollout(sim,hand=hand)
    ident=identity(common,hand_trace_id='known-active-opposing-anchor-v1')
    cert=certify_route(common,state,np.tile(state.previous,(2,1)),identity=ident,
                       immediate_brake_indices=[0,2])
    assert cert.feasible,cert.first_failure
    assert cert.remaining_reserves(0)[1]>0
    for index in [0,2]:
        branch=cert.immediate_brake(index,cert.snapshots[index],ident)
        assert branch.feasible
        assert branch.metadata['max_positive_p_H_Yield_W']==0.
        assert branch.R_H>0


def assert_rebase_matches_every_fresh_native_prefix(common,cert):
    source=cert.snapshots[0]
    n=common.replay.timing.control_interval
    for k,torque in enumerate(cert.commands):
        fresh=common.replay.replay(source,torque)
        assert fresh.accepted,fresh.reasons
        np.testing.assert_array_equal(cert.trace['balances'][n*k:n*(k+1)],fresh.trace['balances'])
        np.testing.assert_array_equal(cert.trace['spill'][n*k:n*(k+1)],fresh.trace['spill'])
        np.testing.assert_array_equal(cert.snapshots[k+1].state,fresh.final_state)
        source=cert.snapshots[k+1]


def test_paid_transfer_rebase_matches_all_fresh_native_steps_without_mutation(certificate):
    common,old=certificate;cursor=2;before=old.snapshots[cursor]
    post=replace(before,E_c=before.E_c-.001,B_H=before.B_H+.001)
    rebased=rebase_certificate(old,cursor,post)
    assert rebased.feasible,rebased.first_failure
    assert rebased.prefix_steps==2
    assert rebased.snapshots[0].E_c==post.E_c and rebased.snapshots[0].B_H==post.B_H
    assert old.snapshots[cursor].E_c==before.E_c
    np.testing.assert_array_equal(rebased.commands,old.commands[cursor:])
    assert not rebased.metadata['native_physics_replayed']
    assert rebased.terminal.metadata['physical_membership_and_strict_yield_proof_retained']
    assert_rebase_matches_every_fresh_native_prefix(common,rebased)
    assert set(rebased.immediate_brakes)=={2}  # Old boundary4, not past branch0.
    assert rebased.immediate_brakes[2].snapshots[0].E_c==rebased.snapshots[2].E_c


def test_rebase_requires_independent_policy_and_conserved_exact_account_only_jump(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    dependent=certify_route(common,state,np.empty((0,7)),identity=ident)
    post=replace(state,E_c=state.E_c-.001,B_H=state.B_H+.001)
    with pytest.raises(ValueError,match='ledger-independent'):
        rebase_certificate(dependent,0,post)
    cert=certify_route(common,state,np.empty((0,7)),identity=ident,ledger_independent_policy=True)
    for changed in [replace(post,previous=post.previous+1e-9),
                    replace(post,state=post.state+1e-9),replace(post,E_min=.9),
                    replace(post,H_cap=.2)]:
        with pytest.raises(ValueError,match='EXACT'):
            rebase_certificate(cert,0,changed)
    with pytest.raises(ValueError,match='conserved'):
        rebase_certificate(cert,0,replace(post,B_H=post.B_H+.001))


def test_paid_transfer_with_insufficient_future_controller_funding_is_rejected(entry):
    sim,_,state=entry;common=CommonBrakeRollout(sim);ident=identity(common)
    budget=replace(state,E_c=1.02,B_H=.0001,E_cap=None)
    cert=certify_route(common,budget,np.empty((0,7)),identity=ident,ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    post=replace(budget,E_c=1.001,B_H=budget.B_H+.019)
    rebased=rebase_certificate(cert,0,post)
    assert not rebased.feasible and rebased.first_failure['kind']=='controller_floor'
    assert rebased.trace['balances'][:,0].min()<0
    assert not rebased.check_boundary(0,post,ident).valid
    assert not rebased.metadata['lower_floors_clipped']


def test_paid_transfer_recomputes_human_upper_spill_and_all_native_prefixes(entry):
    sim,_,state=entry
    _,point,velocity,_=CommonBrakeRollout(sim)._evaluate(state)
    direction=velocity/np.linalg.norm(velocity)
    anchor=QuinticAnchor(point-.005*direction,point-.015*direction,start=12.4,duration=.4)
    hand=SmoothHandAnchor(anchor,40.,5.,start=11.,ramp=.2,hold=2.4)
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=2.5))
    ident=identity(common,hand_trace_id='known-long-opposing-move-release-v1')
    cert=certify_route(common,state,np.empty((0,7)),identity=ident,ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    delta=.0499
    post=replace(state,E_c=state.E_c-delta,B_H=state.B_H+delta)
    rebased=rebase_certificate(cert,0,post)
    assert rebased.feasible,rebased.first_failure
    assert cert.trace['spill'][:,1].sum()==0.
    assert rebased.trace['spill'][:,1].sum()>.001
    assert rebased.snapshots[-1].B_H==state.H_cap
    assert_rebase_matches_every_fresh_native_prefix(common,rebased)


def test_rebase_of_ongoing_yield_keeps_original_entry_and_shrinks_horizon(certificate):
    common,old=certificate
    cursor=old.phases.index('Yield')+5;before=old.snapshots[cursor]
    post=replace(before,E_c=before.E_c-.0001,B_H=before.B_H+.0001)
    cert=rebase_certificate(old,cursor,post)
    assert cert.feasible and cert.prefix_steps==0
    assert cert.phases[0]=='Yield'
    assert cert.terminal.metadata['yield_entry_time_s'] is None
    assert cert.terminal.metadata['original_yield_entry_time_s']==old.terminal.metadata['yield_entry_time_s']
    assert cert.terminal.metadata['actual_delay_s']==0.
    assert cert.terminal.metadata['brake_duration_s']==0.
    assert cert.terminal.metadata['yield_duration_s']==pytest.approx(len(cert.commands)*.001)
    assert cert.terminal.metadata['physical_membership_and_strict_yield_proof_retained']
    assert_rebase_matches_every_fresh_native_prefix(common,cert)


def test_same_boundary_token_reuses_proof_without_another_model_hash(certificate,monkeypatch):
    _,cert=certificate;state=cert.snapshots[0]
    coverage=cert.check_boundary(0,state,cert.identity)
    assert coverage.valid
    def forbidden_hash(model):
        raise AssertionError('token path must not serialize model again')
    monkeypatch.setattr('kuka_table_sim.recovery_certificate.model_signature',forbidden_hash)
    assert cert.check_after_coverage(0,state,cert.identity,coverage) is coverage
    step=cert.step_after_coverage(0,state,cert.identity,coverage)
    np.testing.assert_array_equal(step.trace['balances'],cert.trace['balances'][:4])
    assert step.model_sha256==cert.identity.model_sha256
    assert step.snapshot_sha256==snapshot_signature(state)


def test_coverage_token_rejects_changed_boundary_revision_rebase_or_certificate(certificate):
    _,cert=certificate;state=cert.snapshots[0]
    coverage=cert.check_boundary(0,state,cert.identity)
    assert not cert.check_after_coverage(1,cert.snapshots[1],cert.identity,coverage).valid
    assert not cert.check_after_coverage(0,replace(state,B_H=state.B_H+1e-9),cert.identity,coverage).valid
    changed=replace(cert.identity,hand_trace_id='changed-future-force-v2')
    assert not cert.check_after_coverage(0,state,changed,coverage).valid
    other=replace(cert)
    assert not other.check_after_coverage(0,state,other.identity,coverage).valid
    post=replace(state,E_c=state.E_c-.001,B_H=state.B_H+.001)
    rebased=rebase_certificate(cert,0,post)
    assert not rebased.check_after_coverage(0,post,rebased.identity,coverage).valid


def test_token_trace_mapping_is_immutable_and_rebound_proof_is_rejected(certificate):
    _,cert=certificate
    with pytest.raises(TypeError):cert.trace['balances']=cert.trace['balances'].copy()
    clone=replace(cert);state=clone.snapshots[0]
    coverage=clone.check_boundary(0,state,clone.identity)
    clone.trace=dict(clone.trace)
    assert not clone.check_after_coverage(0,state,clone.identity,coverage).valid
    assert not clone.check_boundary(0,state,clone.identity).valid


def test_token_detects_configuration_change_without_a_second_model_hash(certificate):
    common,cert=certificate;state=cert.snapshots[0]
    coverage=cert.check_boundary(0,state,cert.identity)
    old=common.config
    try:
        common.config=replace(old,joint_stop_speed_rad_s=.02)
        assert not cert.check_after_coverage(0,state,cert.identity,coverage).valid
    finally:
        common.config=old


def test_actual_dispatch_still_rejects_in_place_plant_model_edit_after_token(entry,certificate):
    sim,observer,state=entry;_,cert=certificate
    coverage=cert.check_boundary(0,state,cert.identity)
    gravity=sim.model.opt.gravity.copy();steps=sim.n_steps;energy=observer.ledger.state.E_c
    try:
        sim.model.opt.gravity[0]+=.01
        # Token is still a proof about its saved original model. The physical
        # executor independently hashes the actual plant and refuses this edit.
        verified=cert.step_after_coverage(0,state,cert.identity,coverage)
        with pytest.raises(ValueError,match='different hand/model'):
            execute_verified_candidate(sim,state,cert.commands[0],verified,hand=None)
        assert sim.n_steps==steps and observer.ledger.state.E_c==energy
    finally:
        sim.model.opt.gravity[:]=gravity
