"""Expanded upper capacity retains actual work; it does not fund the initial bank.

These are wiring/ledger/admission contracts, not extra physical experiments or
native recovery certificates. The initializer fixture deliberately does not
advance a robot; the continuous scenario separately verifies actual dynamics.
"""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest

from kuka_table_sim import continuous_demo as demo
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.dual_ledger import DualLedger,LedgerConfig
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.dual_supervisor import Mode
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig,FundingBudget,TransferVerification,TransferProposal
from kuka_table_sim.recovery_supervisor import RecoverySupervisor
from kuka_table_sim.demo_recovery import transfer_admission


def ledger(cap):
    return DualLedger(LedgerConfig(4.,1.,.0042,cap,.006))


def test_capacity_initializer_does_not_add_energy_or_change_physical_snapshot(monkeypatch):
    # Isolate the ledger wiring from warm-up physics: same native/controller source.
    source=make_circle_sim(record=False)
    snapshot=HybridSnapshot.capture(source,20.,source.data.qfrc_actuator.copy(),np.zeros(source.model.nv))
    monkeypatch.setattr(demo,'prepare_entry',lambda:(source,snapshot,None))
    original,_=demo.initialize(demo.DemoConfig())
    expanded,_=demo.initialize(replace(demo.DemoConfig(),b_E_cap_J=8.))
    old,new=demo.state(original),demo.state(expanded)
    np.testing.assert_array_equal(old.state,new.state)
    np.testing.assert_array_equal(old.previous,new.previous)
    assert old.E_c==new.E_c==4. and old.E_min==new.E_min==1.
    assert old.balances[0]==new.balances[0]==3.
    assert old.B_H==new.B_H==.0042 and old.H_cap==new.H_cap==.006
    assert old.E_cap==4. and new.E_cap==9.
    assert original.power_observer.ledger.work_a==expanded.power_observer.ledger.work_a==0.
    assert original.power_observer.ledger.refill==expanded.power_observer.ledger.refill==0.


@pytest.mark.parametrize('capacity',[2.99,0.,float('nan'),float('inf')])
def test_capacity_cannot_be_below_initial_bank_or_nonfinite(capacity):
    with pytest.raises(ValueError):demo.controller_energy_cap(replace(demo.DemoConfig(),b_E_cap_J=capacity))


def test_legacy_capacity_is_bit_exact_and_expansion_retains_only_signed_work():
    assert demo.controller_energy_cap(demo.DemoConfig())==4.
    assert demo.controller_energy_cap(replace(demo.DemoConfig(),b_E_cap_J=3.))==4.
    old,new=ledger(4.),ledger(9.)
    for power in (-2.,-4.,1.):
        old.settle(1.,P_a=power,p_H=0.)
        new.settle(1.,P_a=power,p_H=0.)
    assert old.state.E_c==3. and new.state.E_c==8.
    assert old.work_a==new.work_a==-5.
    assert old.spill_E==6. and new.spill_E==1.
    assert new.state.E_c-old.state.E_c==old.spill_E-new.spill_E
    assert old.state.B_H==new.state.B_H==.0042
    assert old.credit_T==new.credit_T==old.credit_R==new.credit_R==0.
    assert old.closure()==new.closure()==(0.,0.)


def test_expanded_cap_does_not_clip_a_lower_floor_crossing():
    value=ledger(9.)
    settled=value.settle(1.,P_a=4.,p_H=0.)
    assert settled['floor_violated'] and value.state.b_E==-1.
    assert value.state.E_c==0. and value.spill_E==0.
    assert value.closure()==(0.,0.)


def ready():
    paid=PaidRecovery(RecoveryConfig(no_contact_dwell_s=.3,max_contact_gap_s=.0003,
        transfer_rate_J_s=.003,target_B_H_J=.0055,eta_E_J=.015,eta_H_J=.00115))
    for k in range(1201):paid.observe_contact(k*.00025,False)
    assert paid.contact.dwell_ready
    return paid


@pytest.mark.parametrize('cap',[4.,9.])
def test_unused_cap_room_does_not_fund_an_unaffordable_whole_recovery(cap):
    value=ledger(cap);paid=ready();before=(value.state.E_c,value.state.B_H)
    # Initial b_E remains 3 J. Upper room is absent from the funding inequality.
    funding=FundingBudget('whole-recovery',.3,'s',2.995,0.,.001,0.)
    decision=paid.step(.3,Mode.YIELD,False,value,'s',funding,
        lambda p:pytest.fail('unfunded whole plan must not reach verifier'))
    assert decision.full_funding_insufficient and decision.amount_J==0.
    assert before==(value.state.E_c,value.state.B_H) and value.refill==0.


def verified_math_only(proposal):
    # Explicit admission-boundary test double, never a physical certificate.
    return TransferVerification(True,proposal.state_signature,proposal.time_s,
        proposal.post_b_E_J,proposal.post_B_H_J,proposal.funding.plan_id,
        True,True,True,True,'test-only-verified-suffix',object())


def test_paid_refill_still_conserves_actual_banks_and_stops_on_recontact():
    value=ledger(9.);paid=ready();before=value.state.E_c+value.state.B_H
    funding=FundingBudget('whole-recovery',.3,'s',.1,0.,.01,0.)
    decision=paid.step(.3,Mode.YIELD,False,value,'s',funding,verified_math_only)
    assert decision.amount_J==pytest.approx(.00003)
    assert value.state.b_E==pytest.approx(3.-.00003)
    assert value.state.B_H==pytest.approx(.0042+.00003)
    assert value.state.E_c+value.state.B_H==pytest.approx(before,abs=1e-15)
    assert value.config.E_cap==9. and max(abs(x) for x in value.closure())<1e-15
    before=(value.state.E_c,value.state.B_H,value.refill)
    paid.observe_contact(.30025,True)
    denied=paid.step(.30025,Mode.YIELD,False,value,'s',funding,verified_math_only)
    assert denied.reason=='contact_freezes_transfer' and denied.amount_J==0.
    assert before==(value.state.E_c,value.state.B_H,value.refill)


def test_recovery_rebase_keeps_absolute_cap_and_does_not_spend_cap_room(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    start=FastSnapshot(np.array([1.,0.]),4.,.0042,1.,9.,.006,np.zeros(7))
    def route(initial):
        return SimpleNamespace(prefix_steps=2,snapshots=tuple(replace(initial,
            state=np.array([1.+k*.001,0.])) for k in range(4)),feasible=True,first_failure=None,
            commands=np.zeros((3,7)),trace=dict(balances=np.tile(initial.balances,(12,1)),
                Pa=np.zeros(12),spill=np.zeros((12,2)),human_force=np.zeros((12,3))),
            _prefix_replay=SimpleNamespace(timing=SimpleNamespace(control_interval=4)),
            metadata=dict(native_step_s=.00025),_common=SimpleNamespace(hand=None))
    cert=route(start);seen=[]
    def rebase(c,cursor,post):
        assert c is cert and cursor==0
        seen.append(post);return route(post)
    monkeypatch.setattr(module,'rebase_certificate',rebase)
    manager=RecoverySupervisor();manager.mode=Mode.YIELD
    manager.theta_sw=np.array([.1,.00115]);manager.theta_qp=manager.theta_sw.copy()
    funding=FundingBudget('whole',1.,snapshot_signature(start),0.,0.,0.,0.)
    delta=.00003;gap=.0013
    p=TransferProposal(1.,snapshot_signature(start),delta,gap,start.balances[0],start.B_H,
        start.balances[0]-delta,start.B_H+delta,funding)
    result=transfer_admission(p,cert,0,manager,SimpleNamespace(eta_E_J=.015,eta_H_J=.00115,lambda_E=200.))
    assert result.valid and len(seen)==2
    assert all(s.E_cap==9. and s.E_min==1. and s.H_cap==.006 for s in seen)
    assert seen[0].E_c==4.-delta and seen[1].E_c==4.-gap
    assert start.E_c==4. and start.B_H==.0042 and start.E_cap==9.
