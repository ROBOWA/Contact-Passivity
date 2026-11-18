"""Pure paid-transfer contracts; test callbacks are not physical certificates."""
from dataclasses import replace

import pytest

from kuka_table_sim.dual_ledger import DualLedger,LedgerConfig
from kuka_table_sim.dual_supervisor import Mode
from kuka_table_sim.paid_recovery import (
    FundingBudget,PaidRecovery,RecoveryConfig,TransferVerification,
)


def ledger(E_c=3.,B_H=.01,H_cap=.1):
    return DualLedger(LedgerConfig(E_c,1.,B_H,None,H_cap))


def config(**kw):
    return replace(RecoveryConfig(),no_contact_dwell_s=.02,transfer_rate_J_s=.1,**kw)


def ready(config_=None):
    p=PaidRecovery(config_ or config())
    for tick in range(21):p.observe_contact(tick*.001,False)
    assert p.contact.dwell_ready
    return p


def funding(t=.02,signature='s',**kw):
    values=dict(plan_id='entire-refill-recover-plan',sampled_at=t,state_signature=signature,
        E_debit_J=.2,H_debit_J=.001,R_end_E_J=.1,R_end_H_J=.001)
    values.update(kw)
    return FundingBudget(**values)


def verified(proposal,**kw):
    values=dict(valid=True,state_signature=proposal.state_signature,checked_at=proposal.time_s,
        post_b_E_J=proposal.post_b_E_J,post_B_H_J=proposal.post_B_H_J,
        funding_plan_id=proposal.funding.plan_id,both_accounts_checked=True,
        physical_checked=True,terminal_checked=True,whole_refill_recover_checked=True,
        continuation_id='post-transfer-joint-tail',continuation={'test-only':'suffix'})
    values.update(kw)
    return TransferVerification(**values)


def attempt(p,l,*,now=.02,mode=Mode.YIELD,latch=False,budget=None,verifier=verified):
    return p.step(now,mode,latch,l,'s',funding(now) if budget is None else budget,verifier)


def sample_until(p,time_s,active=False):
    start=round(p.contact.time_s/.001)+1
    for tick in range(start,round(time_s/.001)+1):p.observe_contact(tick*.001,active)


@pytest.mark.parametrize('mode,brake',[(Mode.YIELD,True),(Mode.RECOVER,True),(Mode.TRACK,False)])
def test_dwell_uses_explicit_contact_activity_even_when_power_would_be_zero(mode,brake):
    p=PaidRecovery(config())
    # No force/power argument exists: an active stationary hand still blocks.
    for tick in range(40):p.observe_contact(tick*.001,True)
    d=attempt(p,ledger(),now=.039,mode=mode)
    assert d.amount_J==0 and d.signal_brake==brake
    assert d.reason=='contact_freezes_transfer' and not p.contact.dwell_ready


def test_continuous_no_contact_dwell_ramp_and_release_reset():
    p=PaidRecovery(config());p.observe_contact(0.,True)
    p.observe_contact(.001,False)
    sample_until(p,.020)
    assert not p.contact.dwell_ready
    p.observe_contact(.021,False)
    assert p.contact.dwell_ready
    recontact=p.observe_contact(.022,True)
    assert recontact.recontact and recontact.no_contact_since_s is None
    assert attempt(p,ledger(),now=.022).signal_brake
    p.observe_contact(.023,False)
    assert p.contact.no_contact_duration_s==0
    assert not p.contact.dwell_ready


def test_missing_sample_resets_continuity_and_stale_timestamp_cannot_transfer():
    p=ready();l=ledger()
    assert attempt(p,l,now=.021).reason=='current_contact_sample_required'
    s=p.observe_contact(.03,False)
    assert s.continuity_reset and s.no_contact_since_s==.03 and not s.dwell_ready
    assert attempt(p,l,now=.03).reason=='no_contact_dwell_pending'
    with pytest.raises(ValueError,match='increasing'):p.observe_contact(.03,False)
    with pytest.raises(ValueError,match='increasing'):p.observe_contact(.029,False)
    with pytest.raises(TypeError,match='Boolean'):p.observe_contact(.031,0)


@pytest.mark.parametrize('mode',[Mode.TRACK,Mode.BRAKE,Mode.RECOVER,Mode.HALTED])
def test_no_transfer_outside_ordinary_yield(mode):
    p=ready();l=ledger();before=(l.state.E_c,l.state.B_H)
    d=attempt(p,l,mode=mode)
    assert d.reason=='ordinary_yield_required' and d.amount_J==0
    assert before==(l.state.E_c,l.state.B_H) and l.refill==0


@pytest.mark.parametrize('mode,latch',[(Mode.TERMINAL_YIELD,False),(Mode.YIELD,True),(Mode.RECOVER,True)])
def test_terminal_latch_denies_even_verified_funding(mode,latch):
    p=ready();l=ledger()
    d=attempt(p,l,mode=mode,latch=latch)
    assert d.reason=='terminal_latch_denies_transfer' and d.amount_J==0
    assert l.refill==0 and not d.recover_ready
    # Even an incorrectly cleared caller flag cannot reopen the component.
    again=attempt(p,l,mode=Mode.YIELD,latch=False)
    assert again.reason=='terminal_latch_denies_transfer' and l.refill==0


def test_rate_limited_atomic_paid_jump_has_correct_sign_and_closure():
    p=ready();l=ledger();E0,H0=l.state.E_c,l.state.B_H
    seen=[]
    def check(proposal):
        seen.append(proposal)
        assert (l.state.E_c,l.state.B_H)==(E0,H0)  # before mutation
        assert proposal.full_remaining_refill_J==pytest.approx(.04)
        return verified(proposal)
    d=attempt(p,l,verifier=check)
    assert d.reason=='paid_transfer' and d.amount_J==pytest.approx(.001)
    assert l.state.E_c==E0-d.amount_J and l.state.B_H==H0+d.amount_J
    assert l.refill==d.amount_J and d.full_funding_verified and not d.recover_ready
    assert l.state.b_E>=.101 and d.proposal is seen[0]
    assert max(abs(x) for x in l.closure())<1e-15
    assert max(abs(x) for x in d.closure_error_J)<1e-15


def test_slow_cadence_no_duplicate_or_catch_up_transfer():
    p=ready();l=ledger()
    first=attempt(p,l)
    assert attempt(p,l).reason=='slow_tick_not_due'
    sample_until(p,.029)
    assert attempt(p,l,now=.029).reason=='slow_tick_not_due'
    sample_until(p,.03)
    assert attempt(p,l,now=.03).amount_J==first.amount_J
    sample_until(p,.08)
    assert attempt(p,l,now=.08).amount_J==first.amount_J
    with pytest.raises(ValueError,match='monotonic'):attempt(p,l,now=.01)


def test_small_step_is_denied_when_entire_refill_and_recover_not_funded():
    p=ready();l=ledger(E_c=1.32)
    assert l.state.b_E>.001+.101 # enough for one small payment + terminal reserve
    called=[]
    d=attempt(p,l,verifier=lambda x:called.append(x))
    assert d.reason=='whole_funding_insufficient' and d.full_funding_insufficient
    assert d.amount_J==0 and not called and l.refill==0
    assert l.state.b_E>0 and l.state.B_H==.01


def test_human_entire_plan_debit_and_terminal_reserve_must_be_funded():
    p=ready();l=ledger()
    d=attempt(p,l,budget=funding(H_debit_J=.05,R_end_H_J=.001))
    assert d.full_funding_insufficient and l.refill==0


def test_target_below_cap_reaches_exact_gap_without_overflow_or_floor_clipping():
    p=ready();l=ledger(B_H=.0496,H_cap=.05)
    d=attempt(p,l)
    assert d.amount_J==pytest.approx(.0004) and d.recover_ready
    assert l.state.B_H==.05 and l.spill_H==0 and l.state.b_E>0
    assert l.closure()==pytest.approx((0.,0.),abs=1e-15)
    sample_until(p,.03)
    d=attempt(p,l,now=.03)
    assert d.reason=='funded_target_ready' and d.amount_J==0 and d.recover_ready


def test_unreachable_target_above_physical_cap_is_explicit_insufficient():
    p=ready();l=ledger(H_cap=.04)
    d=attempt(p,l)
    assert d.reason=='human_cap_below_target' and d.full_funding_insufficient
    assert l.refill==0 and l.spill_H==0


def test_zero_rate_does_not_claim_target_ready():
    p=ready(replace(config(),transfer_rate_J_s=0.));l=ledger()
    d=attempt(p,l)
    assert d.reason=='funded_transfer_paused' and not d.recover_ready and d.amount_J==0


@pytest.mark.parametrize('field,value',[
    ('valid',False),('state_signature','other'),('checked_at',.019),
    ('post_b_E_J',42.),('post_B_H_J',42.),('funding_plan_id','other'),
    ('both_accounts_checked',False),('physical_checked',False),('terminal_checked',False),
    ('whole_refill_recover_checked',False),('continuation_id',''),('continuation',None),
])
def test_post_transfer_rejection_is_rollback_free(field,value):
    p=ready();l=ledger();before=(l.state.E_c,l.state.B_H,l.refill)
    d=attempt(p,l,verifier=lambda x:verified(x,**{field:value}))
    assert d.reason=='transfer_post_state_rejected'
    assert before==(l.state.E_c,l.state.B_H,l.refill)
    assert not d.full_funding_verified and d.amount_J==0


def test_missing_stale_untyped_or_raising_verifier_cannot_mutate_accounts():
    for callback,reason in [(None,'verified_funding_plan_required'),
                            (lambda x:None,'transfer_verifier_bad_result')]:
        p=ready();l=ledger();d=attempt(p,l,verifier=callback)
        assert d.reason==reason and l.refill==0
    def raises(x):raise RuntimeError('injected independent replay error')
    p=ready();l=ledger()
    assert attempt(p,l,verifier=raises).reason=='transfer_verifier_exception'
    assert l.refill==0
    for budget in [funding(t=.019),funding(signature='other')]:
        p=ready();l=ledger();d=attempt(p,l,budget=budget)
        assert d.reason=='funding_plan_stale_or_wrong_state' and l.refill==0


def test_actual_negative_balance_is_reported_and_never_clipped():
    p=ready();l=ledger();l.settle(.1,P_a=21.,p_H=0.)
    before=l.state.b_E
    d=attempt(p,l)
    assert d.reason=='actual_floor_violation' and l.state.b_E==before<0
    assert l.refill==0


def test_mutating_callback_is_detected_even_when_it_raises():
    p=ready();l=ledger()
    def bad(proposal):
        l.settle(.01,P_a=.1,p_H=0.)
        raise RuntimeError('not a read-only verifier')
    with pytest.raises(RuntimeError,match='mutated'):attempt(p,l,verifier=bad)
    assert l.refill==0 # caller violation is detected, not hidden by rollback.


@pytest.mark.parametrize('kwargs',[
    dict(slow_period_s=0),dict(max_contact_gap_s=0),dict(no_contact_dwell_s=-1),
    dict(transfer_rate_J_s=-1),dict(target_B_H_J=float('nan')),dict(eta_E_J=-1),
])
def test_invalid_coefficients_rejected(kwargs):
    with pytest.raises(ValueError):replace(RecoveryConfig(),**kwargs)
