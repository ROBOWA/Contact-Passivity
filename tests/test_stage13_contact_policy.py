"""Scoped policy tests, including explicit synthetic diagnostics vs native runs.

Synthetic Fn traces test row selection only; they are NOT empirical force cases.
Actual matched native cases are separately recorded by the A experiment driver.
"""
import copy
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from kuka_table_sim.contact_policy import contact_credit_cap,attach_native_diagnostics
from kuka_table_sim.contact_governor import ContactGovernedCircle
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.dual_fast_step import FastLimits,FastReplay,FastSnapshot
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.force_control import SEARCH,SLIDE,HOLD


def test_credit_caps_only_certified_nonnegative_eligible_no_signed_power():
    fn=np.array([.5,2.75,5.,13.,14.,15.])
    cap,credit=contact_credit_cap(fn,fn,eligible_W=2.,stable=True,model_valid=True)
    np.testing.assert_allclose(cap,[0,.5,1,1,.5,0]);np.testing.assert_allclose(credit,2*cap)
    for kw in [dict(stable=False),dict(model_valid=False),dict(first_contact=True),dict(searching=True)]:
        args=dict(stable=True,model_valid=True,eligible_W=2.);args.update(kw)
        assert not contact_credit_cap(fn,fn,**args)[1].any()
    for invalid in [-.01,0.,15.015]:
        x=np.array([10.,invalid,10.,10.])
        assert not contact_credit_cap(x,x,eligible_W=2.,stable=True,model_valid=True)[1].any()
    with pytest.raises(ValueError):contact_credit_cap(fn,fn,eligible_W=-1.)
    with pytest.raises(ValueError):contact_credit_cap(fn,np.array([]))


@pytest.fixture(scope='module')
def nominal():
    sim=make_circle_sim(record=False);sim.advance(sim.steps_for(12.))
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1))
    snapshot=FastSnapshot.capture(sim,sim.power_observer.ledger)
    return sim,snapshot,snapshot.previous


def test_native_advisory_only_affine_upper_retained_and_other_rows_still_reject(nominal):
    sim,s,tau=nominal
    legacy=FastReplay(sim,sim_truth=True,limits=FastLimits(force_low_N=None))
    advisory=FastReplay(sim,sim_truth=True,limits=replace(legacy.limits,native_force_upper_advisory=True))
    a=legacy.replay(s,tau);assert a.accepted
    trace=copy.deepcopy(a.trace);trace['Fn'][1]=15.015;trace['Fn_end'][3]=15.016
    assert max(legacy.hard_values(s,trace)[0])>0
    assert max(advisory.hard_values(s,trace)[0])<=0
    assert 'force_upper_N:1' in advisory.hard_values(s,trace,affine=True)[1]
    assert max(advisory.hard_values(s,trace,affine=True)[0])>0
    predictor=FastReplay(sim,normal_time_scale=1.05,limits=advisory.limits)
    assert max(predictor.hard_values(s,trace)[0])>0  # advisory does not leak into predictor
    linear=advisory.linearize(s,tau)
    assert any(n.startswith('force_endpoint_upper_N:') for n in linear['hard_names'])
    trace['v'][0,0]=3.
    assert max(advisory.hard_values(s,trace)[0])>0  # independent joint-speed row
    # Missing force evidence is not permission to admit a rollout.
    del trace['Fn_end']
    with pytest.raises(KeyError):advisory.hard_values(s,trace,affine=True)
    with pytest.raises(KeyError):advisory.hard_values(s,trace)
    trace['Fn_end']=np.full(4,np.nan)
    with pytest.raises(ValueError,match='finite'):advisory.hard_values(s,trace)


def test_native_trace_diagnostics_and_credit_parity(nominal):
    sim,s,tau=nominal
    truth=FastReplay(sim,sim_truth=True,limits=FastLimits(force_low_N=None,native_force_upper_advisory=True))
    r=truth.replay(s,tau);assert r.accepted and r.native_force_upper_advisory
    rows=[dict(task_force=np.array([0.,0.,fn]),c_T=0.,c_R=0.) for fn in r.trace['Fn']]
    attach_native_diagnostics(rows,r.trace)
    for i,row in enumerate(rows):
        assert row['native_Fn_end_N']==r.trace['Fn_end'][i]
        assert row['contact_booked_credit_W']==0.
    rows[0]['c_T']=1.
    with pytest.raises(ValueError,match='provider'):attach_native_diagnostics(rows,r.trace)


def test_verifier_policy_cannot_be_committed_under_legacy_ledger(nominal):
    from kuka_table_sim.dual_fast_step import execute_verified_candidate
    from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
    from kuka_table_sim.recovery_certificate import RouteIdentity
    sim,s,tau=nominal
    limits=FastLimits(force_low_N=None,native_force_upper_advisory=True)
    r=FastReplay(sim,sim_truth=True,limits=limits).replay(s,tau)
    steps=sim.n_steps
    with pytest.raises(ValueError,match='policy mismatch'):execute_verified_candidate(sim,s,tau,r)
    assert sim.n_steps==steps
    strict=CommonBrakeRollout(sim,config=BrakeConfig())
    loose=CommonBrakeRollout(sim,config=BrakeConfig(limits=limits))
    a=RouteIdentity.capture(strict,hand_trace_id='same',reference_id='same',pending_id='same')
    b=RouteIdentity.capture(loose,hand_trace_id='same',reference_id='same',pending_id='same')
    assert a.configuration_sha256!=b.configuration_sha256


def governor(nominal):
    sim,_,_=nominal
    return ContactGovernedCircle.from_controller(sim.controller,float(sim.data.time))


def test_search_keeps_circle_phase_smooth_clock_and_hysteresis(nominal):
    c=governor(nominal);t=c.contact_clock.t;phase0=c.circle_phase
    for k in range(10):
        now=t+k*.001;c.contact_clock.advance(now);c._update_fsm(now,4.,c.z_good,0.);c._tangential_reference(now)
    assert c.phase==SEARCH and c.contact_clock.target==0.
    # A native force of 1–5 N cannot prematurely resume the clock.
    for k in range(10,130):
        now=t+k*.001;c.contact_clock.advance(now);c._update_fsm(now,5.5,c.z_good,0.);c._tangential_reference(now)
    assert c.phase==SEARCH and c.circle_phase_rate==0.
    stopped=c.circle_phase
    assert 0.<stopped-phase0<(2*np.pi/c.circle.period_s)*.07
    c.z_d=c.z_good;c.zd_dot=c.zd_ddot=0.
    for k in range(19):
        now=t+.13+k*.001;c.contact_clock.advance(now);c._update_fsm(now,6.1,c.z_good,0.)
    assert c.phase==SEARCH
    now+=.001;c.contact_clock.advance(now);c._update_fsm(now,6.1,c.z_good,0.)
    c._tangential_reference(now)
    assert c.phase==SLIDE and c.circle_phase==pytest.approx(stopped) and c.circle_phase_rate==0.
    c.contact_clock.advance(now+.1);c._tangential_reference(now+.1)
    assert c.circle_phase>stopped and c.circle_phase_rate==pytest.approx(2*np.pi/c.circle.period_s)


def test_negative_sample_enters_bounded_search_and_timeout_holds(nominal):
    c=governor(nominal);t=c.contact_clock.t
    for k in range(10):
        c.contact_clock.advance(t+k*.001);c._update_fsm(t+k*.001,-.01,c.z_good,0.)
    assert c.phase==SEARCH
    c.contact_clock.advance(t+4.1);c._update_fsm(t+4.1,0.,c.z_good,0.)
    assert c.phase==HOLD and c.contact_clock.target==0.
    c._tangential_reference(t+4.1)  # no legacy circle domain exception


def test_reference_floor_and_bumpless_force_reentry(nominal):
    c=governor(nominal);t=c.contact_clock.t
    c._begin_search(t,c.z_good,0.);c.z_d=c.search_floor-.00001
    with pytest.raises(RuntimeError,match='declared floor'):c._tangential_reference(t)
    c.z_d=c.z_good;c.zd_dot=c.zd_ddot=0.
    c._enter_contact(t,c.z_good,6.1)
    c.contact_resuming=False  # normal position blend finished at 100ms
    a,b=c._force_desired(t+.09999),c._force_desired(t+.10001)
    assert abs(b-a)<.001 and b<7.  # no premature jump back to 10N


def test_enabled_nominal_circle_matches_legacy_before_contact_deficit(nominal):
    old=copy.deepcopy(nominal[0].controller);new=governor(nominal);t=new.contact_clock.t
    for k in range(30):
        now=t+k*.001;new.contact_clock.advance(now)
        for a,b in zip(old._tangential_reference(now),new._tangential_reference(now)):
            np.testing.assert_allclose(a,b,atol=1e-14,rtol=0)


def test_legacy_circle_still_raises_in_search(nominal):
    c=copy.deepcopy(nominal[0].controller);c.phase=SEARCH
    with pytest.raises(RuntimeError,match='uninterrupted'):c._tangential_reference(12.)


def test_authentic_archived_H_guard_bank_pair_remains_protective():
    # Original S5_D2 ticks 61.516/61.517, source manifest in A brake audit.
    from kuka_table_sim.dual_supervisor import (DualSupervisor,SupervisorConfig,
        ReserveMessage,ContinuationRef,ContinuationVerification,SettledBalances)
    def verified(ref,now,sig):
        return ContinuationVerification(True,sig,now,now+.1,True,True,True,command_suffix='contract')
    m=DualSupervisor(SupervisorConfig(eta_E_J=.015,eta_H_J=.00115))
    t=61.509
    m.initialize(t,ReserveMessage(63,t,t,t,.0008938179866597729,.001148148195234435,'archived'),
        ContinuationRef('archived','state',t), 'state',verified)
    before=m.fast_tick(61.516,SettledBalances(61.516,1.6998951519387266,.0023074016198983394),'state',verified)
    after=m.fast_tick(61.517,SettledBalances(61.517,1.699820722801042,.0022740665375009716),'state',verified)
    assert before.mode=='Track' and before.qp_allowed
    assert after.mode=='Brake' and after.guard=='human' and not after.qp_allowed
