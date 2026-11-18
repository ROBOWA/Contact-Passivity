"""Pure admission arithmetic/forecast contracts, not native route certificates."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from kuka_table_sim.demo_recovery import (
    refill_wait_steps,_rate_admission,transfer_admission,_certify_fixed_yield_wait,
    prepare_recovery,
)
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.dual_supervisor import Mode,ReserveMessage
from kuka_table_sim.paid_recovery import FundingBudget,TransferProposal
from kuka_table_sim.recovery_supervisor import RecoverySupervisor
from kuka_table_sim.recovery_certificate import ExactRecoveryCertificate
from kuka_table_sim.demo_supervision import preflight_block,route_ref,route_verifier
from kuka_table_sim.dual_supervisor import SettledBalances,YieldEntryVerification


def config():
    return SimpleNamespace(eta_E_J=.005,eta_H_J=.00005,lambda_E=200.,lambda_H=(4.,4.))


def route(initial=None,*,feasible=True):
    initial=initial or FastSnapshot(np.array([1.,0.]),2.,.001,1.,None,.005,np.zeros(7))
    snapshots=tuple(replace(initial,state=np.array([1.+k*.001,0.])) for k in range(4))
    return SimpleNamespace(prefix_steps=2,snapshots=snapshots,commands=np.zeros((3,7)),
        feasible=feasible,first_failure=None if feasible else 'injected_native_floor',
        trace=dict(balances=np.tile(initial.balances,(12,1)),Pa=np.zeros(12),
            spill=np.zeros((12,2)),human_force=np.zeros((12,3))),
        _prefix_replay=SimpleNamespace(timing=SimpleNamespace(control_interval=4)),
        metadata=dict(native_step_s=.00025),_common=SimpleNamespace(hand=None))


def manager():
    m=RecoverySupervisor();m.mode=Mode.YIELD;m.theta_qp[:]=[.1,.0001]
    m.theta_sw=np.array([.1,.0001]);return m


def proposal(cert,delta=.0001,gap=.001):
    s=cert.snapshots[0];funding=FundingBudget('whole',1.,snapshot_signature(s),0.,0.,0.,0.)
    return TransferProposal(1.,snapshot_signature(s),delta,gap,s.balances[0],s.B_H,
                            s.E_c-delta-s.E_min,s.B_H+delta,funding)


@pytest.mark.parametrize('gap,rate,expected',[(0.,.003,0),(.00003,.003,0),
    (.00006,.003,10),(.0008,.04,10),(.00265,.003,880)])
def test_first_payment_now_makes_exact_wait_duration(gap,rate,expected):
    assert refill_wait_steps(gap,rate)==expected


@pytest.mark.parametrize('args',[(.1,0.),(-.1,.1),(float('nan'),.1)])
def test_invalid_paid_schedule_rejected(args):
    with pytest.raises(ValueError):refill_wait_steps(*args)


def test_global_bound_covers_current_qp_raw_and_queued_thresholds_without_forecast(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    cert=route();m=manager()
    monkeypatch.setattr(module,'preflight_block',lambda *a,**k:pytest.fail('unneeded pointwise forecast'))
    valid,info=_rate_admission(cert,m,config())
    assert valid and info['method']=='global_theta_envelope' and info['hypothetical']
    assert info['theta_bound_J'].tolist()==[.1,.0001]


def test_upper_spill_uses_native_joule_over_native_step_rate():
    cert=route();cert.trace['spill'][:,0]=.00025
    valid,info=_rate_admission(cert,manager(),config())
    assert valid and info['E_margin_min']==pytest.approx(179.)


def test_failed_global_envelope_can_use_pointwise_hypothetical_after_stale_huge_message(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    cert=route();m=manager()
    m._queue=[(1.001,0,1,ReserveMessage(0,1.,1.,1.001,10.,1.,'stale'))]
    seen=[]
    def forecast(shadow,cert_,cursor,count):
        seen.append(shadow)
        assert shadow is not m and shadow.mode==Mode.RECOVER and m.mode==Mode.YIELD
        return SimpleNamespace(count=count,first_guard_index=None,manager=SimpleNamespace(failure=None),
            rows=[dict(theta_qp_J=[.1,.0001])]*count)
    monkeypatch.setattr(module,'preflight_block',forecast)
    valid,info=_rate_admission(cert,m,config())
    assert valid and seen and info['method']=='pointwise_hypothetical'
    assert info['global_bound_failed'] and not m.events and m.mode==Mode.YIELD


def test_pointwise_raw_guard_is_rejection_even_when_rate_rows_would_pass(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    cert=route();m=manager();m.theta_qp[:]=[2.,.0001]
    monkeypatch.setattr(module,'preflight_block',lambda *a:SimpleNamespace(count=2,
        first_guard_index=0,manager=SimpleNamespace(failure=None),rows=[]))
    valid,info=_rate_admission(cert,m,config())
    assert not valid and info['guard_index']==0 and 'raw guard' in info['reason']


def test_pointwise_nonzero_required_slack_cannot_be_hidden_as_nominal(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    cert=route();m=manager();m.theta_qp[:]=[2.,.0001]
    monkeypatch.setattr(module,'preflight_block',lambda *a:SimpleNamespace(count=2,
        first_guard_index=None,manager=SimpleNamespace(failure=None),
        rows=[dict(theta_qp_J=[1.01,.0001])]*2))
    valid,info=_rate_admission(cert,m,config())
    assert not valid and info['E_margin_min']<0


def test_no_human_conditional_recovery_cannot_silently_include_a_future_contact():
    cert=route();cert.trace['human_force'][3,1]=.01
    valid,info=_rate_admission(cert,manager(),config())
    assert not valid and info['method']=='no_human_contract_failed'


def test_transfer_rebases_current_and_whole_gap_before_admission_without_mutating_source(monkeypatch):
    import kuka_table_sim.demo_recovery as module
    cert=route();p=proposal(cert);m=manager();seen=[];diagnostics=[]
    def rebase(c,i,s):
        assert c is cert and i==0;seen.append(s)
        return route(s)
    monkeypatch.setattr(module,'rebase_certificate',rebase)
    checked=transfer_admission(p,cert,0,m,config(),diagnostics=diagnostics)
    assert checked.valid and checked.continuation is not None and len(seen)==2
    assert seen[0].B_H==p.post_B_H_J and seen[1].B_H==.002
    assert cert.snapshots[0].B_H==.001 and m.mode==Mode.YIELD and not m.events
    assert checked.whole_refill_recover_checked and diagnostics[-1]['valid']


@pytest.mark.parametrize('kind',['terminal','Recover','cap','time','state','amount','floor'])
def test_invalid_or_unfunded_transfer_rejected_before_actual_mutation(monkeypatch,kind):
    import kuka_table_sim.demo_recovery as module
    cert=route();p=proposal(cert);m=manager()
    if kind=='terminal':m.terminal_latched=True
    elif kind=='Recover':m.mode=Mode.RECOVER
    elif kind=='cap':p=replace(p,full_remaining_refill_J=.005)
    elif kind=='time':p=replace(p,time_s=.9)
    elif kind=='state':p=replace(p,state_signature='other')
    elif kind=='amount':p=replace(p,delta_J=.002)
    monkeypatch.setattr(module,'rebase_certificate',lambda *args:route(feasible=False))
    checked=transfer_admission(p,cert,0,m,config())
    assert not checked.valid and checked.continuation is None and checked.first_failure
    assert cert.snapshots[0].B_H==.001 and not m.events


def exact_wait_route():
    source=route();phases=('Recover','Recover','Yield')
    replay=source._prefix_replay;replay.model_sha256='native-frozen'
    replay.timing.control_period=.001
    trace=dict(source.trace,pH=np.zeros(12),phase=np.repeat(phases,4))
    return ExactRecoveryCertificate(True,None,SimpleNamespace(model_sha256='native-frozen'),
        source.snapshots,source.commands,source.commands.copy(),phases,trace,2,
        SimpleNamespace(feasible=True),{},0.,source.metadata,None,
        SimpleNamespace(replay=replay),replay)


def test_verified_piY_wait_gets_bound_yield_phase_without_weakening_preflight():
    cert=exact_wait_route();m=RecoverySupervisor();s=cert.snapshots[0]
    ref=route_ref(cert,0,1.,'source')
    m.initialize(1.,ReserveMessage(0,1.,1.,1.,.1,.0001,'source'),ref,
                 snapshot_signature(s),route_verifier)
    m.note_slow_sample(1.)
    m.resume_audited_yield(1.,.5,YieldEntryVerification(snapshot_signature(s),1.,
        m.config.fixed_yield_policy_id,True,True,True,True,0.,.003))
    m.fast_tick(1.,SettledBalances(1.,*s.balances,0.),snapshot_signature(s),route_verifier)
    with pytest.raises(ValueError,match='non-Yield command phase'):
        preflight_block(m,cert,0,1,first_tick_done=True)
    marked=_certify_fixed_yield_wait(cert,1,cert.commands,1e-7)
    forecast=preflight_block(m,marked,0,1,first_tick_done=True)
    assert forecast.policy_modes==['fixed_yield'] and forecast.rows[0]['mode']=='Yield'
    assert marked is not cert and cert.phases==('Recover','Recover','Yield')
    assert marked.phases==('Yield','Recover','Yield')
    assert np.all(marked.trace['phase'][:4]=='Yield')
    assert marked._proof_binding[3] is marked.phases
    assert marked._coverage_nonce is not cert._coverage_nonce
    # The following real Recover command still requires the owner's explicit
    # post-payment guarded transition; labeling the wait does not admit it.
    with pytest.raises(ValueError,match='non-Yield command phase'):
        preflight_block(forecast.manager,marked,1,1)


def test_wait_binding_rejects_changed_commands_and_positive_yield_power():
    cert=exact_wait_route();changed=cert.commands.copy();changed[0,0]=.01
    with pytest.raises(ValueError,match='differs from verified'):
        _certify_fixed_yield_wait(cert,1,changed,1e-7)
    cert=exact_wait_route();cert.trace['pH'].flags.writeable=True;cert.trace['pH'][0]=1.01e-7
    cert.trace['pH'].flags.writeable=False
    with pytest.raises(ValueError,match='positive human power'):
        _certify_fixed_yield_wait(cert,1,cert.commands,1e-7)
    with pytest.raises(ValueError,match='fit the verified prefix'):
        _certify_fixed_yield_wait(cert,3,cert.commands,1e-7)


def test_future_committed_input_defers_recovery_without_faking_active_contact():
    m=manager();sim=SimpleNamespace(data=SimpleNamespace(time=1.))
    base=SimpleNamespace(contact_active=lambda t:False,
                         episodes=(SimpleNamespace(start=1.5,end=2.25),))
    c=config();c.no_contact_dwell_s=.3
    prepared,failure=prepare_recovery(sim,base,m,c,None)
    assert prepared is None and failure['stage']=='recovery_prepare_pending_known_contact'
    assert failure['earliest_planned_clearance_s']==2.55
    assert not base.contact_active(1.) and m.mode==Mode.YIELD


def test_definitely_inactive_human_soft_row_is_omitted_below_stale_shaped_H():
    cert=route();m=manager();m.theta_qp[1]=2.
    valid,info=_rate_admission(cert,m,config())
    assert valid and info['human_soft_row_disabled']
    assert info['H_margin_min']==0. and info['theta_bound_J'][1]==2.
    assert info['guard_bound_J'][1]==.0001  # actual raw guard is retained


def test_active_zero_force_branch_is_not_a_conditional_no_contact_recovery():
    from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor
    cert=route();cert._common.hand=SmoothHandAnchor(QuinticAnchor(np.zeros(3),np.zeros(3),0.,1.),0.,0.,start=.99,ramp=.01,hold=.1)
    assert not np.any(cert.trace['human_force'])
    valid,info=_rate_admission(cert,manager(),config())
    assert not valid and info['method']=='no_human_branch_contract_failed'
