"""Actual round gates and exact native fixed-suffix paid-rebase contracts.

The seed is a labeled component snapshot, not the continuous Stage9 run.
Synthetic contact-history variations test admission only; native rebase tests
independently replay the unchanged plant and physically realized torque.
"""
import copy
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout
from kuka_table_sim.continuous_demo import private_clone,physical_nominal,Predictor,DemoConfig,plan_prefix
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.demo_recovery import _rate_admission
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,batch_commit
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot,snapshot_signature
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.dual_supervisor import Mode,ReserveMessage
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route
from kuka_table_sim.stage3_supervised_study import prepare_entry
from kuka_table_sim.stage9_rounds import TrackRefill,onset_gate


@pytest.fixture(scope='module')
def seed():
    source,snapshot,_=prepare_entry()
    sim=snapshot.fork(source);sim.data.qfrc_actuator[:]=snapshot.previous
    program=CompositeHand(())
    paid=PaidRecovery(RecoveryConfig(no_contact_dwell_s=.3,max_contact_gap_s=.0003,
        transfer_rate_J_s=.003,target_B_H_J=.008,eta_E_J=.015,eta_H_J=.00115))
    observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.0065,9.,.008),paid,program)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    now=float(sim.data.time)
    for i in range(1205):paid.observe_contact(now-.301+i*.00025,False)
    assert paid.contact.dwell_ready and abs(paid.contact.time_s-now)<1e-10
    initial=FastSnapshot.capture(sim,observer.ledger)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=.08))
    identity=RouteIdentity.capture(common,hand_trace_id=program.fingerprint(),
        reference_id='stage9-component-fixed-backup',pending_id='no-task-prefix')
    cert=certify_route(common,initial,np.empty((0,7)),identity=identity,
        prefix_phase='Track',ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    return sim,cert


@pytest.fixture
def case(seed):
    source,cert=seed
    sim=private_clone(source,source.power_observer.known_hand)
    manager=SimpleNamespace(mode=Mode.TRACK,terminal_latched=False,
        theta_sw=np.array([.1,.00115]),theta_qp=np.array([.1,.00115]),_queue=[])
    config=SimpleNamespace(eta_E_J=.015,eta_H_J=.00115,lambda_E=200.,lambda_H=(4.,4.))
    return sim,manager,cert,config


@pytest.fixture(scope='module')
def track_certificate(seed):
    sim,_=seed;s=FastSnapshot.capture(sim,sim.power_observer.ledger)
    hand=sim.power_observer.known_hand
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=.08))
    requested,_=physical_nominal(sim,s,common)
    tau=apply_torque_limits(requested,s.previous,sim.arm.torque_limit,
        np.asarray(common.config.limits.slew_Nm_s),.001)
    replay=FastReplay(sim,hand=hand,sim_truth=True,
        limits=replace(common.config.limits,force_low_N=6.))
    identity=RouteIdentity.capture(common,prefix_replay=replay,
        hand_trace_id=hand.fingerprint(),reference_id='stage9-true-nominal-one-step',
        pending_id='one-exact-nominal-task-command')
    cert=certify_route(common,s,tau[None,:],identity=identity,prefix_phase='Track',
        prefix_replay=replay,ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    return cert,tau


def balances(sim):
    l=sim.power_observer.ledger
    return (l.state.E_c,l.state.B_H,l.refill,*l.closure())


def test_paid_track_jump_retains_entire_exact_native_fixed_suffix(case):
    sim,m,cert,c=case;helper=TrackRefill();before=balances(sim)
    result=helper.step(sim,m,cert,0,c)
    assert result['paid'] and result['reason']=='paid_Track_transfer'
    assert result['amount_J']==pytest.approx(.00003)
    assert sim.power_observer.ledger.state.E_c==before[0]-result['amount_J']
    assert sim.power_observer.ledger.state.B_H==before[1]+result['amount_J']
    assert abs(result['jump_sum_error_J'])<1e-15
    assert max(abs(x) for x in result['closure_error_J'])<1e-15
    route=result['cert'];assert route is not cert and route.feasible
    assert route.terminal.feasible and result['cursor']==0
    assert not result['remaining_task_prefix_reused']
    np.testing.assert_array_equal(route.commands,cert.commands)
    assert np.min(route.trace['balances'])>=0
    assert np.max(route.trace['balances'][:,1])<=.008
    post=FastSnapshot.capture(sim,sim.power_observer.ledger)
    cached=route.step(0,post,route.identity)
    fresh=FastReplay(sim,hand=sim.power_observer.known_hand,sim_truth=True,
        limits=route._prefix_replay.limits).replay(post,route.commands[0])
    assert fresh.accepted
    np.testing.assert_array_equal(cached.final_state,fresh.final_state)
    np.testing.assert_array_equal(cached.trace['balances'],fresh.trace['balances'])


def test_no_duplicate_or_accumulated_slow_payment(case):
    sim,m,cert,c=case;helper=TrackRefill()
    helper.last_payment_s=float(sim.data.time)-.2
    r=helper.step(sim,m,cert,0,c)
    assert r['amount_J']==pytest.approx(.003*.01)  # no missed-tick catch-up
    before=balances(sim)
    r2=helper.step(sim,m,r['cert'],0,c)
    assert not r2['paid'] and r2['reason']=='slow_tick_not_due'
    assert balances(sim)==before


@pytest.mark.parametrize('kind,reason',[
    ('active_zero_power','contact_freezes_transfer'),
    ('recontact','contact_freezes_transfer'),
    ('not_dwelled','no_contact_dwell_pending'),
    ('stale_contact','current_contact_sample_required'),
    ('Recover','Track_required'),
    ('terminal','terminal_latch_denies_transfer'),
    ('E_guard','current_raw_E_guard'),
    ('H_guard','current_raw_H_guard'),
    ('not_cap_target','refill_target_must_equal_actual_human_cap'),
    ('zero_rate','no_admissible_payment_amount'),
])
def test_track_payment_gate_rejections_never_mutate_actual_accounts(case,kind,reason):
    sim,m,cert,c=case;paid=sim.power_observer.paid
    if kind in ('active_zero_power','recontact'):
        paid.contact=replace(paid.contact,contact_active=True,dwell_ready=False,
            recontact=kind=='recontact',no_contact_since_s=None,no_contact_duration_s=0.)
    elif kind=='not_dwelled':paid.contact=replace(paid.contact,dwell_ready=False)
    elif kind=='stale_contact':paid.contact=replace(paid.contact,time_s=paid.contact.time_s-.001)
    elif kind=='Recover':m.mode=Mode.RECOVER
    elif kind=='terminal':m.terminal_latched=True
    elif kind=='E_guard':m.theta_sw[0]=3.
    elif kind=='H_guard':m.theta_sw[1]=.0065
    elif kind=='not_cap_target':paid.config=replace(paid.config,target_B_H_J=.007)
    elif kind=='zero_rate':paid.config=replace(paid.config,transfer_rate_J_s=0.)
    before=balances(sim);r=TrackRefill().step(sim,m,cert,0,c)
    assert not r['paid'] and r['reason']==reason
    assert balances(sim)==before and r['cert'] is None


def test_terminal_observation_cannot_be_cleared_by_caller(case):
    sim,m,cert,c=case;helper=TrackRefill();m.terminal_latched=True
    assert not helper.step(sim,m,cert,0,c)['paid']
    m.terminal_latched=False
    assert helper.step(sim,m,cert,0,c)['reason']=='terminal_latch_denies_transfer'


def test_current_due_reserve_must_be_delivered_and_future_E_bound_is_preserved(case):
    sim,m,cert,c=case;now=float(sim.data.time);before=balances(sim)
    p=ReserveMessage(1,now,now,now,4.,0.,'due')
    m._queue=[(now,0,1,p)]
    assert TrackRefill().step(sim,m,cert,0,c)['reason']=='due_reserve_packet_must_be_delivered_first'
    p=replace(p,available_at=now+.002)
    m._queue=[(p.available_at,0,1,p)]
    r=TrackRefill().step(sim,m,cert,0,c)
    assert not r['paid'] and balances(sim)==before


def test_old_budget_dependent_task_prefix_cannot_be_reused_after_payment(case):
    sim,m,cert,c=case;old=copy.copy(cert);old.prefix_steps=1
    before=balances(sim);r=TrackRefill().step(sim,m,old,0,c)
    assert r['reason']=='unconsumed_task_prefix_requires_new_zero_optimum_proof'
    assert balances(sim)==before


@pytest.mark.parametrize('kind',['reject','exception'])
def test_optional_nominal_prefix_rejection_leaves_actual_banks_untouched(case,track_certificate,kind):
    sim,m,_,c=case;cert,_=track_certificate;before=balances(sim)
    seen=[]
    def check(entire,partial):
        seen.append((entire,partial))
        assert entire.feasible and partial.feasible
        if kind=='exception':raise ValueError('explicit admission failure injection')
        return False,{'reason':'explicit nonzero-optimum rejection injection'}
    r=TrackRefill().step(sim,m,cert,0,c,nominal_prefix_admission=check)
    assert len(seen)==1 and not r['paid'] and balances(sim)==before
    assert r['reason']==('nominal_prefix_admission_exception' if kind=='exception'
                         else 'nominal_prefix_admission_rejected')


def test_optional_actual_zero_optimum_Track_prefix_rebases_both_plans_and_matches_truth(case,track_certificate):
    sim,m,_,c=case;cert,nominal_tau=track_certificate;seen=[]
    def check(entire,partial):
        # Commands are the actual processed nominal controller command, not
        # an old QP solution relabeled nominal; both account variants retain it.
        for route in (entire,partial):
            np.testing.assert_array_equal(route.commands[0],nominal_tau)
            admitted,info=_rate_admission(route,m,c)
            assert admitted and info['method']=='global_theta_envelope'
            seen.append(info)
            s=route.snapshots[0]
            predictor=Predictor(sim,hand=sim.power_observer.known_hand,
                normal_time_scale=1.05,limits=route._prefix_replay.limits,
                config=DemoConfig())
            result=predictor.replay(s,nominal_tau)
            _,upper,_=predictor.local_power_rows(s,nominal_tau,m.theta_qp)
            assert result.accepted and np.all(upper>=-1e-8)
        return True,{'method':'two_global_zero_optimum_envelopes','checked':len(seen)}
    r=TrackRefill().step(sim,m,cert,0,c,nominal_prefix_admission=check)
    assert r['paid'] and r['remaining_task_prefix_reused']
    assert r['nominal_prefix_admission']['checked']==2
    route=r['cert'];s=FastSnapshot.capture(sim,sim.power_observer.ledger)
    cached=route.step(0,s,route.identity)
    independent=FastReplay(sim,hand=sim.power_observer.known_hand,sim_truth=True,
        limits=route._prefix_replay.limits).replay(s,nominal_tau)
    assert independent.accepted
    np.testing.assert_array_equal(cached.final_state,independent.final_state)
    np.testing.assert_array_equal(cached.trace['balances'],independent.trace['balances'])


def test_three_step_zero_optimum_queue_payment_then_actual_native_batch(case):
    """One paid jump, a whole real nominal queue, and independent native replay."""
    sim,m,_,c=case;hand=sim.power_observer.known_hand
    cfg=DemoConfig()
    planned,error=plan_prefix(sim,hand,3,[m.theta_qp.copy() for _ in range(3)],cfg,
        mode=Mode.TRACK,raw_thresholds=[m.theta_sw.copy() for _ in range(3)])
    assert error is None,error
    assert len(planned['rows'])==3 and all(r['qp_status']=='solved_nominal'
        and r['qp_delta_peak_Nm']==0 for r in planned['rows'])
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=.08))
    replay=FastReplay(sim,hand=hand,sim_truth=True,
        limits=replace(common.config.limits,force_low_N=6.))
    identity=RouteIdentity.capture(common,prefix_replay=replay,
        hand_trace_id=hand.fingerprint(),reference_id='stage9-actual-three-step-nominal',
        pending_id='three-actual-nominal-commands')
    initial=FastSnapshot.capture(sim,sim.power_observer.ledger)
    cert=certify_route(common,initial,planned['commands'],identity=identity,
        prefix_phase='Track',prefix_replay=replay,ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    def admission(entire,partial):
        for route in (entire,partial):
            assert route.prefix_steps==3
            expected=np.array([r['qp']['torque_Nm'] for r in planned['rows']])
            np.testing.assert_array_equal(route.commands[:3],expected)
            valid,info=_rate_admission(route,m,c)
            if not valid or info['method']!='global_theta_envelope':return False,info
        return True,dict(method='bound_three_step_both_global_envelopes')
    payment=TrackRefill().step(sim,m,cert,0,c,nominal_prefix_admission=admission)
    assert payment['paid'] and payment['remaining_task_prefix_reused']
    paid=payment['cert'];before=FastSnapshot.capture(sim,sim.power_observer.ledger)
    independent=FastReplay(sim,hand=hand,sim_truth=True,limits=paid._prefix_replay.limits)
    virtual=before
    for k in range(3):
        result=independent.replay(virtual,paid.commands[k])
        assert result.accepted,result.reasons
        virtual=replace(virtual,state=result.final_state,
            E_c=float(result.trace['balances'][-1,0]+virtual.E_min),
            B_H=float(result.trace['balances'][-1,1]),previous=result.trace['tau_a'][-1])
    applied=batch_commit(sim,paid,0,3,policy_modes=['nominal']*3,
        pending_commands=paid.commands[:3])
    assert applied.fast_steps==3 and applied.native_steps==12
    assert snapshot_signature(applied.final_snapshot)==snapshot_signature(virtual)
    assert snapshot_signature(applied.final_snapshot)==snapshot_signature(paid.snapshots[3])
    actual=np.array([[r['b_E'],r['B_H']] for r in applied.native_rows])
    np.testing.assert_array_equal(actual,paid.trace['balances'][:12])
    assert max(abs(x) for x in sim.power_observer.ledger.closure())<1e-14


@pytest.mark.parametrize('kind',['hand_revision','model_revision','account_revision'])
def test_actual_source_must_match_same_known_input_model_and_snapshot(case,kind):
    sim,m,cert,c=case
    if kind=='hand_revision':sim.power_observer.known_hand=CompositeHand(())
    elif kind=='model_revision':sim.model.opt.timestep*=1.01
    else:sim.power_observer.ledger.state.B_H+=1e-6  # explicit corruption injection
    before=balances(sim);r=TrackRefill().step(sim,m,cert,0,c)
    assert not r['paid'] and balances(sim)==before
    assert 'match' in r['reason'] or 'boundary' in r['reason']


def test_failed_full_pair_rebase_rejects_before_actual_mutation(case,monkeypatch):
    import kuka_table_sim.stage9_rounds as module
    sim,m,cert,c=case;before=balances(sim)
    monkeypatch.setattr(module,'rebase_certificate',lambda *a:SimpleNamespace(
        feasible=False,first_failure={'kind':'injected_future_human_floor'}))
    r=TrackRefill().step(sim,m,cert,0,c)
    assert r['reason']=='post_payment_joint_continuation_rejected'
    assert balances(sim)==before


@pytest.mark.parametrize('channel',['E','H'])
def test_entire_remaining_refill_and_empirical_pair_margin_required(case,channel):
    sim,m,cert,c=case;before=balances(sim)
    if channel=='E':c.eta_E_J=3.
    else:c.eta_H_J=.01
    r=TrackRefill().step(sim,m,cert,0,c)
    assert not r['paid'] and r['insufficient']
    assert r['reason']=='entire_refill_cannot_preserve_joint_reserve'
    assert balances(sim)==before


def test_tiny_final_payment_stops_at_actual_cap_without_spill(case):
    from kuka_table_sim.recovery_certificate import rebase_certificate
    sim,m,cert,c=case;ledger=sim.power_observer.ledger
    old=FastSnapshot.capture(sim,ledger);delta=.008-old.B_H-.000005
    post=replace(old,E_c=old.E_c-delta,B_H=old.B_H+delta)
    covered=rebase_certificate(cert,0,post)
    assert covered.feasible
    ledger.paid_refill(delta)
    r=TrackRefill().step(sim,m,covered,0,c)
    assert r['paid'] and r['target_ready']
    assert r['amount_J']==pytest.approx(.000005)
    assert ledger.state.B_H==.008 and ledger.spill_H==0
    ready=TrackRefill().step(sim,m,r['cert'],0,c)
    assert ready['reason']=='actual_target_ready' and not ready['paid']


def gate(case,**changes):
    sim,m,cert,c=case;now=float(sim.data.time)
    s=replace(FastSnapshot.capture(sim,sim.power_observer.ledger),B_H=.008)
    values=dict(snapshot=s,contact=sim.power_observer.paid.contact,mode=m.mode,
        terminal_latched=False,cap_J=.008,continuation_ready=True,
        previous_end_s=now-.4,now=now,capture_ready=True)
    values.update(changes)
    return onset_gate(**values)


def test_next_round_opens_only_on_actual_full_captured_Track_with_pair(case):
    assert gate(case)['ready']
    sim,*_=case;initial=FastSnapshot.capture(sim,sim.power_observer.ledger)
    assert 'actual_human_bank_not_full' in gate(case,snapshot=initial)['reasons']
    assert gate(case,snapshot=replace(initial,B_H=.008-5e-13))['ready']
    assert not gate(case,snapshot=replace(initial,B_H=.008-2e-12))['ready']


@pytest.mark.parametrize('kind,reason',[
    ('active_zero_force','independent_contact_active'),
    ('dwell','continuous_no_contact_dwell_pending'),
    ('stale','current_contact_sample_required'),
    ('ongoing_previous','previous_input_not_ended'),
    ('mode','captured_Track_required'),
    ('capture','capture_not_ready'),
    ('pair','new_input_pair_continuation_required'),
    ('terminal','terminal_latch'),
])
def test_next_round_activity_not_zero_power_and_all_admission_conditions(case,kind,reason):
    sim,*_=case;contact=sim.power_observer.paid.contact;changes={}
    if kind=='active_zero_force':changes['contact']=replace(contact,contact_active=True)
    elif kind=='dwell':changes['contact']=replace(contact,dwell_ready=False)
    elif kind=='stale':changes['contact']=replace(contact,time_s=contact.time_s-.001)
    elif kind=='ongoing_previous':changes['previous_end_s']=float(sim.data.time)
    elif kind=='mode':changes['mode']=Mode.RECOVER
    elif kind=='capture':changes['capture_ready']=False
    elif kind=='pair':changes['continuation_ready']=False
    else:changes['terminal_latched']=True
    result=gate(case,**changes)
    assert not result['ready'] and reason in result['reasons']


def test_independent_contact_reentry_restarts_full_dwell(case):
    sim,*_=case;p=sim.power_observer.paid;now=float(sim.data.time)
    p.observe_contact(now+.00025,True)
    p.observe_contact(now+.0005,False)
    s=replace(FastSnapshot.capture(sim,sim.power_observer.ledger),B_H=.008)
    r=onset_gate(s,p.contact,Mode.TRACK,False,.008,True,now-.4,now+.0005)
    assert not r['ready'] and p.contact.no_contact_duration_s==0
    assert 'continuous_no_contact_dwell_pending' in r['reasons']
