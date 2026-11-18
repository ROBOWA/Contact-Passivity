"""Synthetic immutable certificate clock/guard tests; no physical proof claims."""
from types import SimpleNamespace

import numpy as np
import pytest

from kuka_table_sim.demo_supervision import (
    clone_supervisor,preflight_block,route_ref,route_verifier,
)
from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.dual_supervisor import ReserveMessage,SettledBalances
from kuka_table_sim.recovery_certificate import ExactRecoveryCertificate
from kuka_table_sim.recovery_supervisor import RecoverySupervisor


def certificate(phases=('Track','Track','Delay','Brake','Yield','Yield'),
                bE=None,BH=None,powers=None):
    m=len(phases);bE=np.asarray([1.]*(m+1) if bE is None else bE,float)
    BH=np.asarray([.05]*(m+1) if BH is None else BH,float)
    snapshots=tuple(FastSnapshot(np.array([1.+i*.001,0.]),1.+bE[i],BH[i],1.,None,None,np.zeros(7))
                    for i in range(m+1))
    balances=np.concatenate([np.linspace([bE[i],BH[i]],[bE[i+1],BH[i+1]],5)[1:] for i in range(m)])
    powers=np.zeros(m*4) if powers is None else np.repeat(powers,4)
    replay=SimpleNamespace(model_sha256='frozen-model',timing=SimpleNamespace(control_interval=4,control_period=.001))
    common=SimpleNamespace(replay=replay)
    return ExactRecoveryCertificate(True,None,SimpleNamespace(model_sha256='frozen-model'),
        snapshots,np.zeros((m,7)),np.zeros((m,7)),tuple(phases),
        dict(balances=balances,pH=powers),2,SimpleNamespace(feasible=True),{},0.,{},None,common,replay)


def manager(cert,R_E=.1,R_H=.001):
    s=RecoverySupervisor(event_prefix='forecast-test');t=float(cert.snapshots[0].state[0])
    ref=route_ref(cert,0,t,'initial')
    d=s.initialize(t,ReserveMessage(0,t,t,t,R_E,R_H,'initial'),ref,
                   snapshot_signature(cert.snapshots[0]),route_verifier)
    assert d.failure is None
    s.note_slow_sample(t)
    return s


def test_clone_isolates_mutable_bookkeeping_without_copying_certificate_graph():
    cert=certificate();s=manager(cert);c=clone_supervisor(s)
    assert c is not s and c.continuation is s.continuation
    assert c.continuation.payload[0] is cert
    c.theta_qp[0]=42;c.theta_sw[0]=42;c.events.append({'kind':'new-shadow-event'})
    c._queue.append((2.,2,2,'test'))
    assert s.theta_qp[0]!=42 and s.theta_sw[0]!=42
    assert c.events[0] is s.events[0] # history is append-only, shared readonly
    assert len(c.events)==len(s.events)+1 and not s._queue


def test_direct_and_bound_route_verifiers_validate_current_state_time_and_model_stamp():
    cert=certificate();ref=route_ref(cert,0,1.,'route');sig=snapshot_signature(cert.snapshots[0])
    assert route_verifier(ref,1.,sig).valid
    assert route_verifier(cert)(ref,1.,sig).valid
    assert not route_verifier(ref,1.001,sig).valid
    assert not route_verifier(ref,1.,'other').valid
    cert._prefix_replay.model_sha256='changed'
    assert not route_verifier(ref,1.,sig).valid


def test_nominal_plan_brakes_and_hands_off_using_yield_only_future_power():
    # The preceding Brake interval has positive outgoing power; first piY
    # command must not retroactively label that interval as strict Yield.
    cert=certificate(powers=[0.,0.,.01,.02,0.,0.]);s=manager(cert)
    p=preflight_block(s,cert,0,6)
    assert p.count==6 and p.manager.failure is None
    assert p.policy_modes==['nominal','nominal','certified','certified','fixed_yield','fixed_yield']
    assert p.rows[4]['mode']=='Yield' and not p.rows[4]['qp_allowed']
    assert p.manager.strict_yield_entry_time==pytest.approx(1.004)
    assert p.manager._last_tick==pytest.approx(1.005)
    assert p.manager.continuation.payload==(cert,5)
    assert s._last_tick is None and s.strict_yield_entry_time is None
    assert len(s.events)<len(p.manager.events)
    assert tuple(p)==(p.shadow,p.tickrows,p.policy_modes,p.first_guard_index,p.count)


def test_actual_h_guard_marks_ready_prefix_pending_without_any_later_qp():
    cert=certificate(BH=[.05,.0005,.0005,.0005,.0005,.0005,.0005]);s=manager(cert)
    p=preflight_block(s,cert,0,6)
    assert p.first_guard_index==1
    assert p.rows[1]['guard']=='human' and p.rows[1]['mode']=='Brake'
    assert p.policy_modes[1]=='pending'
    assert all(not r['qp_allowed'] for r in p.rows[1:])
    assert p.manager.failure is None and p.manager.mode.value=='Yield'


def test_both_guards_prioritize_e_and_keep_permanent_terminal_destination():
    cert=certificate(bE=[1.,.05,.05,.05,.05,.05,.05],BH=[.05,.0005,.0005,.0005,.0005,.0005,.0005])
    p=preflight_block(manager(cert),cert,0,6)
    assert p.rows[1]['guard']=='controller' and p.manager.terminal_latched
    assert p.manager.mode.value=='TerminalYield' and p.manager.terminal_latch_time==pytest.approx(1.001)
    with pytest.raises(PermissionError):p.manager.request_resume()


def test_already_done_first_guard_is_reused_without_second_fast_tick():
    cert=certificate();s=manager(cert)
    snapshot=cert.snapshots[0];s.fast_tick(1.,SettledBalances(1.,*snapshot.balances),
                                         snapshot_signature(snapshot),route_verifier)
    old=len([e for e in s.events if e['kind']=='actual_balance_sample'])
    p=preflight_block(s,cert,0,2,first_tick_done=True)
    assert p.rows[0]['first_tick_reused']
    assert len([e for e in p.manager.events if e['kind']=='actual_balance_sample'])==old+1
    assert p.manager._last_tick==pytest.approx(1.001)
    with pytest.raises(ValueError,match='same-time'):
        preflight_block(manager(cert),cert,0,1,first_tick_done=True)


def test_delayed_paired_reserves_use_max_queued_send_order_and_raw_jump_priority():
    phases=('Track',)*14+('Delay','Brake','Yield','Yield')
    cert=certificate(phases=phases);s=manager(cert)
    s.schedule_reserve(ReserveMessage(8,1.,1.,1.002,100.,100.,'huge-paired-jump'),1.)
    p=preflight_block(s,cert,0,len(phases))
    assert p.first_guard_index==2
    assert p.rows[2]['raw_theta_J'][0]>100 and p.rows[2]['theta_qp_J'][0]==pytest.approx(.101)
    assert not p.rows[2]['qp_allowed'] and p.rows[2]['shaping_update']=='suspended'
    assert p.rows[2]['guard']=='controller' and p.rows[2]['terminal_latched']
    scheduled=[e for e in p.manager.events if e['kind']=='reserve_scheduled']
    assert scheduled[-1]['order']==9 and scheduled[-1]['available_at']==pytest.approx(1.013)
    assert p.manager.reserve.order==9
    assert p.manager.terminal_latched # later smaller reserve does not unlatch


def test_failure_node_is_logged_but_its_command_is_not_admitted():
    cert=certificate(bE=[1.,-.01,-.01,-.01,-.01,-.01,-.01]);s=manager(cert)
    p=preflight_block(s,cert,0,6)
    assert p.count==1 and len(p.rows)==2
    assert p.manager.failure=='actual_controller_floor_crossing'
    assert p.manager.terminal_latched


def test_positive_yield_power_is_not_hidden_by_a_future_handoff():
    cert=certificate(powers=[0.,0.,0.,0.,.001,0.]);s=manager(cert)
    p=preflight_block(s,cert,0,6)
    assert p.count==4 and p.manager.failure=='fixed_yield_entry_unverified'


def test_zero_block_and_explicit_unsupported_dwell_do_not_advance_source():
    cert=certificate();s=manager(cert)
    p=preflight_block(s,cert,len(cert.commands),0)
    assert p.count==0 and not p.rows and p.manager._last_tick is None
    with pytest.raises(NotImplementedError,match='independent copied contact'):
        preflight_block(s,cert,0,1,stop_on_dwell=True)
    with pytest.raises(ValueError,match='exceeds'):preflight_block(s,cert,0,99)


def test_rebound_proof_or_writeable_arrays_cannot_be_preflighted():
    cert=certificate();s=manager(cert)
    cert.commands=cert.commands.copy()
    with pytest.raises(ValueError,match='rebound'):preflight_block(s,cert,0,1)
    cert=certificate();s=manager(cert);cert.commands.flags.writeable=True
    with pytest.raises(ValueError,match='readonly'):preflight_block(s,cert,0,1)
