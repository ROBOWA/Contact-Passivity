"""Native wiring checks for the new continuous runner, not a full demo claim."""
from dataclasses import replace

import numpy as np
import pytest

from kuka_table_sim import continuous_demo as demo
from kuka_table_sim.demo_runtime import batch_commit,controller_state_hash
from kuka_table_sim.demo_supervision import preflight_block,route_ref,route_verifier
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.dual_supervisor import SupervisorConfig,ReserveMessage,SettledBalances
from kuka_table_sim.recovery_supervisor import RecoverySupervisor


@pytest.fixture(scope='module')
def initial():
    return demo.initialize(demo.DemoConfig())


def test_new_nominal_prefix_is_owned_then_commits_all_native_rows(initial):
    source,base=initial;sim=demo.private_clone(source,base);config=demo.DemoConfig()
    before=demo.state(sim);ctrl=controller_state_hash(sim.controller)
    theta=[np.zeros(2)]*10
    planned,error=demo.plan_prefix(sim,base,10,theta,config,zero_only=True)
    assert error is None
    assert snapshot_signature(demo.state(sim))==snapshot_signature(before)
    assert controller_state_hash(sim.controller)==ctrl and not sim.power_observer.rows
    built,error=demo.ContinuationCache().build(sim,base,planned['commands'],config)
    assert error is None,error
    cert=built['cert'];demo.activate_hand(sim,built['program'])
    manager=RecoverySupervisor(SupervisorConfig(eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    now=float(sim.data.time);ref=route_ref(cert,0,now,'integration-test')
    manager.initialize(now,ReserveMessage(0,now,now,now,*cert.remaining_reserves(0),ref.identifier),ref,snapshot_signature(before),route_verifier)
    manager.fast_tick(now,SettledBalances(now,*before.balances,0.),snapshot_signature(before),route_verifier)
    pre=preflight_block(manager,cert,0,10,first_tick_done=True)
    result=batch_commit(sim,cert,0,10,policy_modes=pre.policy_modes,pending_commands=cert.commands[:10])
    assert result.native_steps==40 and all(r['mode']=='Track' for r in pre.rows)
    assert snapshot_signature(demo.state(sim))==snapshot_signature(cert.snapshots[10])
    assert all(r['p_H']==0. and r['B_H']==before.B_H for r in sim.power_observer.rows)
    assert max(abs(r['ledger_error']).max() for r in sim.power_observer.rows)<1e-12


def test_nonzero_long_queue_shortens_without_touching_source(initial):
    source,base=initial;sim=demo.private_clone(source,base);before=demo.state(sim)
    # The controller row always applies. The absent human row must not be
    # used to request a correction merely because its stale threshold is high.
    theta=[np.array([before.balances[0]+1.,0.])]*20
    planned,error=demo.plan_prefix(sim,base,20,theta,demo.DemoConfig(),zero_only=True)
    assert planned is None and error['stage']=='long_queue_needs_short'
    assert snapshot_signature(demo.state(sim))==snapshot_signature(before)
    assert not sim.power_observer.rows


def test_inactive_human_stale_threshold_does_not_shorten_zero_optimum(initial):
    source,base=initial;sim=demo.private_clone(source,base);before=demo.state(sim)
    theta=[np.array([0.,before.B_H+1.])]*20
    planned,error=demo.plan_prefix(sim,base,20,theta,demo.DemoConfig(),zero_only=True)
    assert error is None and len(planned['commands'])==20
    assert all(r['qp_delta_peak_Nm']==0. for r in planned['rows'])
    assert snapshot_signature(demo.state(sim))==snapshot_signature(before)
    assert not sim.power_observer.rows


def test_failed_or_partial_supervisor_preflight_cannot_dispatch():
    from types import SimpleNamespace
    def pre(count,failure=None,rows=None):
        return SimpleNamespace(count=count,manager=SimpleNamespace(failure=failure),rows=rows or [])
    with pytest.raises(RuntimeError,match='complete dispatch'):
        demo.require_preflight(pre(9),10)
    with pytest.raises(RuntimeError,match='complete dispatch'):
        demo.require_preflight(pre(10,'stale proof'),10)
    with pytest.raises(RuntimeError,match='complete dispatch'):
        demo.require_preflight(pre(10,rows=[{'failure':'hard violation'}]),10)
    demo.require_preflight(pre(10,rows=[{'failure':None}]),10)


def test_all_short_qp_queues_align_even_without_human_contact():
    c=demo.DemoConfig();t0=11.999999999994708
    assert demo.aligned_short_count(t0+51.214, t0,10,c)==6
    assert demo.aligned_short_count(t0+51.220, t0,10,c)==10
    assert demo.aligned_short_count(t0+51.219, t0,3,c)==1
    assert demo.aligned_short_count(t0+51.214, t0,100,c)==100
