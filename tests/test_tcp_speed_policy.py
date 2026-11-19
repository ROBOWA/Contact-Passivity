"""Optional supplemental TCP-speed gate, without changing native dynamics.

The lifted component is a declared unit fixture, never a mission reset. All
other hard rows and actual amplitude/slew checks remain enabled in both arms.
"""
from dataclasses import replace
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout
from kuka_table_sim.continuous_demo import DemoConfig,ContinuationCache,plan_prefix
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger
from kuka_table_sim.dual_fast_step import (FastLimits,FastReplay,FastSnapshot,
    configured_fast_limits,tool_speed_margin,tool_speed_satisfied)
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.dual_supervisor import Mode
from kuka_table_sim.oracle_physics import integration_state
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route
from kuka_table_sim.stage3_supervised_study import prepare_entry
from kuka_table_sim.stage5_wrench import DirectSmoothWrench,DirectFastReplay
from kuka_table_sim.stage9_study import RoundsConfig


@pytest.fixture(scope='module')
def free_source():
    original,entry,_=prepare_entry();sim=entry.fork(original)
    m,d=sim.model,sim.data;jp=np.zeros((3,m.nv))
    mujoco.mj_forward(m,d);mujoco.mj_jacSite(m,d,jp,None,m.site('tcp').id)
    d.qpos[:]+=np.linalg.pinv(jp)@np.array([0.,0.,.008])
    d.qvel[:]=0.;d.qfrc_applied[:]=0.;d.xfrc_applied[:]=0.
    mujoco.mj_forward(m,d);d.ctrl[sim.arm.actuator_ids]=d.qfrc_bias.copy();mujoco.mj_forward(m,d)
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.008,9.,.008,'gravity_settled'),
        PaidRecovery(RecoveryConfig(target_B_H_J=.008)),CompositeHand(()))
    return sim


def snapshot(sim,velocity=None):
    m,d=sim.model,sim.data;d.qvel[:]=0. if velocity is None else velocity
    mujoco.mj_forward(m,d);d.ctrl[sim.arm.actuator_ids]=d.qfrc_bias.copy();mujoco.mj_forward(m,d)
    return FastSnapshot.capture(sim,sim.power_observer.ledger),d.qfrc_actuator.copy()


def test_legacy_default_explicit_none_and_validation():
    assert FastLimits().tool_speed_m_s==.2 and DemoConfig().tool_speed_m_s==.2
    assert configured_fast_limits(SimpleNamespace()).tool_speed_m_s==.2
    assert configured_fast_limits(DemoConfig(tool_speed_m_s=None)).tool_speed_m_s is None
    assert tool_speed_satisfied([.1,.21],None) and not tool_speed_satisfied([.1,.21],.2)
    assert tool_speed_margin([.1,.21],None) is None
    assert tool_speed_margin([.1,.21],.2)==pytest.approx(-.01)
    for value in (0.,-1.,float('inf'),float('nan')):
        with pytest.raises(ValueError):FastLimits(tool_speed_m_s=value)


def test_native_above_old_threshold_and_QP_rows_only_speed_removed(free_source):
    sim=free_source;m,d=sim.model,sim.data
    J=np.zeros((3,m.nv));mujoco.mj_jacSite(m,d,J,None,m.site('tcp').id)
    velocity=np.linalg.pinv(J)@np.array([.23,0.,0.])
    assert abs(velocity).max()<FastLimits().joint_speed_rad_s
    s,tau=snapshot(sim,velocity)
    old=FastReplay(sim,sim_truth=True,limits=FastLimits(force_low_N=None))
    new=FastReplay(sim,sim_truth=True,limits=FastLimits(force_low_N=None,tool_speed_m_s=None))
    a=old.replay(s,tau);b=new.replay(s,tau)
    assert np.linalg.norm(b.trace['tool_v'],axis=1).min()>.2
    assert not a.accepted and a.reasons==['physical_prefix']
    assert b.accepted,b.reasons
    np.testing.assert_array_equal(a.final_state,b.final_state)
    for key in a.trace:np.testing.assert_array_equal(a.trace[key],b.trace[key])
    la=old.linearize(s,tau);lb=new.linearize(s,tau)
    speed=np.asarray([n.startswith('tool_speed_m_s:') for n in la['hard_names']])
    assert speed.sum()==4 and len(lb['hard_names'])==152
    assert lb['hard_names']==[n for n,mask in zip(la['hard_names'],speed) if not mask]
    for key in ('hard_A','hard_upper','hard_tolerances'):
        np.testing.assert_array_equal(lb[key],la[key][~speed])
    # Native source is reset only by the unit-fixture constructor helper.
    snapshot(sim)


def test_remaining_hard_rows_and_actuator_limits_remain(free_source):
    sim=free_source;s,tau=snapshot(sim)
    replay=FastReplay(sim,sim_truth=True,limits=FastLimits(force_low_N=None,tool_speed_m_s=None))
    result=replay.replay(s,tau);assert result.accepted,result.reasons
    injected=dict(result.trace,q=result.trace['q'].copy(),v=result.trace['v'].copy(),
        tool=result.trace['tool'].copy(),debit=result.trace['debit'].copy(),
        Fn=np.full(4,16.),Fn_end=np.full(4,16.))
    injected['v'][:,0]=3.;injected['tool'][:,0]=1.5;injected['debit'][:,1]=s.B_H+.001
    residual,names,_,_=replay.hard_values(s,injected)
    for prefix in ('energy_J:','joint_speed_plus:','tool_upper_m:','force_upper_N:','force_endpoint_upper_N:'):
        assert max(x for x,n in zip(residual,names) if n.startswith(prefix))>0
    assert not any(n.startswith('tool_speed_m_s:') for n in names)
    bad=tau.copy();bad[0]=sim.arm.torque_limit[0]+1.
    assert replay.replay(s,bad).reasons==['torque_magnitude']
    bad=tau.copy();bad[0]+=1.
    assert replay.replay(s,bad).reasons==['torque_slew']


def test_plan_policy_reaches_Track_and_Recover_without_changing_floor(free_source):
    sim=free_source;s,tau=snapshot(sim);program=CompositeHand(())
    calls=[]
    def stop(branch,snapshot,nominal,hand,theta,predictor,truth):
        calls.append((predictor.limits.tool_speed_m_s,truth.limits.tool_speed_m_s,truth.limits.force_low_N))
        return None,{},'intentional_stop_before_dispatch'
    cfg=DemoConfig(tool_speed_m_s=None,Track_force_low_N=None)
    before=integration_state(sim.model,sim.data).copy()
    for mode in (Mode.TRACK,Mode.RECOVER):
        result,error=plan_prefix(sim,program,1,[np.array([.015,.00115])],cfg,mode=mode,candidate_fn=stop)
        assert result is None and error['reason']=='intentional_stop_before_dispatch'
    assert calls==[(None,None,None),(None,None,0.)]
    np.testing.assert_array_equal(before,integration_state(sim.model,sim.data))


def test_certificate_and_cache_bind_speed_policy_and_reject_mutation(free_source):
    sim=free_source;s,tau=snapshot(sim);program=CompositeHand(())
    def common(limit):return CommonBrakeRollout(sim,hand=program,config=BrakeConfig(
        brake_duration_s=.001,yield_duration_s=.001,initial_delay_steps=0,strategy='yield_damping',
        limits=FastLimits(force_low_N=0.,tool_speed_m_s=limit)))
    old=common(.2);new=common(None)
    identity=lambda obj:RouteIdentity.capture(obj,hand_trace_id=program.fingerprint(),reference_id='speed-test',pending_id='empty')
    assert identity(old).configuration_sha256!=identity(new).configuration_sha256
    cert=certify_route(new,s,np.empty((0,7)),identity=identity(new))
    assert cert.feasible,cert.first_failure
    assert cert.check_boundary(0,s,cert.identity).valid
    new.replay.limits=replace(new.replay.limits,tool_speed_m_s=.2)
    assert not cert.check_boundary(0,s,cert.identity).valid
    # Same exact source, distinct scenario config -> distinct cache miss and
    # both prefix and terminal identities carry the selected optional policy.
    cache=ContinuationCache()
    cfg=RoundsConfig(tool_speed_m_s=None,Track_force_low_N=None,yield_s=.001,
        brake_durations_s=(.001,),brake_strategy='yield_damping',include_yield_followup=False)
    for limit in (None,.2):
        built,error=cache.build(sim,program,np.empty((0,7)),replace(cfg,tool_speed_m_s=limit))
        assert error is None,error
        assert built['cert']._prefix_replay.limits.tool_speed_m_s==limit
        assert built['cert']._common.config.limits.tool_speed_m_s==limit
    assert cache.misses==2 and cache.hits==0


def test_direct_stress_certificate_and_prefix_propagate_policy(free_source,monkeypatch):
    from kuka_table_sim import stage10_stress_core as core
    from kuka_table_sim.stage10_stress_inputs import StressCase
    sim=free_source;s,tau=snapshot(sim)
    # Direct-wrench adapter retains the archived actuator-work coordinate.
    sim.power_observer.ledger.config=replace(sim.power_observer.ledger.config,controller_accounting='actuator_work')
    hand=DirectSmoothWrench(start=float(sim.data.time)+1.,magnitude_N=.2)
    config=replace(core.stress_config(),tool_speed_m_s=None,Track_force_low_N=None,brake_durations_s=(.08,))
    captured=[]
    def fake_cert(common,initial,requests,*,prefix_replay,**kw):
        captured.append((common.config.limits.tool_speed_m_s,prefix_replay.limits.tool_speed_m_s,prefix_replay.limits.force_low_N))
        return SimpleNamespace(feasible=True,first_failure=None,metadata={})
    monkeypatch.setattr(core,'certify_route',fake_cert)
    assert core.certificate(sim,hand,np.empty((0,7)),config).feasible
    assert captured==[(None,None,None)]
    def stop(branch,current,nominal,hand,theta,predictor,truth,**kw):
        captured.append((predictor.limits.tool_speed_m_s,truth.limits.tool_speed_m_s,truth.limits.force_low_N))
        return None,{'status':'intentional_unit_stop'},'intentional_stop_before_dispatch'
    monkeypatch.setattr(core,'realized_candidate',stop)
    result,error=core.plan_prefix(sim,hand,1,[np.array([.015,.00115])],StressCase('policy-test'),config)
    assert result is None and error['reason']=='intentional_stop_before_dispatch'
    assert captured[-1]==(None,None,None)
    sim.power_observer.ledger.config=replace(sim.power_observer.ledger.config,controller_accounting='gravity_settled')
