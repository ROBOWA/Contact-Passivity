"""Explicit Track floor removal, with unchanged native physics/upper limits.

The free-space source below is a declared unit-test component state, not an
edited or replayed Stage11 mission. Stage12 study evidence is produced by its
separate admitted physical runner.
"""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout
from kuka_table_sim.continuous_demo import ContinuationCache,DemoConfig,plan_prefix
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_fast_step import FastLimits,FastReplay,FastSnapshot,force_lower_margin,force_lower_satisfied
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.demo_runtime import RuntimeContactLedger
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.oracle_physics import integration_state
from kuka_table_sim.recovery_certificate import RouteIdentity
from kuka_table_sim.stage11_study import GravityProximalConfig
from kuka_table_sim.stage3_supervised_study import prepare_entry
from kuka_table_sim.dual_supervisor import Mode


@pytest.fixture(scope='module')
def free_source():
    original,entry,_=prepare_entry()
    sim=entry.fork(original);m,d=sim.model,sim.data
    # Lift the TCP 5mm with one small position-Jacobian IK increment. This is
    # only a fixture constructor; no pose is changed during an actual study.
    jp=np.zeros((3,m.nv));mujoco.mj_forward(m,d)
    mujoco.mj_jacSite(m,d,jp,None,m.site('tcp').id)
    d.qpos[:]+=np.linalg.pinv(jp)@np.array([0.,0.,.005])
    d.qvel[:]=0.;d.qfrc_applied[:]=0.;d.xfrc_applied[:]=0.
    mujoco.mj_forward(m,d);tau=d.qfrc_bias.copy()
    d.ctrl[sim.arm.actuator_ids]=tau;mujoco.mj_forward(m,d)
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.008,9.,.008,'gravity_settled'),
        PaidRecovery(RecoveryConfig(target_B_H_J=.008)),CompositeHand(()))
    return sim,FastSnapshot.capture(sim,sim.power_observer.ledger),tau


def test_legacy_defaults_and_explicit_none_policy():
    assert FastLimits().force_low_N==5. and DemoConfig().Track_force_low_N==6.
    assert force_lower_satisfied([0.,2.],None)
    assert not force_lower_satisfied([0.,2.],6.)
    assert force_lower_margin([0.,2.],None) is None
    assert force_lower_margin([0.,2.],6.)==-6.
    assert FastLimits(force_low_N=None).force_high_N==15.


def test_native_below6N_and_QP_rows_disabled_without_physics_change(free_source):
    sim,s,tau=free_source
    enabled=FastReplay(sim,sim_truth=True,limits=replace(FastLimits(),force_low_N=6.))
    disabled=FastReplay(sim,sim_truth=True,limits=replace(FastLimits(),force_low_N=None))
    old=enabled.replay(s,tau);new=disabled.replay(s,tau)
    assert np.max(old.trace['Fn'])<6. and np.max(old.trace['Fn_end'])<6.
    assert not old.accepted and old.reasons==['physical_prefix']
    assert new.accepted,new.reasons
    np.testing.assert_array_equal(old.final_state,new.final_state)
    for k in old.trace:np.testing.assert_array_equal(old.trace[k],new.trace[k])
    lin_old=enabled.linearize(s,tau);lin_new=disabled.linearize(s,tau)
    lower=np.array([x.startswith(('force_lower_N:','force_endpoint_lower_N:')) for x in lin_old['hard_names']])
    assert lower.sum()==8
    assert not any(x.startswith(('force_lower_N:','force_endpoint_lower_N:')) for x in lin_new['hard_names'])
    assert lin_new['hard_names']==[name for name,is_lower in zip(lin_old['hard_names'],lower) if not is_lower]
    for key in ('hard_A','hard_upper','hard_tolerances'):
        np.testing.assert_array_equal(lin_new[key],lin_old[key][~lower])
    assert any(x.startswith('force_upper_N:') for x in lin_new['hard_names'])
    assert any(x.startswith('force_endpoint_upper_N:') for x in lin_new['hard_names'])
    injected=dict(new.trace,Fn=np.full(4,16.),Fn_end=np.full(4,16.))
    residual,names,_,_=disabled.hard_values(s,injected)
    assert np.max(residual)>0
    assert max(value for value,name in zip(residual,names) if name.startswith('force_upper_N:'))>0


def test_plan_prefix_disables_only_Track_not_Recover_capture(free_source):
    sim,s,tau=free_source;program=CompositeHand(())
    captured=[]
    def stop_candidate(branch,snapshot,nominal,hand,theta,predictor,truth):
        captured.append((predictor.limits.force_low_N,truth.limits.force_low_N))
        return None,{},'intentional_unit_stop_before_dispatch'
    config=GravityProximalConfig(Track_force_low_N=None)
    before=integration_state(sim.model,sim.data).copy()
    for mode in (Mode.TRACK,Mode.RECOVER):
        result,error=plan_prefix(sim,program,1,[np.array([.015,.00115])],config,
            mode=mode,candidate_fn=stop_candidate)
        assert result is None and error['reason']=='intentional_unit_stop_before_dispatch'
    assert captured==[(None,None),(0.,0.)]
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),before)


def test_route_identity_and_cache_bind_floor_removal_even_empty_prefix(free_source):
    sim,s,tau=free_source;program=CompositeHand(())
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig())
    old=FastReplay(sim,hand=program,sim_truth=True,limits=replace(common.config.limits,force_low_N=0.))
    new=FastReplay(sim,hand=program,sim_truth=True,limits=replace(common.config.limits,force_low_N=None))
    identity=lambda replay:RouteIdentity.capture(common,hand_trace_id=program.fingerprint(),reference_id='Track-test',pending_id='empty',prefix_replay=replay)
    assert identity(old).configuration_sha256!=identity(new).configuration_sha256
    cache=ContinuationCache();config=GravityProximalConfig(Track_force_low_N=None)
    built,error=cache.build(sim,program,np.empty((0,7)),config)
    assert error is None,error
    cert=built['cert'];assert cert.feasible
    assert cert._prefix_replay.limits.force_low_N is None
    assert cert._common.replay.limits.force_low_N==0.  # unchanged Brake/Yield law
    assert cert.check_boundary(0,s,cert.identity).valid
    cert._prefix_replay.limits=replace(cert._prefix_replay.limits,force_low_N=0.)
    assert not cert.check_boundary(0,s,cert.identity).valid

