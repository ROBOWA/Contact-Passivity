"""Eq18 activation is distinct from per-tick shaping and raw guard priority."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest
from kuka_table_sim.dual_supervisor import (DualSupervisor,SupervisorConfig,ReserveMessage,
 ContinuationRef,ContinuationVerification,SettledBalances,Mode,YieldEntryVerification)
from kuka_table_sim.recovery_supervisor import RecoverySupervisor
from kuka_table_sim.paid_recovery import ContactObservation
from kuka_table_sim.demo_supervision import clone_supervisor
from kuka_table_sim.continuous_demo import shape_schedule


def valid(ref,t,sig):return ContinuationVerification(True,sig,t,t+.1,True,True,True,[np.zeros(7)])
def manager(cls=DualSupervisor,theta=(4.,5.)):
 s=cls(theta_qp_J=theta);s.initialize(0.,ReserveMessage(0,0.,0.,0.,.1,.01,'initial'),ContinuationRef('initial','s',0.),'s',valid);return s
def tick(s,t,*,qp=True):return s.fast_tick(t,SettledBalances(t,100.,100.,0.),'s',valid,qp_requested=qp)
def next_message(s,t,R=(.2,.02)):
 s.receive_reserve(ReserveMessage(s.reserve.order+1,t,t,t,*R,'new'),t)
def adopted_yield():
 s=manager(RecoverySupervisor);s.resume_audited_yield(0.,0.,YieldEntryVerification('s',0.,s.config.fixed_yield_policy_id,True,True,True,True,0.,.1));return s
def begin(s,t,**kw):
 c=ContactObservation(t,False,False,False,0.,t,True)
 return s.begin_recover(t,'s',c,True,True,True,ContinuationRef('recover','s',t),valid,**kw)


def test_first_actual_QP_initializes_both_to_latest_raw_after_packet():
 s=manager();next_message(s,0.,(.25,.03));d=tick(s,0.)
 np.testing.assert_array_equal(d.theta_qp_J,d.theta_sw_J)
 assert d.qp_activation and d.shaping_update=='activation_init'
 kinds=[e['kind'] for e in s.events]
 assert kinds.index('actual_balance_sample')<kinds.index('shaping_step')
 assert s.events[-1]['kind']=='guards_pass_ready_for_qp'


def test_in_mode_new_packet_limits_once_and_same_tick_consumer_does_not_repeat():
 s=manager();tick(s,0.);old=s.theta_qp.copy();next_message(s,.001,(.3,.04));d=tick(s,.001)
 np.testing.assert_allclose(s.theta_qp-old,[.0005,.0001],atol=1e-15)
 assert not d.qp_activation and d.shaping_update=='limiter'
 before=s.theta_qp.copy();events=len(s.events);assert not s.activate_qp(.001)
 np.testing.assert_array_equal(before,s.theta_qp);assert len(s.events)==events
 assert not s.receive_reserve(ReserveMessage(0,.001,.001,.001,99.,99.,'stale'),.001)
 assert not s._qp_activation


def test_guard_with_new_packet_preempts_entry_and_leaves_shaping_frozen():
 s=manager();old=s.theta_qp.copy();next_message(s,0.,(200.,200.))
 d=tick(s,0.)
 assert d.guard=='controller' and d.terminal_latched and not d.qp_allowed
 np.testing.assert_array_equal(s.theta_qp,old)
 assert not any(e['kind']=='shaping_step' for e in s.events)
 assert not d.qp_activation


def test_Yield_to_Recover_entry_initializes_after_guard_while_Track_handoff_retains():
 s=adopted_yield();tick(s,0.);assert not s._qp_active
 next_message(s,.001,(.4,.04));tick(s,.001);d=begin(s,.001)
 assert d.qp_allowed and d.qp_activation
 np.testing.assert_array_equal(s.theta_qp,s.theta_sw)
 next_message(s,.002,(.8,.08));d=tick(s,.002);expected=s.theta_qp.copy()
 assert d.shaping_update=='limiter' and not d.qp_activation
 handoff=s.complete_recover(.002,'s',True,ContinuationRef('track','s',.002),valid)
 np.testing.assert_array_equal(s.theta_qp,expected)
 assert handoff.qp_allowed and not handoff.qp_activation


def test_explicit_Recover_submode_suspension_and_reactivation_without_mode_change():
 s=adopted_yield();tick(s,0.);begin(s,0.,qp_requested=False)
 assert s.mode==Mode.RECOVER and not s._qp_active
 next_message(s,.001,(.6,.06));d=tick(s,.001,qp=False)
 assert not d.qp_allowed and d.dispatch and not s._qp_active
 next_message(s,.002,(.9,.09));d=tick(s,.002)
 assert d.qp_activation and d.shaping_update=='activation_init'
 np.testing.assert_array_equal(s.theta_qp,s.theta_sw)


def test_accelerated_schedule_and_clone_match_active_sequential_filter():
 s=manager();tick(s,0.);s.schedule_reserve(ReserveMessage(1,.001,.001,.002,.3,.03,'queued'),.001)
 before=s.theta_qp.copy();future=shape_schedule(s,0.,5,SimpleNamespace())
 shadow=clone_supervisor(s);actual=[shadow.theta_qp.copy()]
 for k in range(1,5):actual.append(np.array(tick(shadow,k*.001).theta_qp_J))
 np.testing.assert_allclose(future,actual,rtol=0,atol=0)
 np.testing.assert_array_equal(s.theta_qp,before);assert s._last_tick==0. and s._qp_active
 assert shadow._qp_active and shadow._shaping_tick==.004


def test_component_forecast_inactive_start_predicts_entry_not_stale_values():
 s=manager();old=s.theta_qp.copy();future=shape_schedule(s,0.,2,SimpleNamespace())
 np.testing.assert_array_equal(future[0],s.theta_sw)
 np.testing.assert_array_equal(s.theta_qp,old);assert not s._qp_active


def test_raw_packet_schedule_is_independent_of_rate_limited_shaping():
 s=manager();tick(s,0.)
 s.schedule_reserve(ReserveMessage(1,.001,.001,.003,2.,2.,'future-raw-rise'),.001)
 shaped,raw=shape_schedule(s,0.,5,SimpleNamespace(),with_raw=True)
 np.testing.assert_array_equal(raw[2],s.theta_sw)
 assert raw[3][0]>2. and raw[3][1]>2.
 assert shaped[3][0]<.103 and shaped[3][1]<.011  # no raw substitution in limiter
 assert not s.events[-1].get('qp_activation',False)


@pytest.mark.parametrize('adapter',[False,True])
@pytest.mark.parametrize('both_near',[False,True])
def test_uncommitted_prefix_stops_before_known_raw_guard_without_future_QP(monkeypatch,adapter,both_near):
 """Future raw packet must preempt a QP even while shaped theta is far below it."""
 from kuka_table_sim import continuous_demo as main
 from kuka_table_sim import stage5_applied as direct
 from kuka_table_sim.common_brake import BrakeConfig
 m=direct if adapter else main
 controller=SimpleNamespace(circle_phase=0.,x_d=np.zeros(3),_force_desired=lambda t:10.)
 branch=SimpleNamespace(index=0,data=SimpleNamespace(time=1.),controller=controller,
     arm=SimpleNamespace(torque_limit=np.ones(7)*100),model=object())
 def state(b):return SimpleNamespace(balances=np.array([1.,.001]),B_H=.001,previous=np.zeros(7))
 def advance(b,*args):
  b.index+=1;b.data.time=1.+b.index*.001
 called=[]
 def proposal(b,s,*args,**kw):
  called.append(b.index)
  if b.index>=3:pytest.fail('QP called after known raw guard')
  v=SimpleNamespace(accepted=True,final_state=np.array([1.+(b.index+1)*.001]))
  return v,dict(torque_Nm=np.zeros(7),delta_peak_Nm=0.,status='solved',slack=[0.,0.]),None
 monkeypatch.setattr(m,'state',state);monkeypatch.setattr(m,'candidate',proposal)
 monkeypatch.setattr(m,'controller_state_hash',lambda c:'unchanged-controller')
 monkeypatch.setattr(m,'apply_torque_limits',lambda req,*a:np.asarray(req))
 monkeypatch.setattr(m,'Predictor',lambda *a,**kw:object())
 if adapter:
  monkeypatch.setattr(m,'clone',lambda *a:branch)
  monkeypatch.setattr(m,'DirectCommonBrakeRollout',lambda *a,**kw:SimpleNamespace(config=BrakeConfig()))
  monkeypatch.setattr(m,'DirectFastReplay',lambda *a,**kw:object())
  monkeypatch.setattr(m,'nominal',lambda *a:(np.zeros(7),controller))
  monkeypatch.setattr(m,'held_advance',advance)
  monkeypatch.setattr(m,'integration_state',lambda model,data:np.array([data.time]))
 else:
  monkeypatch.setattr(m,'private_clone',lambda *a:branch)
  monkeypatch.setattr(m,'CommonBrakeRollout',lambda *a,**kw:SimpleNamespace(config=BrakeConfig()))
  monkeypatch.setattr(m,'FastReplay',lambda *a,**kw:object())
  monkeypatch.setattr(m,'physical_nominal',lambda *a:(np.zeros(7),controller))
  monkeypatch.setattr(m,'advance_private',advance)
 shaped=[np.array([.01,.0001]) for _ in range(6)]
 raw=[np.array([.1,.0002]) if k<3 else np.array([2. if both_near else .1,.002]) for k in range(6)]
 if adapter:
  hand=direct.DirectSmoothWrench(magnitude_N=.2,start=1.)
  plan,error=m.plan_prefix(object(),hand,6,shaped,direct.AppliedCase('guard'),main.DemoConfig(),raw_thresholds=raw)
 else:plan,error=m.plan_prefix(object(),object(),6,shaped,main.DemoConfig(),raw_thresholds=raw)
 assert error is None and called==[0,1,2]
 assert len(plan['commands'])==len(plan['rows'])==3
 assert branch.data.time==1.003
 assert plan['stop_before_raw_guard']['guard']==('controller' if both_near else 'human')
 assert plan['stop_before_raw_guard']['index']==3
