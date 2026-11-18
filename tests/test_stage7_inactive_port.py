"""Current branch activity disables only soft shaping, never human debit floors."""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_candidate_qp import solve_candidate
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.human_activity import human_branch_status
from kuka_table_sim.oracle_physics import HumanPort,integration_state
from kuka_table_sim.scenarios import make_force_sim
from kuka_table_sim.spring_hand import QuinticAnchor,SmoothHandAnchor
from kuka_table_sim.stage5_wrench import DirectFastReplay,DirectSmoothWrench


def fixture_state(*,moving=False,B_H=.0002):
    sim=make_force_sim(record=False)
    if moving:sim.data.qvel[:]=[.12,-.08,.05,.04,-.02,.03,.01]
    mujoco.mj_forward(sim.model,sim.data)
    obs=DualLedgerObserver(sim,LedgerConfig(20.,1.,B_H,None,.1))
    sim.power_observer=obs
    return sim,FastSnapshot.capture(sim,obs.ledger)


def point(sim):return HumanPort(sim.model).sample(sim.data,np.zeros(3))[0]


def qp(A,upper,info):
    return solve_candidate(np.zeros(7),np.zeros(7),np.full(7,10.),np.full(7,100.),.001,
        np.empty((0,7)),np.empty(0),A,upper,np.ones(2),np.ones(2),np.eye(7),
        soft_enabled=info['soft_enabled'])


@pytest.mark.parametrize('kind',['none','smooth','composite','direct_world','direct_body'])
def test_definitely_inactive_zero_movement_BH_below_shaped_threshold_has_no_slack(kind):
    sim,s=fixture_state();p=point(sim);t=float(sim.data.time)
    hand=None
    if kind in ('smooth','composite'):
        hand=SmoothHandAnchor(QuinticAnchor(p,p),40.,5.,start=t+1.)
        if kind=='composite':hand=CompositeHand((hand,))
    if kind.startswith('direct'):
        hand=DirectSmoothWrench(start=t+1.,frame='body' if kind.endswith('body') else 'world')
    cls=DirectFastReplay if kind.startswith('direct') else FastReplay
    replay=cls(sim,hand=hand);before=integration_state(sim.model,sim.data).copy()
    A,upper,info=replay.local_power_rows(s,np.zeros(7),[.1,.01])
    assert s.B_H<.01
    assert info['soft_enabled']==[False,True]
    assert info['human_branch']['definitely_inactive']
    assert info['human_branch']['activity_from_force_or_power'] is False
    np.testing.assert_array_equal(A[0],np.zeros(7));assert upper[0]==0 and info['value'][0]==0
    solved=qp(A,upper,info)
    assert solved.solved,solved.diagnostics
    assert solved.sigma[0]==0 and solved.normalized_slack_cost==0
    np.testing.assert_array_equal(solved.torque,np.zeros(7))
    np.testing.assert_array_equal(before,integration_state(sim.model,sim.data))


@pytest.mark.parametrize('kind',['smooth','composite','direct'])
def test_zero_force_at_declared_contact_onset_keeps_human_row(kind):
    sim,s=fixture_state();p=point(sim);t=float(sim.data.time)
    hand=SmoothHandAnchor(QuinticAnchor(p,p),40.,5.,start=t)
    if kind=='composite':hand=CompositeHand((hand,))
    if kind=='direct':hand=DirectSmoothWrench(start=t)
    cls=DirectFastReplay if kind=='direct' else FastReplay
    A,upper,info=cls(sim,hand=hand).local_power_rows(s,np.zeros(7),[.1,.01])
    assert info['human_branch']['contact_active'] and info['soft_enabled']==[True,True]
    assert info['human_branch']['sample_activity']==0
    assert info['value'][0]==0 and upper[0]<0
    solved=qp(A,upper,info)
    assert solved.solved and solved.sigma[0]>.9


def test_active_spring_with_zero_point_power_keeps_local_sensitivity():
    sim,s=fixture_state();p=point(sim);t=float(sim.data.time)
    hand=SmoothHandAnchor(QuinticAnchor(p+[.01,0,0],p+[.01,0,0]),40.,5.,start=t-1.,ramp=.1,hold=2.)
    sample=hand.sample(t,p,np.zeros(3));assert sample.p_H==0 and np.linalg.norm(sample.force)>0
    A,upper,info=FastReplay(sim,hand=hand).local_power_rows(s,np.zeros(7),[.1,.01])
    assert info['soft_enabled'][0] and not info['human_branch']['definitely_inactive']
    assert np.linalg.norm(A[0])>0


def test_zero_amplitude_direct_active_input_does_not_become_inactive():
    sim,s=fixture_state();t=float(sim.data.time)
    hand=DirectSmoothWrench(start=t-.1,magnitude_N=0.)
    A,upper,info=DirectFastReplay(sim,hand=hand).local_power_rows(s,np.zeros(7),[.1,.01])
    assert info['soft_enabled'][0] and info['value'][0]==0 and upper[0]<0
    assert qp(A,upper,info).sigma[0]>.9


def test_disjoint_known_program_retains_onset_end_and_reentry_not_clearance_gap():
    def episode(t):return SmoothHandAnchor(QuinticAnchor(np.zeros(3),np.zeros(3)),start=t,ramp=.1,hold=.2)
    hand=CompositeHand((episode(1.),episode(2.)))
    for t in [1.,1.2,1.4,2.,2.2,2.4]:
        assert not human_branch_status(hand,t)['definitely_inactive']
    for t in [.9,1.5,1.9,2.5]:
        assert human_branch_status(hand,t)['definitely_inactive']


def test_unrecognized_callback_or_stale_inactive_signal_is_conservative():
    sim,s=fixture_state();p=point(sim);known=SmoothHandAnchor(QuinticAnchor(p,p),start=10.)
    class UnknownHand:
        body=known.body;local=known.local
        def __call__(self,*args):return known(*args)
        def sample(self,*args):return known.sample(*args)
        def contact_active(self,t):return False  # Not a trusted modeled program contract.
    A,upper,info=FastReplay(sim,hand=UnknownHand()).local_power_rows(s,np.zeros(7),[.1,.01])
    assert info['soft_enabled'][0] and upper[0]<0
    assert 'conservatively' in info['human_branch']['source']


def test_pre_onset_soft_row_disabled_but_future_native_debit_still_rejects_floor():
    sim,s=fixture_state(moving=True,B_H=0.);t=float(sim.data.time)
    _,velocity,*_=HumanPort(sim.model).sample(sim.data,np.zeros(3));direction=-velocity/np.linalg.norm(velocity)
    hand=DirectSmoothWrench(direction=direction,magnitude_N=.2,start=t+.000125,ramp=.00025,hold=.00025)
    truth=DirectFastReplay(sim,hand=hand,sim_truth=True)
    A,upper,info=truth.local_power_rows(s,s.previous,[.1,.01])
    assert info['human_branch']['definitely_inactive'] and info['soft_enabled']==[False,True]
    # Current branch only: no output guard is inferred for a future contact.
    result=truth.replay(s,s.previous)
    assert np.linalg.norm(result.trace['human_force'][0])==0
    assert np.linalg.norm(result.trace['human_force'][1:])>0
    assert result.trace['pH'].max()>1e-5
    assert result.trace['balances'][:,1].min() < -truth.limits.energy_tolerance_J
    assert not result.accepted and 'energy_prefix' in result.reasons
    _,names,_,_=truth.hard_values(s,result.trace)
    assert 'energy_J:1' in names
    assert abs(result.trace['power_identity_error']).max()<1e-12
