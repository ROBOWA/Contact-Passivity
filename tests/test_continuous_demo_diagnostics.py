import numpy as np
import pytest

from kuka_table_sim.continuous_demo_diagnostics import analyze,cycle_slopes,native_tick_indices,proposal_failures


def test_complete_cycle_slopes_use_real_samples_and_exclude_startup():
    t=np.arange(14001)*.001
    phase=np.maximum(t-1.,0.)*2*np.pi/6.
    ec=4.-.1*t
    result=cycle_slopes(t,phase,ec,np.ones(len(t),bool),6.)
    assert len(result['cycles'])==2
    assert result['cycles'][0]['t_start_s']>=1.
    assert result['mean_complete_cycle_slope_J_s']==pytest.approx(-.1,abs=1e-12)
    assert all(c['phase_advance_rad']>=2*np.pi-1e-10 for c in result['cycles'])


def test_cycle_cannot_bridge_an_intervention_or_claim_partial_as_full():
    t=np.arange(10001)*.001;phase=t*2*np.pi/6.;ec=5.-.2*t
    eligible=(t<2.)|(t>3.)
    result=cycle_slopes(t,phase,ec,eligible,6.)
    assert len(result['cycles'])==1
    assert result['cycles'][0]['t_start_s']>3.
    assert result['cycles'][0]['slope_J_s']==pytest.approx(-.2)
    assert len(result['incomplete_spans'])==2
    assert all(not s['complete_cycle'] for s in result['incomplete_spans'])


def test_timestamp_roundoff_does_not_shift_first_native_substep_to_prior_tick():
    ticks=[dict(t_s=12.),dict(t_s=12.001+2e-14),dict(t_s=12.002+2e-14)]
    t=12.+np.arange(12)*.00025
    np.testing.assert_array_equal(native_tick_indices(t,ticks),np.repeat([0,1,2],4))


def test_rejected_future_queue_is_separate_from_current_applied_intervention():
    items=proposal_failures([dict(time_s=16.,reason='shorten_nonzero_long_queue',detail=dict(time_s=16.1)),
        dict(time_s=17.,reason='proposal_rejected_stored_fallback',detail=dict(
        time_s=17.539,stage='candidate',reason='qp_solver_failure',qp=dict(status='level2_solver_failure',
        diagnostics=dict(level1_optimum=.0168,level2_status='maximum iterations reached',level2_iterations=30000))))])
    assert len(items)==1
    assert items[0]['actual_admission_time_s']==17.
    assert items[0]['rejected_predicted_time_s']==17.539
    assert items[0]['level1_soft_cost']==.0168
    assert items[0]['solver_status']=='level2_solver_failure'


def test_segment_power_credits_spill_and_paid_work_close_without_floor_clamp():
    t=np.arange(8)*.00025;dt=np.full(8,.00025)
    ecstart=2.-2.*t;ec=ecstart-2.*dt
    a=dict(t=t,t_end=t+dt,E_c=ec,b_E=ec-1.,E_c_start=ecstart,B_H=np.full(8,.01),
        B_H_start=np.full(8,.01),P_a=np.full(8,2.),p_H=np.zeros(8),human_force=np.zeros((8,3)),
        task_force=np.tile([0.,0.,10.],(8,1)),c_T=np.zeros(8),c_R=np.zeros(8),
        spill_E_J=np.zeros(8),spill_H_J=np.zeros(8),ledger_error=np.zeros((8,2)))
    ticks=[dict(t_s=i*.001,mode='Track' if i==0 else 'Yield',phase=i*.001*2*np.pi/6.,
                qp_status='solved_nominal',qp_delta_peak_Nm=0.,qp_slack=[0.,0.],native_prefix_valid=True) for i in range(2)]
    report,_=analyze(a,ticks,dict(initial_balances_J=[1.,.01]),dict(circle=dict(period_s=6.)),[])
    assert report['account']['actuator_work_J']==pytest.approx(.004)
    assert report['account']['independent_timestamp_quadrature_closure_J']==pytest.approx([0.,0.],abs=1e-14)
    assert [s['mode'] for s in report['mode_segments']]==['Track','Yield']
    assert report['nominal_cycle_energy']['cycles']==[]
    assert report['qp']['maximum_slack_H_W_per_s']==0.
    assert report['qp']['maximum_slack_E_W']==0.
    a['spill_E_J'][1]=1e-6
    excluded,detail=analyze(a,ticks,dict(initial_balances_J=[1.,.01]),dict(circle=dict(period_s=6.)),[])
    assert not detail['nominal'][0]
    assert excluded['nominal_cycle_energy']['upper_spill_startup']['excluded_fast_ticks']==1
