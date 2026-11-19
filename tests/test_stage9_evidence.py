"""Saved reference alignment and independently full actual-onset accounting."""
import json

import numpy as np
import pytest

from kuka_table_sim.stage9_evidence import (applied_input_windows,error_metrics,force_references,
    gate_checks,raw_primary_input_coverage,run_completion)


def test_signed_force_errors_are_not_force_range_or_absolute_bias():
    m=error_metrics([9.,11.],[10.,10.],[1.,2.])
    assert m['bias_N']==0 and m['MAE_N']==1 and m['RMS_N']==1 and m['peak_abs_N']==1


def test_reference_free_approach_and_yield_have_no_fictitious_target(tmp_path):
    ticks=[dict(t_s=i*.001,mode=m,force_target_N=10.) for i,m in enumerate(['Track','Recover','Brake','Yield','TerminalYield'])]
    fd,phase,_=force_references(tmp_path,ticks,{})
    assert fd[0]==10 and np.isnan(fd[1:]).all()
    assert phase[0]=='Track' and list(phase[1:])==['reference_free']*4


def test_constant_recovery_quintic_is_reconstructed_at_pre_tick_time(tmp_path):
    initial=1.2;duration=1.2;t0=5.
    def f(t):
        s=np.clip((t-t0)/duration,0,1)
        return initial+(10-initial)*s**3*(10-15*s+6*s*s)
    times=np.arange(t0,t0+1.4,.001)
    rows=[dict(t_s=float(t),status='Connector' if t<t0+duration else 'Track',target_force_N=float(f(t+.001))) for t in times]
    (tmp_path/'recovery_plan_0.json').write_text(json.dumps(dict(rows=rows,reference_config=dict(force_ramp_s=duration))))
    ticks=[dict(t_s=float(t),mode='Recover') for t in times]
    fd,phase,provenance=force_references(tmp_path,ticks,{})
    assert max(abs(fd-f(times)))<1e-12
    assert provenance[0]['reconstructed'] and abs(provenance[0]['inferred_start_N']-initial)<1e-12
    assert phase[0]=='Recover_force_ramp' and phase[-1]=='Recover_capture'
    mid=len(times)//2
    assert abs(fd[mid]-rows[mid]['target_force_N'])>1e-4


def test_bad_saved_recovery_reference_is_not_invented(tmp_path):
    rows=[dict(t_s=5.,status='Connector',target_force_N=1.),dict(t_s=5.001,status='Connector',target_force_N=9.)]
    (tmp_path/'recovery_plan_0.json').write_text(json.dumps(dict(rows=rows,reference_config=dict(force_ramp_s=1.2))))
    fd,_,proof=force_references(tmp_path,[dict(t_s=5.,mode='Recover')],{})
    assert not proof[0]['reconstructed'] and np.isnan(fd[0])


def gate_fixture():
    inputs=[dict(name='weak',time_s=1.,end_s=1.6),dict(name='medium',time_s=2.,end_s=2.6)]
    ticks=[dict(t_s=1.,mode='Track'),dict(t_s=2.,mode='Track')]
    gates=[dict(name=r['name'],time_s=r['time_s'],contact_active=False,B_H_J=.008,
        no_contact_duration_s=.4,capture_ready=True,continuation_verified=True,actual_gate_pass=True) for r in inputs]
    return gates,inputs,ticks,np.array([.008,.008])


def test_gate_matches_actual_full_banks_and_separate_dwell():
    assert all(r['passed'] for r in gate_checks(*gate_fixture()))


@pytest.mark.parametrize('key,value',[('contact_active',True),('B_H_J',.007999),('no_contact_duration_s',.299),
    ('capture_ready',False),('continuation_verified',False),('actual_gate_pass',False)])
def test_gate_rejects_each_missing_actual_requirement(key,value):
    gates,inputs,ticks,bh=gate_fixture();gates[1][key]=value
    assert not gate_checks(gates,inputs,ticks,bh)[1]['passed']


def test_gate_cannot_trust_logged_full_when_actual_account_is_not_full():
    gates,inputs,ticks,bh=gate_fixture();bh[1]=.00799
    r=gate_checks(gates,inputs,ticks,bh)[1]
    assert not r['passed'] and not r['checks']['full_actual_H']


def test_gate_cannot_make_contact_free_dwell_by_only_changing_timestamps():
    gates,inputs,ticks,bh=gate_fixture();inputs[1]['time_s']=1.7;gates[1]['time_s']=1.7;ticks[1]['t_s']=1.7
    r=gate_checks(gates,inputs,ticks,bh)[1]
    assert not r['passed'] and not r['checks']['previous_input_ended']


def test_missing_gate_is_not_vacuously_accepted():
    gates,inputs,ticks,bh=gate_fixture()
    assert not gate_checks(gates[:1],inputs,ticks,bh)[1]['passed']


def installed_gate_fixture():
    gates,inputs,ticks,bh=gate_fixture();g=gates[1]
    g.update(installed_s=1.999,actual_continuation_verified=True,actual_onset_checked_s=2.,
        actual_B_H_J=.008,contact=dict(time_s=1.999,contact_active=False))
    return gates,inputs,ticks,bh


def test_preinstalled_program_requires_actual_onset_continuation_and_bank():
    assert gate_checks(*installed_gate_fixture())[1]['passed']


@pytest.mark.parametrize('key,value',[('installed_s',2.),('actual_continuation_verified',False),
    ('actual_onset_checked_s',1.999),('actual_B_H_J',.0079)])
def test_preinstall_does_not_replace_actual_onset_admission(key,value):
    gates,inputs,ticks,bh=installed_gate_fixture();gates[1][key]=value
    assert not gate_checks(gates,inputs,ticks,bh)[1]['passed']


def test_preactivation_contact_must_be_sampled_at_install():
    gates,inputs,ticks,bh=installed_gate_fixture();gates[1]['contact']['time_s']=1.998
    assert not gate_checks(gates,inputs,ticks,bh)[1]['passed']


def window_fixture(tmp_path,episodes):
    inputs=[dict(name='weak',time_s=1.,end_s=1.6)]
    ticks=[dict(t_s=t,mode=mode) for t,mode in [(1.,'Track'),(1.5,'Track'),(2.,'Yield'),(2.5,'Yield'),(3.,'Yield'),(3.5,'Recover')]]
    (tmp_path/'entry_Yield.json').write_text(json.dumps(dict(time_s=2.,actual_program=dict(body='link5',local=[0.,.04,.12],episodes=episodes))))
    gates=[dict(name='weak',time_s=1.,passed=True)]
    return inputs,ticks,gates


def test_ungated_yield_followup_is_not_a_full_tank_round(tmp_path):
    inputs,ticks,gates=window_fixture(tmp_path,[dict(start=1.,ramp=.1,hold=.4),dict(start=2.5,ramp=.1,hold=.3)])
    r=applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)
    assert not r['passed'] and r['actual_known_window_count']==2
    assert r['ungated_windows'][0]['onset_s']==2.5
    assert r['ungated_windows'][0]['sources']==['entry_Yield.json']


def test_known_ramp_zero_force_start_counts_as_ungated_active_window(tmp_path):
    # No measured force is needed: activity starts at the inclusive window start.
    inputs,ticks,gates=window_fixture(tmp_path,[dict(start=3.,ramp=.1,hold=.3)])
    r=applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)
    assert not r['passed'] and r['ungated_windows'][0]['onset_s']==3.


def test_future_yield_forecast_not_reached_before_mode_exit_is_not_applied(tmp_path):
    inputs,ticks,gates=window_fixture(tmp_path,[dict(start=3.7,ramp=.1,hold=.3)])
    r=applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)
    assert r['passed'] and r['actual_known_window_count']==1


def test_window_at_recorded_end_has_no_executed_native_sample(tmp_path):
    inputs,ticks,gates=window_fixture(tmp_path,[dict(start=4.,ramp=.1,hold=.3)])
    assert applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)['passed']


def test_named_input_duplicate_in_program_history_counts_once(tmp_path):
    inputs,ticks,gates=window_fixture(tmp_path,[dict(start=1.,ramp=.1,hold=.4)])
    r=applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)
    assert r['passed'] and r['actual_known_window_count']==1


def test_named_round_without_actual_gate_still_fails(tmp_path):
    inputs,ticks,gates=window_fixture(tmp_path,[]);gates[0]['passed']=False
    r=applied_input_windows(tmp_path,inputs,ticks,1.,4.,gates)
    assert not r['passed'] and len(r['ungated_windows'])==1


@pytest.mark.parametrize('exists,summary,aborted,expected',[
    (False,{},False,False),(True,{},False,False),
    (True,dict(complete_continuous_pass=False),False,False),
    (True,dict(complete_continuous_pass=True),False,True),
    (True,dict(complete_continuous_pass=True),True,False),
    (True,dict(complete_continuous_pass='true'),False,False)])
def test_complete_run_needs_actual_final_summary_and_no_aborted_marker(tmp_path,exists,summary,aborted,expected):
    if exists:(tmp_path/'summary.json').write_text(json.dumps(summary))
    if aborted:(tmp_path/'ABORTED_DIAGNOSTIC.txt').write_text('interrupted')
    assert run_completion(tmp_path,summary)['passed'] is expected


def coverage_fixture():
    return [dict(name='medium',time_s=.4,end_s=.6)],[dict(name='medium',time_s=.4,passed=True)]


def test_raw_force_coverage_uses_exact_zero_outside_gated_primary_windows():
    inputs,gates=coverage_fixture();t=np.array([.2,.4,.5,.6,.8]);f=np.zeros((5,3));f[1:4,0]=.2
    assert raw_primary_input_coverage(t,f,inputs,gates)['passed']
    f[-1,1]=1e-30
    r=raw_primary_input_coverage(t,f,inputs,gates)
    assert not r['passed'] and r['uncovered_nonzero_native_samples']==1
    assert r['first_uncovered_force']['time_s']==.8


def test_ungated_named_window_does_not_authorize_applied_force():
    inputs,gates=coverage_fixture();gates[0]['passed']=False
    assert not raw_primary_input_coverage([.5],[[.01,0.,0.]],inputs,gates)['passed']


def test_coverage_clock_roundoff_is_bounded_not_force_thresholded():
    inputs,gates=coverage_fixture()
    assert raw_primary_input_coverage([.4-1e-10],[[.01,0.,0.]],inputs,gates)['passed']
    assert not raw_primary_input_coverage([.4-2e-9],[[.01,0.,0.]],inputs,gates)['passed']


def test_nonfinite_raw_force_never_passes_inside_an_allowed_window():
    inputs,gates=coverage_fixture()
    assert not raw_primary_input_coverage([.5],[[float('nan'),0.,0.]],inputs,gates)['passed']
