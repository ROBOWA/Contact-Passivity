"""One-lap reporting cannot waive physics, H/E triggers or fallback failures."""
import copy
import json

import pytest

from kuka_table_sim.stage8_one_lap_summary import (
    PHYSICAL,DEMO,PROTECTED,evaluate_stage8_one_lap,finalize_stage8_one_lap_summary,
)


def data():
    summary=dict(checks={k:True for k in PHYSICAL},demo_checks={k:True for k in DEMO},
        pre_contact_measured_turns=.99999,first_failure=None,prefix_verified=True,
        minimum_balances_J=[.03,.00075],ledger_closure_max_J=1e-13,
        terminal_latched=True,final_mode='TerminalYield',no_in_run_assignments=True,
        passed=False,complete_continuous_pass=False,episodes={'strong':dict(start_s=2.,end_s=3.3)})
    summary['demo_checks']['two_actual_nominal_turns']=False
    ticks=[dict(t_s=float(k),mode=m,guard=None,qp_allowed=m in ('Track','Recover'),
        qp_activation=False,raw_theta_J=[.1,.001],actual_balances_J=[3.,.0055])
        for k,m in enumerate(['Track','Brake','Yield','Recover','Track','Brake','TerminalYield'],1)]
    ticks[1].update(guard='human',raw_theta_J=[.1,.002],actual_balances_J=[3.,.0015])
    ticks[5].update(guard='controller',raw_theta_J=[.2,.001],actual_balances_J=[.1,.0055])
    events=[dict(kind='human_guard_brake',time=2.),dict(kind='controller_guard_terminal_latch',time=6.)]
    config=dict(circle=dict(radius_m=.1,period_s=30.));alignment=dict(nominal_turns_before_weak_planned=1)
    return summary,ticks,events,config,alignment


def test_only_authorized_one_turn_gate_changes_while_all_other_checks_remain():
    args=data();before=copy.deepcopy(args)
    result=evaluate_stage8_one_lap(*args)
    assert result['passed'] and args==before
    assert args[0]['demo_checks']['two_actual_nominal_turns'] is False


@pytest.mark.parametrize('failure',['half_lap','missing_H_guard','fallback','E_from_Brake',
    'bank_floor','power','closure','first_failure','other_demo','wrong_scope'])
def test_reporting_never_ignores_non_nominal_failures(failure):
    s,t,e,c,a=data()
    if failure=='half_lap':s['pre_contact_measured_turns']=.5
    elif failure=='missing_H_guard':e.pop(0)
    elif failure=='fallback':e.append(dict(kind='candidate_failure',time=2.1))
    elif failure=='E_from_Brake':t[4]['mode']='Brake'
    elif failure=='bank_floor':s['minimum_balances_J'][0]=-.000001
    elif failure=='power':s['checks']['strict_Yield_power']=False
    elif failure=='closure':s['ledger_closure_max_J']=1e-4
    elif failure=='first_failure':s['first_failure']=dict(reason='real physical rejection')
    elif failure=='other_demo':s['demo_checks']['new_unexpected_check']=False
    else:c['circle']['radius_m']=.02
    assert not evaluate_stage8_one_lap(s,t,e,c,a)['passed']


def fixture(run,*,failed=False):
    run.mkdir();s,t,e,c,a=data()
    if failed:s['demo_checks']['strong_QP_then_raw_H_guard']=False
    files={'summary.json':s,'ticks.json':t,'events.json':e,'config.json':c,
        'checkpoint.json':dict(status='stopped_not_complete',complete_continuous_pass=False)}
    for name,value in files.items():(run/name).write_text(json.dumps(value,indent=2)+'\n')
    for name in PROTECTED:
        if not (run/name).exists():(run/name).write_bytes(b'frozen native data or executed source\n')
    run.with_name(run.name+'_invocation.json').write_text(json.dumps(dict(alignment=a)))
    return s


def test_finalization_backs_up_exact_bytes_and_never_changes_actual_data(tmp_path):
    run=tmp_path/'run';fixture(run)
    raw=(run/'summary.json').read_bytes();checkpoint=(run/'checkpoint.json').read_bytes()
    protected={n:(run/n).read_bytes() for n in PROTECTED}
    result=finalize_stage8_one_lap_summary(run)
    assert result['passed'] and result['complete_continuous_pass']
    assert 'two_actual_nominal_turns' not in result['demo_checks']
    assert result['demo_checks']['one_actual_nominal_turn']
    assert (run/'legacy_runner_summary.json').read_bytes()==raw
    assert (run/'legacy_runner_checkpoint.json').read_bytes()==checkpoint
    assert all((run/n).read_bytes()==b for n,b in protected.items())
    current=(run/'summary.json').read_bytes()
    assert finalize_stage8_one_lap_summary(run)['passed']
    assert (run/'summary.json').read_bytes()==current
    (run/'events.json').write_bytes((run/'events.json').read_bytes()+b'\n')
    with pytest.raises(ValueError,match='actual data changed'):
        finalize_stage8_one_lap_summary(run)


def test_ineligible_case_and_failed_independent_reader_are_left_unchanged(tmp_path):
    run=tmp_path/'bad';fixture(run,failed=True);raw=(run/'summary.json').read_bytes()
    assert not finalize_stage8_one_lap_summary(run)['passed']
    assert (run/'summary.json').read_bytes()==raw and not (run/'legacy_runner_summary.json').exists()
    other=tmp_path/'other';fixture(other);raw=(other/'summary.json').read_bytes()
    reader=tmp_path/'reader.json';reader.write_text(json.dumps(dict(statuses={
        'desired_full_sequence_pass':dict(passed=False)})))
    assert not finalize_stage8_one_lap_summary(other,independent_evidence=reader)['passed']
    assert (other/'summary.json').read_bytes()==raw and not (other/'legacy_runner_summary.json').exists()
