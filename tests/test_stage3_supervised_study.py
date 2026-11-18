"""Small physical integration fixtures; the long finite Yield envelope is separate."""
from types import SimpleNamespace
import json

import numpy as np
import pytest

from kuka_table_sim.dual_supervisor import Mode
from kuka_table_sim.stage3_supervised_study import Tail,prepare_entry,run_case


def test_remaining_tail_reserves_are_reoriginated_paired_prefix_maxima():
    # Two fast steps, four physical prefixes each. Each account has signed,
    # nonmonotone debit, and terminal net work understates its required reserve.
    balances=np.array([[9.98,.049],[10.01,.052],[9.97,.046],[9.99,.048],
                       [10.02,.050],[9.95,.049],[9.96,.047],[9.98,.050]])
    plan=SimpleNamespace(
        snapshots=[SimpleNamespace(balances=np.array([10.,.05])),
                   SimpleNamespace(balances=np.array([9.99,.048])),
                   SimpleNamespace(balances=np.array([9.98,.05]))],
        trace={'balances':balances})
    np.testing.assert_allclose(Tail(plan,0).reserve(),[.05,.004],atol=1e-14,rtol=0)
    np.testing.assert_allclose(Tail(plan,1).reserve(),[.04,.001],atol=1e-14,rtol=0)
    np.testing.assert_array_equal(Tail(plan,2).reserve(),[0.,0.])
    assert Tail(plan,0).reserve()[1]>0.05-balances[-1,1]


@pytest.fixture(scope='module')
def entry():
    return prepare_entry()[:2]


def test_short_weak_track_commits_exact_successors_without_touching_source(entry,tmp_path):
    source,state=entry
    source_q=source.data.qpos.copy();source_v=source.data.qvel.copy()
    result=run_case(source,state,tmp_path/'weak',name='test-weak',strength=.1,
                    track_ticks=2,yield_duration=.08)
    assert result['completed'],result['first_failure']
    assert result['track_steps']==2 and result['applied_steps']==2
    assert result['final_mode']==Mode.TRACK.value
    assert result['intervention_fraction']==0.
    assert result['proof_counts']['exact_verified_tail']>=2
    assert result['ledger_closure_max_J']<1e-9
    assert min(result['minimum_balances_J'])>=0
    assert result['slew_peak_Nm_s']<=300.+1e-6
    np.testing.assert_array_equal(source_q,source.data.qpos)
    np.testing.assert_array_equal(source_v,source.data.qvel)
    with np.load(tmp_path/'weak/initial.npz') as z:
        np.testing.assert_array_equal(z['previous'],state.previous)


def test_timeout_fault_dispatches_verified_tail_and_freezes_circle(entry,tmp_path):
    source,state=entry
    result=run_case(source,state,tmp_path/'timeout',name='test-timeout',strength=.1,
                    fault='qp_timeout',track_ticks=4,yield_duration=.08)
    assert result['completed'],result['first_failure']
    assert result['track_steps']==1
    assert result['final_mode']==Mode.YIELD.value
    assert result['yield_entry_time_s'] is not None
    assert not result['terminal_latched']
    ticks=json.loads((tmp_path/'timeout/ticks.json').read_text())
    assert any(t.get('fault')=='qp_timeout' for t in ticks)
    dispatched=[t for t in ticks if t.get('dispatched_phase') in ('Delay','Brake','Yield')]
    assert dispatched and any(t['dispatched_phase']=='Yield' for t in dispatched)
    phase=[t['task_phase_rad'] for t in dispatched]
    np.testing.assert_array_equal(phase,np.full(len(phase),phase[0]))
    assert result['yield']['max_positive_p_H_W']<=1e-7
    assert result['yield']['positive_human_work_J']<=1e-10
    assert min(result['minimum_balances_J'])>=0
    assert result['slew_peak_Nm_s']<=300.+1e-6


def test_zero_human_budget_halts_before_any_applied_step(entry,tmp_path):
    source,state=entry
    result=run_case(source,state,tmp_path/'zero',name='test-zero',B_H0=0.,
                    yield_duration=.08)
    assert not result['completed'] and result['expected_out_of_domain']
    assert result['applied_steps']==0
    assert not result['initial_plan_feasible']
    assert result['first_failure']['kind']=='human_floor'
    assert (tmp_path/'zero/initial.npz').exists()


def test_medium_records_applied_human_shaping_row_and_margin(entry,tmp_path):
    source,state=entry
    result=run_case(source,state,tmp_path/'medium',name='test-medium',strength=.6,
                    B_H0=.00035,track_ticks=1,yield_duration=.08)
    assert result['completed'],result['first_failure']
    assert result['intervention_fraction']==1.
    rows=json.loads((tmp_path/'medium/ticks.json').read_text())
    qp=rows[0]['qp']
    assert 'human_HOCBF' in qp['active_soft_rows']
    assert min(qp['soft_row_margins'])>=-1e-8
    np.testing.assert_allclose(np.asarray(qp['torque_Nm'])-qp['nominal_Nm'],qp['delta_Nm'],atol=1e-15,rtol=0)
