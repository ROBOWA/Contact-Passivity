import numpy as np
import pytest

from kuka_table_sim.stage5_feasibility import (
    HardProblem,diagnose_hard_rows,load_problem,replay_saved_qp,save_problem,
)


def problem(A=None,b=None,names=None,previous=0.,groups=None):
    A=np.zeros((0,1)) if A is None else np.asarray(A,float)
    b=np.zeros(0) if b is None else np.asarray(b,float)
    return HardProblem([0.],[previous],[1.],[1000.],.001,A,b,
        tuple(names or []),np.full(len(b),1e-10),hard_groups=groups)


def test_hard_feasibility_is_separate_from_soft_slack():
    d=diagnose_hard_rows(problem())
    assert d['original_hard_problem']['feasible']
    assert d['phase_one']['objective_normalized']==0
    assert not d['soft_slacks_included'] and not d['controller_behavior_changed']
    assert len(d['group_subsets'])==7


def test_cross_group_conflict_and_feasible_removed_subsets_are_identified():
    p=problem([[1.],[-1.]],[-.2,-.2],['energy_J:0','tool_lower_m:0'])
    d=diagnose_hard_rows(p)
    assert d['original_hard_problem']['feasible'] is False
    assert d['phase_one']['objective_normalized']>0
    assert d['coarse_minimal_infeasible_group_sets']==[['account_prefix','physical_geometry']]
    singles=[x for x in d['group_subsets'] if len(x['groups'])==1]
    assert all(x['feasible'] for x in singles)
    assert 'not a physical impossibility' in d['scope']


def test_zero_gradient_bh_prefix_is_account_row_conflict_not_universal_physics():
    p=problem([[0.]],[-1.257e-6],['energy_J:human_first_prefix'])
    d=diagnose_hard_rows(p)
    assert d['coarse_minimal_infeasible_group_sets']==[['account_prefix']]
    row=next(r for r in d['phase_one']['largest_original_row_violations'] if r['name']=='energy_J:human_first_prefix')
    assert row['violation']==pytest.approx(1.257e-6)
    assert row['name']=='energy_J:human_first_prefix'
    assert d['constant_inconsistent_rows'][0]['original_upper']==pytest.approx(-1.257e-6)


def test_actuator_and_slew_intersection_conflict_is_separate():
    p=HardProblem([0.],[2.],[1.],[0.],.001,np.zeros((0,1)),np.zeros(0),())
    d=diagnose_hard_rows(p)
    assert d['coarse_minimal_infeasible_group_sets']==[['actuator_slew']]
    assert any(x['groups']==['account_prefix'] and x['feasible'] for x in d['group_subsets'])


def test_impossible_injected_zero_row_is_not_labeled_a_physical_conflict():
    d=diagnose_hard_rows(problem([[0.]],[-1.],['injected_zero']))
    assert d['coarse_minimal_infeasible_group_sets']==[['artificial_injection']]
    assert len(d['group_subsets'])==15
    assert all(x['feasible'] for x in d['group_subsets'] if 'artificial_injection' not in x['groups'])


def test_row_units_scaling_does_not_change_affine_conflict_classification():
    a=problem([[1.],[-1.]],[-.2,-.2],['energy_J:0','joint_upper_rad:0'])
    b=problem([[1000.],[-1.]],[-200.,-.2],['energy_mJ:0','joint_upper_rad:0'])
    da,db=diagnose_hard_rows(a),diagnose_hard_rows(b)
    assert da['original_hard_problem']['feasible']==db['original_hard_problem']['feasible']
    assert da['phase_one']['objective_normalized']==pytest.approx(db['phase_one']['objective_normalized'])


def test_infinite_tautology_and_negative_infinite_row_are_explicit():
    d=diagnose_hard_rows(problem([[0.]], [np.inf], ['tool_upper_m:0']))
    assert d['original_hard_problem']['feasible']
    d=diagnose_hard_rows(problem([[0.]], [-np.inf], ['energy_J:0']))
    assert d['original_hard_problem']['feasible'] is False
    assert d['phase_one']['objective_normalized'] is None


def test_saved_problem_roundtrip_and_unchanged_original_qp_replay(tmp_path):
    p=problem();folder=tmp_path/'problem'
    qp=dict(soft_A=np.array([[-1.]]),soft_upper=np.array([-.3]),normalizers=np.ones(1),
            slack_weights=np.ones(1),H=np.eye(1),soft_tolerances=np.array([1e-8]))
    save_problem(folder,p,qp_data=qp,metadata={'scope':'toy original N m/J units'})
    restored,data,record=load_problem(folder)
    np.testing.assert_array_equal(restored.nominal,p.nominal)
    np.testing.assert_array_equal(data['H'],qp['H'])
    assert record['metadata']['scope'].startswith('toy')
    result=replay_saved_qp(folder)
    assert result.solved and result.torque[0]==pytest.approx(.3,abs=1e-6)
    assert diagnose_hard_rows(restored)['original_hard_problem']['feasible']
    with pytest.raises(FileExistsError):save_problem(folder,p)


def test_bad_shapes_groups_or_nonfinite_coefficients_are_rejected():
    with pytest.raises(ValueError):problem([[float('nan')]], [0.], ['energy_J:0'])
    with pytest.raises(ValueError):problem([[0.]], [0.], [])
    with pytest.raises(ValueError):problem([[0.]], [0.], ['row'],groups=('unknown',))
