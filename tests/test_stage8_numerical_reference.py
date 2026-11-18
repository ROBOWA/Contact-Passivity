"""Independent-coordinate reference retains the lex face and true hard failures."""
import numpy as np

from kuka_table_sim.stage5_feasibility import HardProblem,save_problem
from kuka_table_sim.stage8_numerical_reference import reference


def fixture(folder,*,unavoidable=False):
    A=np.zeros((1,1)) if unavoidable else np.empty((0,1))
    b=np.array([-1e-6]) if unavoidable else np.empty(0)
    names=('energy_J:0',) if unavoidable else ()
    problem=HardProblem(np.zeros(1),np.zeros(1),np.ones(1),10*np.ones(1),.1,
        A,b,names,np.full(len(b),1e-10))
    save_problem(folder,problem,qp_data=dict(soft_A=np.array([[1.],[-1.]]),
        soft_upper=np.array([-1.,-1.]),normalizers=np.ones(2),slack_weights=np.ones(2),
        H=np.eye(1),soft_tolerances=np.full(2,1e-8),soft_enabled=np.ones(2,bool)),
        solver_options=dict(lex_tolerance=1e-8,solver_tolerance=1e-9))


def test_original_coordinate_reference_keeps_multiple_slack_splits_and_source(tmp_path):
    folder=tmp_path/'split';fixture(folder)
    before={p.name:p.read_bytes() for p in folder.iterdir()}
    r=reference(folder)
    assert r['passed'] and r['hard_affine_feasible']
    assert r['level1_primal_upper']==2. and r['level1_dual_lower']==2.
    np.testing.assert_allclose(r['delta_Nm'],[0.],atol=1e-10)
    np.testing.assert_allclose(r['reported_sigma'],[1.,1.],atol=1e-10)
    assert r['tracking_cost']<1e-20 and r['level1_witness_tracking_cost']==.5
    assert not r['physical_replay_performed'] and not r['controller_behavior_changed']
    assert before=={p.name:p.read_bytes() for p in folder.iterdir()}


def test_zero_sensitivity_unavoidable_debit_remains_genuinely_hard_infeasible(tmp_path):
    folder=tmp_path/'floor';fixture(folder,unavoidable=True)
    r=reference(folder)
    assert not r['hard_affine_feasible'] and r['hard_LP_status']==2
    assert 'delta_Nm' not in r and not r['physical_replay_performed']
