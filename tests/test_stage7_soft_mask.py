"""Inapplicable shaping variables are absent; physical hard rows remain intact."""
import numpy as np
import pytest
from kuka_table_sim.dual_candidate_qp import solve_candidate


def problem():
 return (np.zeros(2),np.zeros(2),np.ones(2)*10,np.ones(2)*100,.1,
         np.empty((0,2)),np.empty(0),np.array([[0.,0.],[-1.,0.]]),
         np.array([-100.,-1.]),np.array([2.,.5]),np.array([7.,3.]),np.eye(2))

@pytest.mark.parametrize('formulation',['augmented','torque_only'])
def test_omitted_inactive_slack_exact_zero_and_same_controller_lex_objective(formulation):
 args=problem();r=solve_candidate(*args,soft_enabled=[False,True],level2_formulation=formulation)
 reduced=list(args);reduced[7]=args[7][1:];reduced[8]=args[8][1:];reduced[9]=args[9][1:];reduced[10]=args[10][1:]
 c=solve_candidate(*reduced,level2_formulation=formulation)
 assert r.solved and c.solved
 assert r.sigma[0]==0. and r.diagnostics['omitted_soft_rows']==[0]
 np.testing.assert_array_equal(r.delta,c.delta)
 assert r.sigma[1]==c.sigma[0] and r.normalized_slack_cost==c.normalized_slack_cost
 assert r.level1_optimum==c.level1_optimum
 assert r.diagnostics['tracking_cost']==c.diagnostics['tracking_cost']


def test_mask_does_not_relax_actual_human_debit_hard_floor():
 args=list(problem());args[5]=np.zeros((1,2));args[6]=np.array([-1.257e-6])
 r=solve_candidate(*args,soft_enabled=[False,True],hard_tolerances=[1e-10])
 assert not r.solved and r.status=='hard_affine_infeasible'
 assert r.sigma is None


def test_active_zero_power_row_is_not_implicitly_omitted_by_solver():
 # Constant human row can demand slack at an active zero-power state; only
 # the model's explicit activity flag controls applicability.
 r=solve_candidate(*problem(),soft_enabled=[True,True],level2_formulation='torque_only')
 assert r.solved and r.sigma[0]>=100.-1e-8


def test_activity_flags_must_be_explicit_booleans():
 with pytest.raises(ValueError,match='Boolean'):
  solve_candidate(*problem(),soft_enabled=[0,1])

@pytest.mark.parametrize('with_activity_metadata',[False,True])
def test_saved_matrix_activity_is_explicit_and_legacy_archives_not_reinterpreted(tmp_path,with_activity_metadata):
 from kuka_table_sim.stage5_feasibility import HardProblem,save_problem,replay_saved_qp
 args=problem();p=HardProblem(args[0],args[1],args[2],args[3],args[4],args[5],args[6],())
 qp=dict(soft_A=args[7],soft_upper=args[8],normalizers=args[9],slack_weights=args[10],H=args[11])
 if with_activity_metadata:qp['soft_enabled']=np.array([False,True])
 save_problem(tmp_path/'saved',p,qp_data=qp)
 r=replay_saved_qp(tmp_path/'saved')
 assert r.solved,r.diagnostics
 assert (r.sigma[0]==0.) if with_activity_metadata else (r.sigma[0]>=100.-1e-7)
