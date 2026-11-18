"""Saved numerical failure, exact lex face and independently certified optima."""
from pathlib import Path
import json
import numpy as np
import pytest
from kuka_table_sim.stage5_feasibility import load_problem
from kuka_table_sim.dual_candidate_qp import solve_candidate
from kuka_table_sim.demo_qp import solve_with_retry
from kuka_table_sim.lexicographic_recovery import subset_rows

FIX=Path(__file__).parent/'fixtures/stage6_lexicographic'
REFERENCES={r['case']:r for r in json.loads((FIX/'independent_reference.json').read_text())}

def saved(name):
 p,q,_=load_problem(FIX/name)
 args=(p.nominal,p.previous,p.magnitude_limits,p.slew_limits_Nm_s,p.dt,p.hard_A,p.hard_upper,q['soft_A'],q['soft_upper'],q['normalizers'],q['slack_weights'],q['H'])
 kw=dict(hard_tolerances=p.hard_tolerances,soft_tolerances=q['soft_tolerances'])
 return args,kw

@pytest.mark.parametrize('name',['problem_00','problem_01','problem_02'])
def test_saved_problem_matches_independent_original_unit_primal_dual_reference(name):
 args,kw=saved(name);copies=[x.copy() if isinstance(x,np.ndarray) else x for x in args]
 r=solve_candidate(*args,**kw,level2_formulation='torque_only');ref=REFERENCES[name]
 assert r.solved,r.diagnostics
 assert r.diagnostics['certified_level1_witness'] and r.diagnostics['level2_iterations']==2
 assert np.all(args[5]@r.delta<=args[6]+kw['hard_tolerances'])
 assert np.all(abs(r.torque)<=args[2]+1e-7)
 assert np.all(abs(r.torque-args[1])<=args[3]*args[4]+1e-7)
 assert np.all(args[7]@r.delta<=args[8]+r.sigma+kw['soft_tolerances'])
 cost=float(args[10]@(r.sigma/args[9]));assert cost<=ref['level1_primal_upper_bound']+1e-8+1e-9
 assert ref['level1_lower_bound']-1e-12<=r.level1_optimum<=ref['level1_primal_upper_bound']+1e-12
 assert abs(r.diagnostics['level1_dual_lower_bound']-ref['level1_lower_bound'])<1e-12
 J=.5*r.delta@args[11]@r.delta
 assert ref['dual_lower_bound_J']-1e-12<=J<=ref['J']+1e-12
 assert r.diagnostics['kkt_stationarity_inf']<1e-9
 assert abs(r.diagnostics['normalized_duality_gap'])*r.diagnostics['objective_scale']<1e-12
 for a,b in zip(args,copies):
  if isinstance(a,np.ndarray):np.testing.assert_array_equal(a,b)


def test_automatic_fallback_only_after_both_preserved_failures():
 args,kw=saved('problem_02');r,attempts=solve_with_retry(*args,**kw,numerical_recovery=True)
 assert r.solved and len(attempts)==3
 assert [(a['max_iter'],a['formulation']) for a in attempts]==[(30000,'augmented'),(300000,'augmented'),(30000,'torque_only')]
 assert all(a['status']=='level2_solver_failure' for a in attempts[:2])
 assert attempts[-1]['diagnostics']['eliminated_slack_variables']==2


def test_original_successful_decision_is_bit_identical_and_does_not_recover():
 args,kw=saved('problem_00');old,a=solve_with_retry(*args,**kw);new,b=solve_with_retry(*args,**kw,numerical_recovery=True)
 assert old.solved and new.solved and len(a)==len(b)==2
 np.testing.assert_array_equal(old.torque,new.torque);np.testing.assert_array_equal(old.sigma,new.sigma)
 assert all(x['formulation']=='augmented' for x in b)


def test_BH0_unavoidable_debit_is_still_hard_infeasible():
 args,kw=saved('BH0');r,a=solve_with_retry(*args,**kw,numerical_recovery=True)
 assert not r.solved and r.status=='hard_affine_infeasible' and len(a)==1
 assert np.any((np.linalg.norm(args[5],axis=1)==0)&(args[6]<-1e-6))


def test_slack_splits_remain_free_not_frozen_at_LP_vertex():
 r=solve_candidate(np.zeros(1),np.zeros(1),np.ones(1),np.ones(1)*10,.1,
   np.empty((0,1)),np.empty(0),np.array([[1.],[-1.]]),np.array([-1.,-1.]),np.ones(2),np.ones(2),np.eye(1),level2_formulation='torque_only')
 assert r.solved and r.level1_optimum==2
 np.testing.assert_allclose(r.delta,[0],atol=1e-12);np.testing.assert_allclose(r.sigma,[1,1],atol=1e-12)
 assert r.diagnostics['tracking_cost']<1e-20
 assert r.diagnostics['level1_witness_tracking_cost']==.5


def test_three_subset_rows_equal_positive_part_budget_with_nonunit_weights():
 A=np.array([[2.,-3.],[-1.,4.]]);b=np.array([.3,-.2]);norm=np.array([.5,2]);w=np.array([3.,.7]);budget=.8
 C,u=subset_rows(A,b,norm,w,budget)
 for x in np.random.default_rng(42).normal(size=(100,2)):
  actual=np.sum(w*np.maximum((A@x-b)/norm,0))<=budget
  assert actual==bool(np.all(C@x<=u))


def test_feasible_but_nonoptimal_numeric_result_is_rejected(monkeypatch):
 import kuka_table_sim.lexicographic_recovery as module
 from types import SimpleNamespace
 monkeypatch.setattr(module,'minimize',lambda *a,**k:SimpleNamespace(success=True,x=np.array([-1.]),nit=1,status=0,message='injected nonoptimal LP vertex'))
 r=solve_candidate(np.zeros(1),np.zeros(1),np.ones(1),np.ones(1)*10,.1,np.empty((0,1)),np.empty(0),np.array([[1.],[-1.]]),np.array([-1.,-1.]),np.ones(2),np.ones(2),np.eye(1),level2_formulation='torque_only')
 assert not r.solved and r.diagnostics['recovery_failure']=='torque-only optimality certificate rejection'
