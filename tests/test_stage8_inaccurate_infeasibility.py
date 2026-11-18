"""Archived 200mm numerical failure, not physical-infeasibility relaxation."""
from pathlib import Path
import numpy as np
import pytest

from kuka_table_sim.demo_qp import solve_with_retry
from kuka_table_sim.dual_candidate_qp import CandidateQPResult
from kuka_table_sim.stage5_feasibility import load_problem


def saved():
    p,q,v=load_problem(Path(__file__).parent/'fixtures/stage8_inaccurate_infeasibility')
    args=(p.nominal,p.previous,p.magnitude_limits,p.slew_limits_Nm_s,p.dt,
          p.hard_A,p.hard_upper,q['soft_A'],q['soft_upper'],q['normalizers'],q['slack_weights'],q['H'])
    kw=dict(v['solver_options'],hard_tolerances=p.hard_tolerances,
            soft_tolerances=q['soft_tolerances'],soft_enabled=q['soft_enabled'])
    return args,kw


def test_archived_inaccurate_failure_and_certified_exact_recovery():
    args,kw=saved()
    old,attempts=solve_with_retry(*args,**kw,numerical_recovery=False)
    assert not old.solved and len(attempts)==1
    assert old.diagnostics['level2_status_code']==4
    assert old.diagnostics['level1_status_code']==0
    result,attempts=solve_with_retry(*args,**kw,numerical_recovery=True)
    assert result.solved,result.diagnostics
    assert [(a['max_iter'],a['formulation'],a['diagnostics']['level2_status_code']) for a in attempts]==[
        (30000,'augmented',4),(300000,'augmented',4),(30000,'torque_only',1)]
    d=result.diagnostics
    assert d['certified_level1_witness'] and result.sigma[0]==0.
    assert np.all(args[5]@result.delta<=args[6]+kw['hard_tolerances'])
    assert np.all(abs(result.torque)<=args[2]+1e-7)
    assert np.all(abs(result.torque-args[1])<=args[3]*args[4]+1e-7)
    assert np.all(args[7]@result.delta<=args[8]+result.sigma+kw['soft_tolerances'])
    # Independent original-coordinate primal/dual reference, not production
    # whitened recovery. Original rows and exact same weighted slack face.
    assert abs(result.level1_optimum-.34263887988127983)<1e-12
    assert result.normalized_slack_cost<=result.level1_optimum+1e-8+1e-9
    assert abs(d['tracking_cost']-.0026752370814060607)<1e-12
    assert d['kkt_stationarity_inf']<1e-9
    assert abs(d['normalized_duality_gap'])<1e-9


@pytest.mark.parametrize('code,level1,optimum',[(3,0,1.),(5,0,1.),(6,0,1.),
    (8,0,1.),(9,0,1.),(10,0,1.),(4,2,1.),(4,0,np.nan)])
def test_other_failures_do_not_enable_new_recovery(monkeypatch,code,level1,optimum):
    import kuka_table_sim.demo_qp as module
    calls=[]
    def failure(*args,**kw):
        calls.append(kw)
        return CandidateQPResult('level2_solver_failure',False,diagnostics=dict(
            level2_status_code=code,level1_status_code=level1,
            level1_optimum=optimum,slack_cost_budget=1.))
    monkeypatch.setattr(module,'solve_candidate',failure)
    result,attempts=module.solve_with_retry(numerical_recovery=True)
    assert not result.solved and len(calls)==len(attempts)==1
