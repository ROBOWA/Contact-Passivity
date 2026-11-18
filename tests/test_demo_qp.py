"""Bounded numeric retry and admission-path tests, not applied-controller proof."""
from types import SimpleNamespace

import numpy as np

from kuka_table_sim.demo_qp import candidate,solve_with_retry
from kuka_table_sim.dual_candidate_qp import CandidateQPResult


def problem():
    return (np.zeros(7),np.zeros(7),np.array([100.,100.,80.,80.,60.,40.,40.]),
        np.array([300.,300.,250.,250.,200.,150.,150.]),.001,
        np.zeros((0,7)),np.zeros(0),
        np.array([[-.015,.003,.0007,-.0003,.0001,0.,0.],[.02,-.01,0.,0.,0.,0.,0.]]),
        np.array([-.00336937355,564.013683]),np.ones(2),np.ones(2),
        np.diag([.0001,.00012,.0002,.0003,.0005,.0007,.001]))


def test_bounded_second_solve_preserves_original_rows_and_tolerances():
    args=problem();before=[a.copy() if isinstance(a,np.ndarray) else a for a in args]
    result,attempts=solve_with_retry(*args,max_iter=1,retry_max_iter=300000,
        hard_tolerances=np.zeros(0),soft_tolerances=np.array([1e-8,1e-8]))
    assert len(attempts)==2 and not attempts[0]['solved']
    assert attempts[0]['diagnostics']['level2_status_code']==7
    assert attempts[0]['max_iter']==1 and attempts[1]['max_iter']==300000
    assert result.solved,result.diagnostics
    assert np.all(args[7]@result.delta<=args[8]+result.sigma+1e-8)
    assert np.all(abs(result.torque)<=args[2]+1e-7)
    assert np.all(abs(result.torque-args[1])<=args[3]*args[4]+1e-7)
    assert result.diagnostics['lex_cost_error']<=1e-9
    for actual,old in zip(args,before):
        if isinstance(actual,np.ndarray):np.testing.assert_array_equal(actual,old)


def test_no_retry_for_hard_infeasibility_or_disabled_policy():
    args=list(problem());args[5]=np.zeros((1,7));args[6]=np.array([-1.])
    result,attempts=solve_with_retry(*args,retry_max_iter=300000)
    assert not result.solved and result.status=='hard_affine_infeasible' and len(attempts)==1
    result,attempts=solve_with_retry(*problem(),max_iter=1,retry_max_iter=None)
    assert not result.solved and len(attempts)==1


def test_retry_failure_remains_failure_and_first_diagnostics_are_retained(monkeypatch):
    import kuka_table_sim.demo_qp as module
    calls=[]
    def failure(*args,**kw):
        calls.append(kw['max_iter'])
        return CandidateQPResult('level2_solver_failure',False,
            diagnostics={'level2_status_code':7,'first_marker':len(calls)},timings={'total':.01})
    monkeypatch.setattr(module,'solve_candidate',failure)
    result,attempts=solve_with_retry(*problem())
    assert not result.solved and calls==[30000,300000]
    assert attempts[0]['diagnostics']['first_marker']==1
    assert attempts[1]['diagnostics']['first_marker']==2


def test_explicit_fault_delegates_unchanged_instead_of_retrying(monkeypatch):
    import kuka_table_sim.demo_qp as module
    seen=[];expected=(None,{'status':'injected'},'qp_timeout')
    def original(*args,**kw):seen.append(kw);return expected
    monkeypatch.setattr(module,'original_candidate',original)
    monkeypatch.setattr(module,'solve_with_retry',lambda *a,**k:None/0)
    assert candidate(None,None,None,None,None,None,None,fault='qp_timeout') is expected
    assert seen==[{'fault':'qp_timeout'}]


def test_successful_affine_retry_still_requires_original_nonlinear_truth_gate(monkeypatch):
    import kuka_table_sim.demo_qp as module
    args=problem();sol,_=solve_with_retry(*args)
    assert sol.solved
    trace=dict(debit=np.zeros((4,2)))
    calls=[]
    class Predictor:
        limits=SimpleNamespace(slew_Nm_s=np.full(7,300.))
        def replay(self,s,tau):calls.append('predictor');return SimpleNamespace(accepted=True,trace=trace)
        def local_power_rows(self,s,tau,theta):return args[7],args[8],{}
        def linearize(self,s,tau):
            return dict(hard_A=args[5],hard_upper=args[6],hard_tolerances=np.zeros(0),
                Jlin=np.zeros((3,7)),Jang=np.zeros((3,7)),L=np.eye(7),seconds=0.,hard_names=[])
    class Truth:
        def replay(self,s,tau):
            calls.append('original_nonlinear_replay')
            return SimpleNamespace(accepted=False,reasons=['injected_original_force_limit'],trace=trace,seconds=0.)
        def hard_values(self,s,trace_):
            calls.append('original_hard_values')
            return np.array([.2]),['original_force_limit'],np.array([1e-7]),np.array([.2000001])
    attempts=[dict(timings={'total':.01}),dict(timings={'total':.02})]
    monkeypatch.setattr(module,'solve_with_retry',lambda *a,**kw:(sol,attempts))
    sim=SimpleNamespace(arm=SimpleNamespace(torque_limit=args[2]),timing=SimpleNamespace(control_period=.001))
    snapshot=SimpleNamespace(previous=np.zeros(7))
    verified,row,reason=candidate(sim,snapshot,np.zeros(7),None,np.array([.1,.001]),Predictor(),Truth())
    assert verified is None and reason=='qp_solved_rejected'
    assert row['bounded_retry'] and not row['truth_accepted']
    assert row['verifier_limiting_row']['name']=='original_force_limit'
    assert 'original_nonlinear_replay' in calls and 'original_hard_values' in calls
    assert row['solver_timings_s']['total']==.03
