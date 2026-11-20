"""Exact torque-only numerical recovery for the two-row lexicographic QP.

No hard constraint/objective/lex budget is relaxed. For c_i=w_i/n_i,
 sum c_i max(a_i delta-b_i,0)<=z is equivalent to every nonempty
subset inequality sum c_i(a_i delta-b_i)<=z. Auxiliary slacks are
recovered minimally AFTER the strictly convex torque problem. This module
never advances a plant or overrides nonlinear/successor admission.
"""
from itertools import combinations
from types import SimpleNamespace
import numpy as np
from scipy.optimize import LinearConstraint,minimize,nnls
from .force_field import quadratic_value


def subset_rows(soft_A,soft_upper,normalizers,weights,budget):
    """Original torque units; all slack splits on the level-1 face remain free."""
    A=np.asarray(soft_A,float);b=np.asarray(soft_upper,float)
    if len(b)>2:raise ValueError('numerical recovery is scoped to at most two shaping rows')
    c=np.asarray(weights,float)/np.asarray(normalizers,float);rows=[];upper=[]
    for size in range(1,len(b)+1):
        for ix in combinations(range(len(b)),size):
            ix=np.array(ix);rows.append(c[ix]@A[ix]);upper.append(budget+c[ix]@b[ix])
    return np.asarray(rows).reshape(-1,A.shape[1]),np.asarray(upper)


def solve_torque_only(B,H,lo,hi,hard_A,hard_upper,soft_A,soft_upper,
                      norms,weights,budget,lp_x,hard_tolerances,
                      torque_tolerance,solver_tolerance,max_iter,*,qz=None,g=None):
    n=B.shape[0];m=len(soft_upper);diagnostic={}
    qz=np.zeros(n) if qz is None else np.asarray(qz,float)
    g=np.zeros(n) if g is None else np.asarray(g,float)
    def failed(reason,status=11,iterations=0):
        diagnostic['recovery_failure']=reason
        return SimpleNamespace(x=None,info=SimpleNamespace(status=reason,status_val=status,iter=iterations)),diagnostic
    if m>2:return failed('unsupported recovery row count')
    finite=np.isfinite(hard_upper);SA,Sb=subset_rows(soft_A,soft_upper,norms,weights,budget)
    A=np.vstack((hard_A[finite]@B,B,-B,SA@B));b=np.r_[hard_upper[finite],hi,-lo,Sb]
    scales=np.maximum(np.linalg.norm(A,axis=1),1e-12);An=A/scales[:,None];bn=b/scales
    x0=np.asarray(lp_x[:n]).copy();d0=B@x0
    cost0=float(weights@np.maximum((soft_A@d0-soft_upper)/norms,0.))
    lex_allow=solver_tolerance*max(1.,abs(budget))
    witness=(np.all(hard_A@d0-hard_upper<=hard_tolerances) and
             np.all(np.maximum(lo-d0,d0-hi)<=torque_tolerance) and cost0<=budget+lex_allow)
    diagnostic.update(level2_formulation='exact torque-only subset inequalities',
        eliminated_slack_variables=m,subset_rows=len(Sb),certified_level1_witness=bool(witness),
        level1_witness_minimum_slack_cost=cost0,level1_witness_tracking_cost=quadratic_value(H,g,d0),
        recovery_iteration_cap=min(int(max_iter),5000),objective_ftol=min(solver_tolerance,1e-13))
    if not witness:return failed('level1 witness original-unit rejection')
    result=minimize(lambda x:.5*x@x+qz@x,x0,jac=lambda x:x+qz,method='SLSQP',
        constraints=[LinearConstraint(An,np.full(len(bn),-np.inf),bn)],
        options=dict(ftol=min(solver_tolerance,1e-13),maxiter=min(int(max_iter),5000),disp=False))
    diagnostic.update(recovery_status=int(result.status),recovery_message=str(result.message))
    if not result.success or not np.all(np.isfinite(result.x)):
        return failed('torque-only solver failure',7 if result.status==9 else 11,int(result.nit))
    z=result.x;residual=An@z-bn;active=residual>=-1e-7
    try:
        multipliers,_=nnls(An[active].T,-(z+qz),maxiter=min(int(max_iter),10000))
    except (RuntimeError,ValueError) as exc:return failed('torque-only dual certificate failure:'+type(exc).__name__)
    stationarity=z+qz+An[active].T@multipliers
    dual_vector=qz+An[active].T@multipliers
    dual=-.5*np.dot(dual_vector,dual_vector)-bn[active]@multipliers
    primal=.5*z@z+qz@z;gap=primal-dual;complementarity=float(np.max(abs(multipliers*residual[active]),initial=0.))
    optimality_tolerance=10*solver_tolerance*max(1.,abs(primal))
    diagnostic.update(kkt_stationarity_inf=float(abs(stationarity).max(initial=0.)),
        kkt_complementarity_inf=complementarity,normalized_duality_gap=float(gap),
        normalized_primal_objective=float(primal),normalized_dual_lower_bound=float(dual),
        optimality_tolerance=float(optimality_tolerance),active_dual_rows=int(active.sum()),
        recovery_row_scale_min=float(scales.min()),recovery_row_scale_max=float(scales.max()))
    if (abs(stationarity).max(initial=0.)>optimality_tolerance or
        complementarity>optimality_tolerance or abs(gap)>optimality_tolerance):
        return failed('torque-only optimality certificate rejection',11,int(result.nit))
    delta=B@z;s=np.maximum((soft_A@delta-soft_upper)/norms,0.)
    # All ORIGINAL-unit hard/box/soft/lex checks still run in solve_candidate.
    return SimpleNamespace(x=np.r_[z,s],info=SimpleNamespace(status='solved torque-only certified',status_val=1,iter=int(result.nit))),diagnostic
