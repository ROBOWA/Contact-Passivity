"""Stage-2 torque candidates: hard physical rows and two-level soft shaping.

This module never advances a plant, applies a torque, clips a physical balance,
or selects a fallback. A solved affine QP still requires original nonlinear
verification. Timings are measurements of offline solver execution.
"""
from dataclasses import dataclass, field
from time import perf_counter

import numpy as np
import osqp
from scipy import sparse
from scipy.optimize import linprog
from .force_field import quadratic_value


@dataclass
class CandidateQPResult:
    status: str
    solved: bool
    torque: np.ndarray | None = None
    delta: np.ndarray | None = None
    sigma: np.ndarray | None = None
    normalized_slack_cost: float | None = None
    level1_optimum: float | None = None
    timings: dict = field(default_factory=dict)
    diagnostics: dict = field(default_factory=dict)


def advance_shaping(theta_qp, theta_raw, gamma_J_per_s, T_f):
    """Exogenous joule thresholds, clipped per fast step, without guard logic.

    Raw coefficients are neither actual balances nor termination guards. Inputs
    are never mutated. No reserve/guard or physical-floor value enters here.
    """
    old, raw, gamma = [np.asarray(x, dtype=float) for x in
                       (theta_qp, theta_raw, gamma_J_per_s)]
    if old.shape != raw.shape or old.shape != gamma.shape:
        raise ValueError('shaping arrays must have the same shape')
    if not all(np.all(np.isfinite(x)) for x in (old, raw, gamma)):
        raise ValueError('finite shaping coefficients required')
    if np.any(gamma < 0) or not np.isfinite(T_f) or T_f <= 0:
        raise ValueError('nonnegative shaping rate and positive fast step required')
    return np.clip(raw, old-gamma*T_f, old+gamma*T_f)


def tracking_hessian(Wtau, Jlin, Jang, L, Wv, w_omega):
    """Exact Hessian of the specified torque/end-velocity tracking objective."""
    Wtau, Jlin, Jang, L, Wv = [np.asarray(x, dtype=float) for x in
                               (Wtau, Jlin, Jang, L, Wv)]
    n = Wtau.shape[0] if Wtau.ndim == 2 else 0
    if (Wtau.shape != (n,n) or L.shape != (n,n) or
        Jlin.ndim != 2 or Jlin.shape[1] != n or
        Jang.ndim != 2 or Jang.shape[1] != n or
        Wv.shape != (Jlin.shape[0],Jlin.shape[0])):
        raise ValueError('incompatible tracking objective shapes')
    if not all(np.all(np.isfinite(x)) for x in (Wtau,Jlin,Jang,L,Wv)):
        raise ValueError('finite tracking objective required')
    if not np.isfinite(w_omega) or w_omega < 0:
        raise ValueError('nonnegative angular weight required')
    if not np.allclose(Wtau,Wtau.T,atol=1e-12,rtol=0) or not np.allclose(Wv,Wv.T,atol=1e-12,rtol=0):
        raise ValueError('symmetric tracking weights required')
    if np.linalg.eigvalsh(Wtau).min() <= 0 or np.linalg.eigvalsh(Wv).min() < -1e-12:
        raise ValueError('positive torque and semidefinite velocity weights required')
    linear = Jlin @ L
    angular = Jang @ L
    H = Wtau + linear.T @ Wv @ linear + w_omega * angular.T @ angular
    return .5*(H+H.T)


def _matrix(A, upper, n, name):
    A = np.asarray(A, dtype=float)
    upper = np.asarray(upper, dtype=float)
    if A.size == 0:
        A = np.empty((0,n))
    if A.ndim != 2 or A.shape[1] != n or upper.shape != (A.shape[0],):
        raise ValueError(name+' row shape mismatch')
    if not np.all(np.isfinite(A)) or np.any(np.isnan(upper)):
        raise ValueError(name+' rows must be finite, with no NaN bounds')
    return A, upper


def solve_candidate(nominal, previous, magnitude_limits, slew_limits_Nm_s, dt,
                    hard_A, hard_upper, soft_A, soft_upper, normalizers,
                    slack_weights, H, *, hard_tolerances=None,
                    soft_tolerances=None, lex_tolerance=1e-8,
                    solver_tolerance=1e-9, torque_tolerance=1e-7,
                    max_iter=30000, level2_formulation="augmented", soft_enabled=None, g=None):
    """Return an affine torque candidate; ordinary failures are result statuses.

    Rows are in original physical units and are functions of delta_tau:
      hard_A @ delta <= hard_upper
      soft_A @ delta <= soft_upper + sigma, sigma >= 0.
    First minimize sum_i weights_i*sigma_i/normalizer_i. Then minimize
    .5*delta.T@H@delta + g.T@delta at that slack cost (plus lex_tolerance). Neither hard
    rows nor actual actuator/slew limits receive slack. Numerical tolerances
    are postchecked separately in original row units.
    """
    if level2_formulation not in ('augmented','torque_only'):
        raise ValueError('known level-2 numerical formulation required')
    started = perf_counter()
    timing = dict(level1=0., level2=0., postcheck=0., total=0.)
    nominal, previous, limits, rates = [np.asarray(x,dtype=float) for x in
                                        (nominal,previous,magnitude_limits,slew_limits_Nm_s)]
    n = nominal.size
    g = np.zeros(n) if g is None else np.asarray(g, float)
    if g.shape != (n,) or not np.isfinite(g).all():
        raise ValueError('finite tracking linear term required')
    if nominal.shape != (n,) or n == 0 or any(x.shape != (n,) for x in (previous,limits,rates)):
        raise ValueError('matching nonempty actuator vectors required')
    if not all(np.all(np.isfinite(x)) for x in (nominal,previous,limits,rates)):
        raise ValueError('finite actuator inputs required')
    if np.any(limits <= 0) or np.any(rates < 0) or not np.isfinite(dt) or dt <= 0:
        raise ValueError('positive magnitude/step and nonnegative slew required')
    for value in (lex_tolerance, solver_tolerance, torque_tolerance):
        if not np.isfinite(value) or value < 0:
            raise ValueError('finite nonnegative solver tolerances required')
    if solver_tolerance == 0 or max_iter < 1:
        raise ValueError('positive solver tolerance/iteration limit required')
    hard_A, hard_upper = _matrix(hard_A,hard_upper,n,'hard')
    soft_A, soft_upper = _matrix(soft_A,soft_upper,n,'soft')
    m = len(soft_upper)
    norms, weights = [np.asarray(x,dtype=float) for x in (normalizers,slack_weights)]
    if norms.shape != (m,) or weights.shape != (m,) or any(
            np.any(x <= 0) or not np.all(np.isfinite(x)) for x in (norms,weights)):
        raise ValueError('positive finite soft normalizers and weights required')
    ht = np.full(len(hard_upper),1e-8) if hard_tolerances is None else np.broadcast_to(
        np.asarray(hard_tolerances,dtype=float),hard_upper.shape).copy()
    st = np.full(m,1e-8) if soft_tolerances is None else np.broadcast_to(
        np.asarray(soft_tolerances,dtype=float),soft_upper.shape).copy()
    if any(np.any(x < 0) or not np.all(np.isfinite(x)) for x in (ht,st)):
        raise ValueError('finite nonnegative physical-row tolerances required')
    enabled=np.ones(m,dtype=bool) if soft_enabled is None else np.asarray(soft_enabled)
    if enabled.shape!=(m,) or enabled.dtype.kind!='b':
        raise ValueError('one explicit Boolean activity flag per soft row required')
    if not np.all(enabled):
        # Omit inapplicable model rows AND their auxiliary variables. Hard
        # debit/geometry rows and the tracking objective are never masked.
        result=solve_candidate(nominal,previous,limits,rates,dt,hard_A,hard_upper,
            soft_A[enabled],soft_upper[enabled],norms[enabled],weights[enabled],H,
            hard_tolerances=ht,soft_tolerances=st[enabled],lex_tolerance=lex_tolerance,
            solver_tolerance=solver_tolerance,torque_tolerance=torque_tolerance,
            max_iter=max_iter,level2_formulation=level2_formulation,g=g)
        if result.sigma is not None:
            expanded=np.zeros(m);expanded[enabled]=result.sigma;result.sigma=expanded
        result.diagnostics.update(soft_enabled=enabled.tolist(),
            omitted_soft_rows=np.flatnonzero(~enabled).tolist(),
            inactive_slack_policy='omitted variables; reported inactive slack exactly zero')
        result.timings['total']=perf_counter()-started
        return result
    H = np.asarray(H,dtype=float)
    if H.shape != (n,n) or not np.all(np.isfinite(H)) or not np.allclose(H,H.T,atol=1e-12,rtol=0):
        raise ValueError('finite symmetric tracking Hessian required')
    try:
        # A scalar objective normalization leaves the minimizer unchanged while
        # avoiding artificially tiny torque columns when all tracking costs are
        # large. B whitens H/objective_scale, not the original cost units.
        objective_scale = float(np.max(np.diag(H)))
        B = np.sqrt(objective_scale)*np.linalg.solve(np.linalg.cholesky(H).T,np.eye(n))
        qz = B.T@g/objective_scale
    except np.linalg.LinAlgError as exc:
        raise ValueError('tracking Hessian must be positive definite') from exc
    lo = np.maximum(-limits,previous-rates*dt)-nominal
    hi = np.minimum(limits,previous+rates*dt)-nominal
    diagnostic = dict(box_delta_lower=lo.tolist(), box_delta_upper=hi.tolist(),
        lex_tolerance=float(lex_tolerance), solver_tolerance=float(solver_tolerance),
        torque_tolerance=float(torque_tolerance),hard_tolerances=ht.tolist(),
        soft_tolerances=st.tolist(),normalizers=norms.tolist(),weights=weights.tolist(),
        objective_scale=objective_scale,
        scope='affine candidate only; nonlinear verifier still required; offline timing')

    def fail(status, **detail):
        timing['total'] = perf_counter()-started
        return CandidateQPResult(status,False,timings=timing.copy(),
                                 diagnostics={**diagnostic,**detail})

    if np.any(lo > hi):
        return fail('hard_actuator_bounds_infeasible')
    if np.any(np.isneginf(hard_upper)) or np.any(np.isneginf(soft_upper)):
        return fail('hard_affine_infeasible',reason='negative infinite upper bound')
    # Remove only tautological upper-infinite rows from solver construction.
    hard_finite = np.isfinite(hard_upper)
    soft_finite = np.isfinite(soft_upper)
    if not np.all(soft_finite):
        raise ValueError('soft upper bounds must be finite; omit unused soft rows')
    if (np.all(lo <= 0) and np.all(hi >= 0) and
            np.all(hard_upper >= 0) and np.all(soft_upper >= 0) and not np.any(g)):
        timing['total'] = perf_counter()-started
        diagnostic.update(level1_status='analytic zero slack lower bound',
                          level2_status='analytic zero tracking lower bound',
                          max_hard_violation=0.,max_soft_violation=0.)
        return CandidateQPResult('solved_nominal',True,nominal.copy(),np.zeros(n),
                                 np.zeros(m),0.,0.,timing.copy(),diagnostic)

    # Whiten delta=B z, giving .5*z.T*z for level 2. Slacks s are normalized.
    hard_block = np.column_stack((hard_A[hard_finite]@B,np.zeros((hard_finite.sum(),m))))
    soft_block = np.column_stack((soft_A@B,-np.diag(norms)))
    box_block = np.column_stack((B,np.zeros((n,m))))
    A_lp = np.vstack((hard_block,soft_block,box_block,-box_block))
    b_lp = np.r_[hard_upper[hard_finite],soft_upper,hi,-lo]
    scale = np.maximum.reduce((np.linalg.norm(A_lp,axis=1),abs(b_lp),np.full(len(b_lp),1e-12)))
    objective = np.r_[np.zeros(n),weights]
    t0 = perf_counter()
    level1 = linprog(objective,A_ub=A_lp/scale[:,None],b_ub=b_lp/scale,
        bounds=[(None,None)]*n+[(0,None)]*m,method='highs',
        options={'primal_feasibility_tolerance':max(solver_tolerance,1e-10),
                 'dual_feasibility_tolerance':max(solver_tolerance,1e-10)})
    timing['level1'] = perf_counter()-t0
    diagnostic.update(level1_status=str(level1.message),level1_status_code=int(level1.status))
    if level1.status == 2:
        # Unlimited soft slack cannot cause infeasibility: only true hard rows/box.
        return fail('hard_affine_infeasible')
    if not level1.success or level1.x is None or not np.all(np.isfinite(level1.x)):
        return fail('level1_solver_failure')
    f1 = max(0.,float(weights @ level1.x[n:]))
    slack_budget = f1+lex_tolerance
    A2 = [hard_block,soft_block,box_block]
    low2 = [np.full(len(hard_block),-np.inf),np.full(m,-np.inf),lo]
    up2 = [hard_upper[hard_finite],soft_upper,hi]
    if m:
        slack_block = np.column_stack((np.zeros((m,n)),np.eye(m)))
        cost_block = objective[None,:]
        A2 += [slack_block,cost_block]
        low2 += [np.zeros(m),np.array([-np.inf])]
        up2 += [np.full(m,np.inf),np.array([slack_budget])]
    raw = np.vstack(A2)
    low2, up2 = np.concatenate(low2), np.concatenate(up2)
    # Constraint normalization is numerical only; physical postchecks use originals.
    row_scale = np.maximum(np.linalg.norm(raw,axis=1),1e-12)
    t0 = perf_counter()
    if level2_formulation == 'torque_only':
        from .lexicographic_recovery import solve_torque_only
        level2,recovery_diagnostic=solve_torque_only(B,H,lo,hi,hard_A,hard_upper,
            soft_A,soft_upper,norms,weights,slack_budget,level1.x,ht,
            torque_tolerance,solver_tolerance,max_iter,qz=qz,g=g)
        diagnostic.update(recovery_diagnostic)
    else:
        solver = osqp.OSQP()
        t0 = perf_counter()
        solver.setup(P=sparse.block_diag((sparse.eye(n,format='csc'),sparse.csc_matrix((m,m))),format='csc'),
            q=np.r_[qz,np.zeros(m)],A=sparse.csc_matrix(raw/row_scale[:,None]),
            l=low2/row_scale,u=up2/row_scale,verbose=False,
            eps_abs=solver_tolerance,eps_rel=solver_tolerance,
            max_iter=max_iter,polishing=True,warm_starting=False)
        level2 = solver.solve(raise_error=False)
    timing['level2'] = perf_counter()-t0
    diagnostic.update(level2_status=level2.info.status,
                      level2_status_code=int(level2.info.status_val),
                      level2_iterations=int(level2.info.iter),
                      level1_optimum=f1,slack_cost_budget=slack_budget,
                      level1_dual_lower_bound=float((b_lp/scale)@level1.ineqlin.marginals))
    if level2.info.status_val not in (1,2) or level2.x is None or not np.all(np.isfinite(level2.x)):
        return fail('level2_solver_failure')
    t0 = perf_counter()
    delta = B @ level2.x[:n]
    raw_s = level2.x[n:]
    if m and raw_s.min() < -10*solver_tolerance:
        return fail('primal_rejection',reason='negative normalized slack')
    # Remove only tiny signed solver roundoff in the auxiliary slack variables;
    # this never alters torque, accounts, hard bounds or the physical plant.
    s = np.maximum(raw_s,0.)
    sigma = norms*s
    cost = float(weights @ s)
    hard_violation = hard_A@delta-hard_upper
    soft_violation = soft_A@delta-soft_upper-sigma
    box_violation = np.maximum(lo-delta,delta-hi)
    lex_error = cost-slack_budget
    diagnostic.update(max_hard_violation=float(max(0.,hard_violation.max(initial=-np.inf))),
        max_soft_violation=float(max(0.,soft_violation.max(initial=-np.inf))),
        max_torque_violation=float(max(0.,box_violation.max(initial=-np.inf))),
        normalized_slack_cost=cost,lex_cost_error=float(lex_error),
        normalized_slack_roundoff_projection=float(max(0.,-raw_s.min(initial=0.))),
        tracking_cost=quadratic_value(H,g,delta),objective_linear_term=g.tolist())
    timing['postcheck'] = perf_counter()-t0
    if (np.any(hard_violation>ht) or np.any(soft_violation>st) or
        np.any(box_violation>torque_tolerance) or
        lex_error>solver_tolerance*max(1.,abs(f1))):
        return fail('primal_rejection')
    timing['total'] = perf_counter()-started
    return CandidateQPResult('solved',True,nominal+delta,delta,sigma,cost,f1,
                             timing.copy(),diagnostic)
