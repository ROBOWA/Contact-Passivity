"""Preserved bounded retry, then opt-in exact level-2 numerical recovery.

Original successful decisions use the unchanged augmented OSQP attempts. Only
continued maximum-iteration failure, or inaccurate infeasibility contradicted
by a successful finite level-1 optimum, enables torque-only subset elimination
with a primal/dual optimality certificate. Neither hard rows, objective,
lex budget nor physical tolerances change. Timings are offline measurements.
This module never applies a torque or admits a successor fallback.
"""
import copy
from time import perf_counter

import numpy as np

from .dual_candidate_qp import solve_candidate,tracking_hessian
from .stage3_supervised_study import candidate as original_candidate
from .force_field import tracking_objective, objective_record, quadratic_value, commanded_objective
from .dual_fast_step import snapshot_signature


def solve_with_retry(*args,retry_max_iter=300000,numerical_recovery=False,**kwargs):
    first_limit=kwargs.get('max_iter',30000)
    if retry_max_iter is not None and (not isinstance(retry_max_iter,int) or retry_max_iter<first_limit):
        raise ValueError('retry iteration cap must be an integer at least the first cap')
    attempts=[]
    def solve(limit,formulation="augmented"):
        options=dict(kwargs,max_iter=limit)
        if formulation!="augmented":options["level2_formulation"]=formulation
        result=solve_candidate(*args,**options)
        attempts.append(dict(max_iter=limit,formulation=formulation,status=result.status,solved=result.solved,
            timings=copy.deepcopy(result.timings),diagnostics=copy.deepcopy(result.diagnostics)))
        return result
    result=solve(first_limit)
    def recoverable_failure(value):
        if value.solved or value.status!='level2_solver_failure':return False
        code=value.diagnostics.get('level2_status_code')
        if code==7:return True
        # OSQP's inaccurate infeasibility is not a hard-row LP certificate.
        # This extra route is opt-in and requires a finite successful level1;
        # the existing recovery additionally certifies its original-unit LP
        # witness, convex optimality, all rows and the identical lex budget.
        return bool(numerical_recovery and code==4 and
            value.diagnostics.get('level1_status_code')==0 and
            np.isfinite(value.diagnostics.get('level1_optimum',np.nan)) and
            np.isfinite(value.diagnostics.get('slack_cost_budget',np.nan)))
    if (retry_max_iter is not None and retry_max_iter>first_limit and not result.solved
        and recoverable_failure(result)):
        result=solve(retry_max_iter)
    if numerical_recovery and recoverable_failure(result):
        result=solve(first_limit,'torque_only')
    return result,attempts


def candidate(sim,snapshot,nominal,hand,theta,predictor,truth,*,fault=None,retry_max_iter=300000):
    if fault is not None:
        # Existing explicit watchdog/infeasibility/rejection injections retain
        # their accepted semantics and never exercise this optional retry.
        return original_candidate(sim,snapshot,nominal,hand,theta,predictor,truth,fault=fault)
    started=perf_counter();center=predictor.replay(snapshot,nominal)
    configured=getattr(getattr(predictor.limits,'force_field',None),'enabled',False)
    field=predictor.field_at(snapshot,center) if configured else None
    soft_A,soft_upper,info=predictor.local_power_rows(snapshot,nominal,theta)
    within_slew=np.all(abs(nominal-snapshot.previous)<=
        np.asarray(predictor.limits.slew_Nm_s)*sim.timing.control_period+1e-7)
    cheap=center.accepted and within_slew and np.all(soft_upper>=-1e-8) and not (field and field['active'])
    row=dict(cheap_nominal=bool(cheap),theta_qp_J=theta,soft_intercepts=soft_upper,
        soft_model=info,active_rows=[],slack=[0.,0.],linearization_s=0.,solve_s=0.,
        solver_attempts=[],bounded_retry=False,
        retry_scope='existing iteration retry, then exact torque-only numerical recovery on nonconvergence; unchanged rows/objective/lex budget; offline timing')
    if field is not None:row['objective']=objective_record(field,snapshot_signature(snapshot),nominal)
    if cheap:torque=np.asarray(nominal).copy();row['status']='solved_nominal'
    else:
        linear=predictor.linearize(snapshot,nominal,center=center) if configured else predictor.linearize(snapshot,nominal)
        H,g,constant,H0=tracking_objective(sim.arm.torque_limit,linear,field)
        if field is not None:row['objective']=objective_record(field,snapshot_signature(snapshot),nominal,linear,H0)
        sol,attempts=solve_with_retry(nominal,snapshot.previous,sim.arm.torque_limit,
            np.asarray(predictor.limits.slew_Nm_s),sim.timing.control_period,
            linear['hard_A'],linear['hard_upper'],soft_A,soft_upper,
            np.ones(2),np.ones(2),H,hard_tolerances=linear['hard_tolerances'],
            soft_tolerances=np.array([1e-8,1e-8]),soft_enabled=info.get('soft_enabled'),retry_max_iter=retry_max_iter,numerical_recovery=True,g=g)
        total={key:sum(a['timings'].get(key,0.) for a in attempts)
               for key in ('level1','level2','postcheck','total')}
        row.update(status=sol.status,slack=sol.sigma,linearization_s=linear['seconds'],
            solver_timings_s=total,solve_s=total['total'],diagnostics=sol.diagnostics,
            solver_attempts=attempts,bounded_retry=len(attempts)>1)
        if not sol.solved:
            row['elapsed_s']=perf_counter()-started
            return None,row,'qp_hard_infeasible' if sol.status=='hard_affine_infeasible' else 'qp_solver_failure'
        torque=sol.torque;residual=linear['hard_A']@sol.delta-linear['hard_upper']
        row['solver_delta_Nm']=sol.delta.copy()
        if field and field['active']:
            # Even a zero correction under an active field is a solved candidate,
            # never a reusable nominal-feasibility shortcut.
            row['status']='solved'
            row['objective']['raw_solver_objective']=quadratic_value(H,g,sol.delta,constant)
            row['objective']['executed_objective']=commanded_objective(H,g,torque,nominal,constant)
        row['active_rows']=[name for name,r in zip(linear['hard_names'],residual) if r>=-1e-7]
    row.update(delta_peak_Nm=float(abs(torque-nominal).max()),torque_Nm=torque,
        slew_peak_Nm_s=float((abs(torque-snapshot.previous)/sim.timing.control_period).max()))
    delta=torque-nominal;soft_margin=soft_upper+np.asarray(row['slack'])-soft_A@delta
    row.update(nominal_Nm=nominal,delta_Nm=delta,soft_row_margins=soft_margin,
        active_soft_rows=[name for name,margin in zip(('human_HOCBF','controller_rate'),soft_margin) if info.get('soft_enabled',[True,True])[0 if name=='human_HOCBF' else 1] and margin<=1e-7],
        affine_soft_A=soft_A)
    verified=truth.replay(snapshot,torque);predicted=predictor.replay(snapshot,torque)
    row.update(truth_accepted=verified.accepted,truth_reasons=verified.reasons,
        verification_s=verified.seconds,
        model_prefix_debit_error_J=float(abs(predicted.trace['debit']-verified.trace['debit']).max()))
    if getattr(getattr(truth,'limits',None),'native_force_upper_advisory',False):
        a=verified.trace
        row['native_force_advisory']=dict(policy='Stage13-A-native-upper-advisory-v1',
            Fn_max_N=float(a['Fn'].max()),Fn_end_max_N=float(a['Fn_end'].max()),
            margin_N=float(15.-max(a['Fn'].max(),a['Fn_end'].max())),
            interval_over_15=bool(np.any(a['Fn']>15.) or np.any(a['Fn_end']>15.)),
            eligible_credit_W=0.,booked_credit_J=0.)
    residual,names,tolerance,raw=truth.hard_values(snapshot,verified.trace);limiting=int(np.argmax(residual))
    row['verifier_limiting_row']=dict(name=names[limiting],raw_residual=float(raw[limiting]),
        tolerance=float(tolerance[limiting]),margin=float(-residual[limiting]))
    row['elapsed_s']=perf_counter()-started
    if not verified.accepted:return None,row,'qp_solved_rejected'
    return verified,row,None
