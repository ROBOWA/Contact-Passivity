"""Opt-in Stage9 solver-point realization before predictive/native advance.

The legacy candidate and solver are unchanged. A finite solved point can lie
just outside the actuator box within its existing solver torque tolerance.
Stage9 realizes that point through the SAME strict amplitude/slew map used by
certification, then independently rechecks the original affine rows, unchanged
slack/lex budget, tracking objective tolerance and both native models. A failed
postcheck is a solved-but-rejected candidate, never an automatic fallback.
"""
from time import perf_counter

import numpy as np

from .compliant_yield import apply_torque_limits
from .demo_qp import candidate as _legacy_candidate
from .dual_candidate_qp import tracking_hessian
from .force_field import tracking_objective, quadratic_value, validate_record, commanded_objective
from .dual_fast_step import snapshot_signature


def _expanded(values,enabled,default):
    """Solver diagnostics may contain only applicable soft-row variables."""
    values=np.asarray(values,float)
    if values.shape==enabled.shape:return values.copy()
    if values.shape==(int(enabled.sum()),):
        result=np.full(len(enabled),default,dtype=float);result[enabled]=values;return result
    raise ValueError('solver soft diagnostic dimension does not match enabled rows')


def realized_candidate(sim,snapshot,nominal,hand,theta,predictor,truth,*,fault=None,retry_max_iter=300000):
    verified,row,reason=_legacy_candidate(sim,snapshot,nominal,hand,theta,predictor,truth,
        fault=fault,retry_max_iter=retry_max_iter)
    # Preserve explicit failures/faults and the exact analytical cheap witness.
    if reason is not None or row.get('status')=='solved_nominal':return verified,row,reason
    raw=np.asarray(row['torque_Nm'],float).copy()
    actual=apply_torque_limits(raw,snapshot.previous,sim.arm.torque_limit,
        np.asarray(predictor.limits.slew_Nm_s),sim.timing.control_period)
    if np.array_equal(raw,actual):return verified,row,reason
    began=perf_counter();row=dict(row);diagnostic=dict(row.get('diagnostics',{}))
    raw_delta=raw-np.asarray(nominal);delta=actual-np.asarray(nominal)
    evidence=dict(changed=True,raw_torque_Nm=raw.copy(),realized_torque_Nm=actual.copy(),
        maximum_projection_Nm=float(abs(actual-raw).max()),
        actuator_map='same strict amplitude/slew intersection as certificate/runtime',
        objective_slack_limits_unchanged=True)
    row['actuator_realization']=evidence

    def reject(why,**extra):
        evidence.update(accepted=False,first_failure=why,seconds=perf_counter()-began,**extra)
        return None,row,'qp_solved_rejected'

    required=('solver_tolerance','torque_tolerance','slack_cost_budget','level1_optimum')
    if not all(k in diagnostic for k in required):
        return reject('existing_solver_certificate_missing')
    solver_tol=float(diagnostic['solver_tolerance']);torque_tol=float(diagnostic['torque_tolerance'])
    if evidence['maximum_projection_Nm']>torque_tol:
        return reject('actuator_projection_exceeds_original_torque_tolerance')
    try:
        linear=predictor.linearize(snapshot,nominal)
        record=row.get('objective')
        field=record['field'] if record is not None else None
        if record is not None:
            validate_record(record,predictor.limits.force_field,
                predictor.force_observation(snapshot,linear['center']),snapshot_signature(snapshot))
        H,g,constant,_=tracking_objective(sim.arm.torque_limit,linear,field)
        A=np.asarray(row['affine_soft_A'],float);upper=np.asarray(row['soft_intercepts'],float)
        sigma=np.asarray(row['slack'],float)
        enabled=np.asarray(row['soft_model'].get('soft_enabled',np.ones(len(sigma),bool)),bool)
        norms=_expanded(diagnostic.get('normalizers',np.ones(len(sigma))),enabled,1.)
        weights=_expanded(diagnostic.get('weights',np.ones(len(sigma))),enabled,1.)
        soft_tol=_expanded(diagnostic.get('soft_tolerances',np.full(len(sigma),1e-8)),enabled,1e-8)
        hard_residual=linear['hard_A']@delta-linear['hard_upper']
        soft_residual=A@delta-upper-sigma
        lo=np.maximum(-sim.arm.torque_limit,snapshot.previous-np.asarray(predictor.limits.slew_Nm_s)*sim.timing.control_period)
        hi=np.minimum(sim.arm.torque_limit,snapshot.previous+np.asarray(predictor.limits.slew_Nm_s)*sim.timing.control_period)
        box_residual=np.maximum(lo-actual,actual-hi)
        raw_J=commanded_objective(H,g,raw,nominal);J=commanded_objective(H,g,actual,nominal)
        J_bound=solver_tol*max(1.,abs(raw_J))
        cost=float(weights[enabled]@(sigma[enabled]/norms[enabled]))
        lex_error=cost-float(diagnostic['slack_cost_budget'])
        lex_bound=solver_tol*max(1.,abs(float(diagnostic['level1_optimum'])))
    except (ValueError,KeyError,IndexError) as exc:
        return reject('realized_original_row_reconstruction_failed',error=str(exc))
    checks=dict(original_hard_rows=bool(np.all(hard_residual<=linear['hard_tolerances'])),
        original_soft_rows=bool(np.all(soft_residual[enabled]<=soft_tol[enabled])),
        nonnegative_unchanged_slacks=bool(np.all(sigma>=0) and np.all(sigma[~enabled]==0)),
        original_actuator_rows=bool(np.all(box_residual<=torque_tol)),
        unchanged_weighted_slack_budget=bool(lex_error<=lex_bound),
        original_tracking_objective_tolerance=bool(abs(J-raw_J)<=J_bound))
    evidence.update(checks=checks,raw_tracking_cost=raw_J,realized_tracking_cost=J,
        tracking_cost_change=J-raw_J,tracking_cost_change_bound=J_bound,
        weighted_slack_cost=cost,weighted_slack_budget=float(diagnostic['slack_cost_budget']),
        weighted_slack_budget_error=lex_error,weighted_slack_budget_error_bound=lex_bound,
        max_hard_violation=float(max(0.,hard_residual.max(initial=-np.inf))),
        max_soft_violation=float(max(0.,soft_residual[enabled].max(initial=-np.inf))),
        max_actuator_violation_Nm=float(max(0.,box_residual.max(initial=-np.inf))),
        inactive_slacks_exact_zero=bool(np.all(sigma[~enabled]==0)),
        finite_difference_s=float(linear['seconds']))
    if not all(checks.values()):return reject('realized_point_fails_original_affine_or_objective_postcheck')
    realized_truth=truth.replay(snapshot,actual);realized_predictor=predictor.replay(snapshot,actual)
    evidence.update(original_plant_accepted=bool(realized_truth.accepted),
        predictor_accepted=bool(realized_predictor.accepted),
        original_plant_reasons=realized_truth.reasons,predictor_reasons=realized_predictor.reasons)
    if not realized_truth.accepted:
        return reject('realized_point_original_plant_rejection')
    # The existing controller gates the approximate model through its affine
    # rows and records its nonlinear replay for debit error.  Do not add a new
    # nonlinear approximate-model acceptance gate during numerical realization.
    pred_debit=realized_predictor.trace.get('debit') if realized_predictor.trace else None
    if (pred_debit is None or pred_debit.shape!=realized_truth.trace['debit'].shape
        or not np.isfinite(pred_debit).all()):
        return reject('realized_point_predictor_debit_trace_invalid')
    evidence['predictor_native_acceptance_is_extra_gate']=False
    soft_margin=upper+sigma-A@delta
    row['raw_solver_point']=dict(torque_Nm=raw,delta_Nm=raw_delta,
        delta_peak_Nm=float(abs(raw_delta).max()),tracking_cost=raw_J,
        max_hard_violation=diagnostic.get('max_hard_violation'),
        max_soft_violation=diagnostic.get('max_soft_violation'),
        max_torque_violation=diagnostic.get('max_torque_violation'),
        scope='original solved point and solver attempts retained; never advanced as actual torque')
    row.update(torque_Nm=actual,delta_Nm=delta,delta_peak_Nm=float(abs(delta).max()),
        slew_peak_Nm_s=float((abs(actual-snapshot.previous)/sim.timing.control_period).max()),
        soft_row_margins=soft_margin,
        active_rows=[name for name,r in zip(linear['hard_names'],hard_residual) if r>=-1e-7],
        active_soft_rows=[name for i,(name,margin) in enumerate(zip(('human_HOCBF','controller_rate'),soft_margin)) if enabled[i] and margin<=1e-7],
        truth_accepted=True,truth_reasons=[],verification_s=realized_truth.seconds,
        model_prefix_debit_error_J=float(abs(realized_predictor.trace['debit']-realized_truth.trace['debit']).max()))
    residual,names,tolerance,native_raw=truth.hard_values(snapshot,realized_truth.trace)
    limiting=int(np.argmax(residual))
    row['verifier_limiting_row']=dict(name=names[limiting],raw_residual=float(native_raw[limiting]),
        tolerance=float(tolerance[limiting]),margin=float(-residual[limiting]))
    row['diagnostics']=dict(diagnostic,tracking_cost=J,normalized_slack_cost=cost,
        lex_cost_error=lex_error,max_hard_violation=evidence['max_hard_violation'],
        max_soft_violation=evidence['max_soft_violation'],max_torque_violation=evidence['max_actuator_violation_Nm'],
        raw_solver_tracking_cost=raw_J,actuator_realization_rechecked=True,
        numerical_solver_certificate_scope='solver attempts apply to raw point; realized point checked with unchanged rows/slacks/objective tolerance')
    evidence.update(accepted=True,first_failure=None,seconds=perf_counter()-began)
    if record is not None and field['active']:
        record['executed_objective']=commanded_objective(H,g,actual,nominal,constant)
    row['elapsed_s']=float(row.get('elapsed_s',0.))+evidence['seconds']
    return realized_truth,row,None
