"""Opt-in, paid Track refill and actual independent-round onset admission.

This module does not change legacy Yield refill or dispatch a torque.  Track
payments default to a consumed task-prefix boundary with an exact remaining
common Brake/Yield continuation.  An explicit read-only zero-optimum admission
may additionally cover an unchanged nominal Track prefix.  Both an entire remaining refill
and the proposed rate-limited jump resettle that SAME physical suffix, with
its native prefix floors and upper spills.  The owner must install the
returned certificate and run the current raw guards.  Without that additional
admission it must plan/verify a NEW task prefix before dispatch; a nonzero or
unverified budget-dependent QP prefix is never reused.
"""
from dataclasses import asdict, replace
import math

import numpy as np

from .dual_fast_step import FastSnapshot, model_signature, snapshot_signature
from .dual_supervisor import Mode
from .recovery_certificate import rebase_certificate


def onset_gate(snapshot, contact, mode, terminal_latched, cap_J,
               continuation_ready, previous_end_s, now, capture_ready=True, *,
               balance_tolerance_J=1e-12, clock_tolerance_s=1e-9):
    """Pure current-state gate, not a prediction or a contact-force estimator.

    ``contact`` is the independently observed scheduled-activity history.  A
    zero force or zero point power does not occur in this interface.  Caller
    ``continuation_ready`` must mean coverage under the NEW immutable input
    revision, not a stale scalar reserve or an old no-human queue.
    """
    if not all(math.isfinite(float(x)) for x in
               (cap_J, now, balance_tolerance_J, clock_tolerance_s)):
        raise ValueError('finite onset settings required')
    if min(cap_J, now, balance_tolerance_J, clock_tolerance_s) < 0:
        raise ValueError('nonnegative onset settings required')
    if previous_end_s is not None and not math.isfinite(previous_end_s):
        raise ValueError('finite previous input end required')
    reasons=[]
    if terminal_latched or Mode(mode)==Mode.TERMINAL_YIELD:
        reasons.append('terminal_latch')
    if Mode(mode)!=Mode.TRACK:
        reasons.append('captured_Track_required')
    if not capture_ready:
        reasons.append('capture_not_ready')
    if previous_end_s is not None and now<=previous_end_s+clock_tolerance_s:
        reasons.append('previous_input_not_ended')
    if contact is None or abs(contact.time_s-now)>clock_tolerance_s:
        reasons.append('current_contact_sample_required')
    elif contact.contact_active:
        reasons.append('independent_contact_active')
    elif not contact.dwell_ready:
        reasons.append('continuous_no_contact_dwell_pending')
    if not math.isfinite(snapshot.B_H) or abs(snapshot.B_H-cap_J)>balance_tolerance_J:
        reasons.append('actual_human_bank_not_full')
    if snapshot.balances[0]<0 or snapshot.B_H<0:
        reasons.append('actual_floor_violation')
    if not continuation_ready:
        reasons.append('new_input_pair_continuation_required')
    return dict(ready=not reasons,reasons=reasons,time_s=float(now),
        B_H_J=float(snapshot.B_H),cap_J=float(cap_J),
        previous_end_s=previous_end_s,capture_ready=bool(capture_ready),
        continuation_ready=bool(continuation_ready),
        contact=None if contact is None else asdict(contact),
        balance_tolerance_J=balance_tolerance_J)


class TrackRefill:
    """Separate slow payment clock; legacy PaidRecovery remains Yield-only.

    The owner delivers due reserve packets BEFORE ``step`` and invokes the
    supervisor fast tick ONCE AFTER any admitted ledger jump.  No payment is
    admitted on a pre-existing current raw E or H guard.  Outstanding packets
    are conservatively covered too.  No catch-up amount accrues on skipped or
    rejected ticks, and a terminal observation permanently closes this helper.
    """
    def __init__(self):
        self.last_payment_s=None
        self.terminal_seen=False

    def step(self,sim,manager,cert,cursor,config,*,nominal_prefix_admission=None):
        obs=sim.power_observer;ledger=obs.ledger;paid=obs.paid
        now=float(sim.data.time);c=paid.config
        contact=paid.contact;tol=c.clock_tolerance_s
        initial=FastSnapshot.capture(sim,ledger)
        result=dict(paid=False,reason='',amount_J=0.,cert=None,cursor=cursor,
            time_s=now,before_J=initial.balances.tolist(),after_J=initial.balances.tolist(),
            contact=None if contact is None else asdict(contact),
            no_contact_dwell_required_s=c.no_contact_dwell_s,
            rate_J_s=c.transfer_rate_J_s,slow_period_s=c.slow_period_s,
            balance_tolerance_J=c.balance_tolerance_J)

        def deny(reason,**extra):
            return dict(result,reason=reason,**extra)

        if not math.isfinite(now) or now<0:
            raise ValueError('finite nonnegative actual simulated time required')
        if self.last_payment_s is not None and now<self.last_payment_s-tol:
            raise ValueError('monotonic Track payment clock required')
        self.terminal_seen=(self.terminal_seen or manager.terminal_latched
                            or manager.mode==Mode.TERMINAL_YIELD)
        if self.terminal_seen:return deny('terminal_latch_denies_transfer')
        if manager.mode!=Mode.TRACK:return deny('Track_required')
        if contact is None or abs(contact.time_s-now)>tol:
            return deny('current_contact_sample_required')
        if contact.contact_active:return deny('contact_freezes_transfer')
        if not contact.dwell_ready:return deny('no_contact_dwell_pending')
        if self.last_payment_s is not None and now-self.last_payment_s<c.slow_period_s-tol:
            return deny('slow_tick_not_due')
        if initial.balances[0]<0 or initial.B_H<0:
            return deny('actual_floor_violation')
        if initial.H_cap is None or abs(c.target_B_H_J-initial.H_cap)>c.balance_tolerance_J:
            return deny('refill_target_must_equal_actual_human_cap')
        gap=initial.H_cap-initial.B_H
        if gap<=c.balance_tolerance_J:return deny('actual_target_ready',target_ready=True)
        raw=None if manager.theta_sw is None else np.asarray(manager.theta_sw,float)
        if raw is None or raw.shape!=(2,) or not np.isfinite(raw).all():
            return deny('current_raw_threshold_required')
        if initial.balances[0]<=raw[0]:return deny('current_raw_E_guard')
        if initial.B_H<=raw[1]:return deny('current_raw_H_guard')
        queued=[item[3] for item in manager._queue]
        if any(p.available_at<=now+tol for p in queued):
            return deny('due_reserve_packet_must_be_delivered_first')
        raw_E_bound=max([float(raw[0])]+[p.R_E_J+config.eta_E_J for p in queued])
        if not isinstance(cursor,(int,np.integer)) or not 0<=cursor<len(cert.commands):
            return deny('unexpired_joint_continuation_required')
        task_remaining=cursor<cert.prefix_steps
        if task_remaining and nominal_prefix_admission is None:
            return deny('unconsumed_task_prefix_requires_new_zero_optimum_proof')
        if task_remaining and any(p!='Track' for p in cert.phases[cursor:cert.prefix_steps]):
            return deny('remaining_task_prefix_is_not_nominal_Track')
        if any(p not in ('Delay','Brake','Yield') for p in cert.phases[max(cursor,cert.prefix_steps):]):
            return deny('remaining_suffix_is_not_fixed_common_backup')
        if obs.known_hand is not cert._common.hand:
            return deny('actual_hand_revision_does_not_match_continuation')
        if model_signature(sim.model)!=cert.identity.model_sha256:
            return deny('actual_native_model_does_not_match_continuation')
        tag=None
        if cert.boundary_state_ids is not None:
            from .demo_runtime import controller_state_hash
            tag=controller_state_hash(sim.controller)
        covered=cert.check_boundary(cursor,initial,cert.identity,boundary_state_id=tag)
        if not covered.valid:return deny('actual_continuation_boundary_rejected',error=covered.reason)
        amount=min(c.transfer_rate_J_s*c.slow_period_s,gap,
                   max(0.,initial.balances[0]-raw_E_bound))
        if amount<=0:return deny('no_admissible_payment_amount')
        projected=replace(initial,E_c=initial.E_c-amount,B_H=initial.B_H+amount)
        fully_paid=replace(initial,E_c=initial.E_c-gap,B_H=initial.H_cap)
        # A callback-free, account-only rebase is valid only because the
        # immutable certified suffix is a fixed ledger-independent policy.
        try:
            entire=rebase_certificate(cert,cursor,fully_paid)
            partial=rebase_certificate(cert,cursor,projected)
        except (ValueError,RuntimeError) as exc:
            return deny('paired_continuation_rebase_rejected',error=str(exc))
        if not entire.feasible or not partial.feasible:
            return deny('post_payment_joint_continuation_rejected',
                error=entire.first_failure or partial.first_failure)
        full_R=entire.remaining_reserves(0);post_R=partial.remaining_reserves(0)
        full_margin=fully_paid.balances-full_R-[config.eta_E_J,config.eta_H_J]
        post_margin=projected.balances-post_R-[config.eta_E_J,config.eta_H_J]
        if (np.any(full_margin<0) or fully_paid.balances[0]<=raw_E_bound):
            return deny('entire_refill_cannot_preserve_joint_reserve',
                insufficient=True,full_margin_J=full_margin.tolist())
        if np.any(post_margin<0) or projected.balances[0]<=raw_E_bound:
            return deny('payment_cannot_preserve_joint_reserve',post_margin_J=post_margin.tolist())
        prefix_info=None
        if task_remaining:
            # The callback must bind the exact immutable command prefix to a
            # certified zero-correction nominal plan, and prove its hard/soft
            # zero-optimum rows under BOTH entire and incremental paid banks.
            # A mode-changing hypothetical forecast or a feasible nonzero-QP
            # command is not an admissible substitute for that contract.
            try:
                admitted=nominal_prefix_admission(entire,partial)
                if isinstance(admitted,tuple) and len(admitted)==2:
                    valid,prefix_info=admitted
                else:
                    valid,prefix_info=admitted,None
            except Exception as exc:
                return deny('nominal_prefix_admission_exception',error=str(exc))
            if not isinstance(valid,(bool,np.bool_)) or not valid:
                return deny('nominal_prefix_admission_rejected',admission=prefix_info)
        # Exact suffix/account coverage is necessary, not permission to reuse
        # an old task QP.  Only the explicit additional zero-optimum callback
        # above can retain the same nominal task commands.
        if snapshot_signature(FastSnapshot.capture(sim,ledger))!=snapshot_signature(initial):
            raise RuntimeError('Track payment verification mutated actual state')
        reserve=max(raw_E_bound,float(post_R[0]+config.eta_E_J))
        ledger.paid_refill(amount,reserve)
        after=FastSnapshot.capture(sim,ledger)
        if snapshot_signature(after)!=snapshot_signature(projected):
            raise RuntimeError('actual paid jump differs from verified projected state')
        self.last_payment_s=now
        return dict(result,paid=True,reason='paid_Track_transfer',amount_J=float(amount),
            cert=partial,cursor=0,after_J=after.balances.tolist(),
            full_remaining_refill_J=float(gap),post_reserves_J=post_R.tolist(),
            full_reserves_J=full_R.tolist(),post_margin_J=post_margin.tolist(),
            raw_theta_J=raw.tolist(),queued_raw_E_bound_J=raw_E_bound,
            target_ready=abs(after.B_H-initial.H_cap)<=c.balance_tolerance_J,
            closure_error_J=list(ledger.closure()),
            jump_sum_error_J=float(after.balances.sum()-initial.balances.sum()),
            remaining_task_prefix_reused=bool(task_remaining),
            nominal_prefix_admission=prefix_info,
            scope=('same exact finite nominal Track prefix plus fixed backup; explicit zero-optimum admission'
                if task_remaining else 'same exact finite fixed backup; fresh task QP/verification required'))
