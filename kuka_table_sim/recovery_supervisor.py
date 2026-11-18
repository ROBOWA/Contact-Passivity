"""Verified recovery transitions extending the unchanged Stage-3 supervisor.

This class performs no physics or energy settlement. Contact/activity, paid
refill admission, C2/force handoff checks and continuation proofs come from
the deterministic scenario owner. Raw guards/floor checks and fast/slow
clocks retain their inherited priority.
"""
from dataclasses import dataclass
import math

from .dual_supervisor import (
    ContinuationVerification,DualSupervisor,Mode,YieldEntryVerification,
)
from .paid_recovery import ContactObservation


@dataclass(frozen=True)
class RecoveryContinuationVerification(ContinuationVerification):
    """Explicit piY-only proof required to enter terminal Yield directly.

`strict_fixed_yield` certifies CURRENT and all covered future commands use
the same fixed policy, unlike a generic Brake-then-Yield continuation.
"""
    strict_fixed_yield: bool = False
    slew_checked: bool = False
    max_positive_p_H_W: float = 0.

    def __post_init__(self):
        super().__post_init__()
        if not math.isfinite(self.max_positive_p_H_W) or self.max_positive_p_H_W < 0:
            raise ValueError('finite nonnegative strict-Yield positive-power maximum required')


class RecoverySupervisor(DualSupervisor):
    def fast_tick(self,now,balances,state_signature,verifier,*,qp_requested=True):
        decision=super().fast_tick(now,balances,state_signature,verifier,qp_requested=qp_requested)
        # Preserve the exact augmented state guarded BEFORE any later paid
        # jump/installation; installing a continuation is not a guard check.
        self._guard_state_signature=state_signature
        return decision

    def _live(self,now):
        self._time(now)
        if not self.initialized:
            raise ValueError('initialize a verified continuation first')
        if self.mode==Mode.HALTED:
            raise ValueError('failed fixture cannot resume transitions')
        if self._last_tick is not None and now<self._last_tick-self.config.clock_tolerance_s:
            raise ValueError('transition clock moved before the current fast tick')

    def _same_guard_tick(self,now,signature):
        if self._last_tick is None or abs(now-self._last_tick)>self.config.clock_tolerance_s:
            raise ValueError('recovery transition requires same-time fast guard check')
        if signature!=getattr(self,'_guard_state_signature',None):
            raise ValueError('recovery transition requires post-jump actual state guard check')

    def _ordinary(self):
        if self.terminal_latched or self.mode==Mode.TERMINAL_YIELD:
            raise PermissionError('terminal latch permanently denies recovery/rejoin')

    def resume_audited_yield(self,now,source_strict_entry_time,entry_verification):
        """Adopt an independently audited running Yield snapshot, not a reentry."""
        self._live(now);self._ordinary()
        if self.mode!=Mode.TRACK or self._last_tick is not None or self.strict_yield_entry_time is not None:
            raise ValueError('audited Yield adoption is initialization-only')
        self._time(source_strict_entry_time)
        tol=self.config.clock_tolerance_s
        if source_strict_entry_time>now+tol:
            raise ValueError('source strict Yield entry cannot be in the future')
        e=entry_verification;p=self._last_check
        if not isinstance(e,YieldEntryVerification):
            raise ValueError('explicit continuing fixed-Yield verification required')
        bad=(not e.feasible or not e.physical_checked or not e.both_accounts_checked
            or not e.slew_checked or e.policy_id!=self.config.fixed_yield_policy_id
            or abs(e.checked_at-now)>tol or p is None
            or e.state_signature!=p.state_signature or abs(p.checked_at-now)>tol
            or e.max_positive_p_H_W>self.config.yield_power_tolerance_W
            or e.horizon_s<self.config.fast_period_s)
        if bad:return self._halt(now,e.first_failure or 'audited_yield_continuation_unverified')
        self.mode,self.destination=Mode.YIELD,Mode.YIELD
        self.strict_yield_entry_time=float(source_strict_entry_time)
        event=self._event('audited_ordinary_yield_adopted',now,
            source_strict_entry_time=float(source_strict_entry_time),policy_id=e.policy_id,
            tested_horizon_s=e.horizon_s,max_positive_p_H_W=e.max_positive_p_H_W)
        return self._decision(now,event)

    def begin_recover(self,now,signature,contact,dwell_ready,target_ready,
                      whole_funding_verified,continuation,verifier,*,qp_requested=True):
        self._live(now);self._ordinary();self._same_guard_tick(now,signature)
        if self.mode!=Mode.YIELD:raise ValueError('Recover begins only from ordinary Yield')
        if not isinstance(contact,ContactObservation):
            raise ValueError('timestamped independent contact observation required')
        contact_ok=(abs(contact.time_s-now)<=self.config.clock_tolerance_s
                    and not contact.contact_active and contact.dwell_ready)
        if (self._last_guard is not None or not contact_ok
            or not all(x is True for x in (dwell_ready,target_ready,whole_funding_verified))):
            event=self._event('recover_admission_denied',now,contact_current_clear=contact_ok,
                dwell_ready=bool(dwell_ready),target_ready=bool(target_ready),
                whole_funding_verified=bool(whole_funding_verified),raw_guard=self._last_guard)
            return self._decision(now,event)
        proof,failure=self._verify(continuation,now,signature,verifier)
        if failure:return self._halt(now,'recover_admission_'+failure)
        self.continuation,self._last_check=continuation,proof
        self.mode=Mode.RECOVER
        if qp_requested:self.activate_qp(now)
        else:self.suspend_qp(now,'Recover_submode_suspended')
        event=self._event('verified_recover_started',now,continuation_id=continuation.identifier,
            contact_sample_time_s=contact.time_s,source_strict_entry_time=self.strict_yield_entry_time)
        return self._decision(now,event,qp_requested)

    def complete_recover(self,now,signature,handoff_passed,continuation,verifier):
        self._live(now);self._ordinary();self._same_guard_tick(now,signature)
        if self.mode!=Mode.RECOVER:raise ValueError('Track handoff requires Recover mode')
        if handoff_passed is not True:
            event=self._event('recover_handoff_not_passed',now)
            return self._decision(now,event,True)
        proof,failure=self._verify(continuation,now,signature,verifier)
        if failure:return self._halt(now,'recover_handoff_'+failure)
        self.continuation,self._last_check=continuation,proof
        self.mode=Mode.TRACK
        self.activate_qp(now)
        event=self._event('verified_recover_handoff_track',now,
            continuation_id=continuation.identifier,current_C2_force_tolerance_passed=True)
        return self._decision(now,event,True)

    def recontact(self,now,signature,contact_active,continuation,verifier):
        self._live(now)
        if type(contact_active) is not bool:
            raise TypeError('independent contact activity Boolean required')
        if not contact_active:
            event=self._event('recontact_not_active',now)
            return self._decision(now,event)
        if self.mode not in (Mode.YIELD,Mode.RECOVER,Mode.TERMINAL_YIELD):
            raise ValueError('recontact Brake applies only to Yield/Recover')
        self.destination=Mode.TERMINAL_YIELD if self.terminal_latched else Mode.YIELD
        if (continuation is None or abs(continuation.created_at-now)>self.config.clock_tolerance_s
            or self.continuation is not None and continuation.identifier==self.continuation.identifier):
            return self._halt(now,'recontact_fresh_continuation_required')
        proof,failure=self._verify(continuation,now,signature,verifier)
        if failure:return self._halt(now,'recontact_'+failure)
        self.continuation,self._last_check=continuation,proof
        self.mode=Mode.BRAKE
        self.suspend_qp(now,'recontact')
        event=self._event('recontact_verified_brake',now,
            continuation_id=continuation.identifier,destination=self.destination.value,
            contact_active=True)
        return self._decision(now,event,dispatch=proof.command_suffix)

    def terminal_funding_failure(self,now,signature,continuation,verifier,direct_yield=True):
        self._live(now)
        self.terminal_latched=True
        self.suspend_qp(now,'terminal_funding')
        if self.terminal_latch_time is None:self.terminal_latch_time=float(now)
        self.destination=Mode.TERMINAL_YIELD
        self._last_guard='controller'
        self._event('controller_funding_terminal_latch',now,
            reason='whole_refill_recover_funding_unavailable',direct_yield=bool(direct_yield))
        proof,failure=self._verify(continuation,now,signature,verifier)
        if failure:return self._halt(now,'terminal_funding_'+failure)
        if direct_yield:
            strict=(isinstance(proof,RecoveryContinuationVerification)
                and proof.strict_fixed_yield and proof.slew_checked
                and proof.max_positive_p_H_W<=self.config.yield_power_tolerance_W)
            if not strict:return self._halt(now,'terminal_direct_fixed_yield_unverified')
            self.mode=Mode.TERMINAL_YIELD
            if self.strict_yield_entry_time is None:self.strict_yield_entry_time=float(now)
        else:self.mode=Mode.BRAKE
        self.continuation,self._last_check=continuation,proof
        event=self._event('terminal_funding_verified_dispatch',now,
            continuation_id=continuation.identifier,destination=self.destination.value,
            policy_id=self.config.fixed_yield_policy_id,direct_fixed_yield=bool(direct_yield))
        return self._decision(now,event,dispatch=proof.command_suffix)
