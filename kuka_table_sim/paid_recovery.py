"""Contact dwell and paid refill admission; no recovery dynamics or safety oracle.

The activity bit is an independently supplied contact branch, never inferred
from zero force/power. Funding arithmetic is only necessary: an external
original-model verifier must validate the entire refill/Recover plan AND the
joint continuation at the proposed post-transfer balances before mutation.
All rates/timestamps refer to simulated time. No bottom clipping or refund.
"""
from dataclasses import dataclass
import math
from typing import Any

from .dual_supervisor import Mode


@dataclass(frozen=True)
class RecoveryConfig:
    slow_period_s: float = .01
    no_contact_dwell_s: float = .2
    transfer_rate_J_s: float = .01
    target_B_H_J: float = .05
    max_contact_gap_s: float = .0015
    eta_E_J: float = .001
    eta_H_J: float = .00001
    clock_tolerance_s: float = 1e-9
    balance_tolerance_J: float = 1e-12

    def __post_init__(self):
        if not all(math.isfinite(getattr(self,k)) for k in self.__dataclass_fields__):
            raise ValueError('finite recovery coefficients required')
        if min(self.slow_period_s,self.max_contact_gap_s) <= 0:
            raise ValueError('positive slow period/contact sampling gap required')
        if min(self.no_contact_dwell_s,self.transfer_rate_J_s,self.target_B_H_J,
               self.eta_E_J,self.eta_H_J,self.clock_tolerance_s,self.balance_tolerance_J) < 0:
            raise ValueError('nonnegative dwell/rate/target/margins/tolerances required')


@dataclass(frozen=True)
class ContactObservation:
    time_s: float
    contact_active: bool
    recontact: bool
    continuity_reset: bool
    no_contact_since_s: float | None
    no_contact_duration_s: float
    dwell_ready: bool


@dataclass(frozen=True)
class FundingBudget:
    """Supplied all-prefix physical debits, excluding paid transfers.

E/H_debit cover ALL remaining refill waiting and Recover. R_end is the
separate terminal continuation reserve at its end. These fields do not prove
that intermediate human prefixes are funded; the verifier must check that.
"""
    plan_id: str
    sampled_at: float
    state_signature: str
    E_debit_J: float
    H_debit_J: float
    R_end_E_J: float
    R_end_H_J: float

    def __post_init__(self):
        numbers=(self.sampled_at,self.E_debit_J,self.H_debit_J,self.R_end_E_J,self.R_end_H_J)
        if not self.plan_id or not self.state_signature or not all(math.isfinite(x) for x in numbers):
            raise ValueError('identified finite funding plan required')
        if min(numbers) < 0:
            raise ValueError('nonnegative time/prefix reserves required')


@dataclass(frozen=True)
class TransferProposal:
    time_s: float
    state_signature: str
    delta_J: float
    full_remaining_refill_J: float
    before_b_E_J: float
    before_B_H_J: float
    post_b_E_J: float
    post_B_H_J: float
    funding: FundingBudget


@dataclass(frozen=True)
class TransferVerification:
    valid: bool
    state_signature: str
    checked_at: float
    post_b_E_J: float
    post_B_H_J: float
    funding_plan_id: str
    both_accounts_checked: bool
    physical_checked: bool
    terminal_checked: bool
    whole_refill_recover_checked: bool
    continuation_id: str
    continuation: Any = None
    first_failure: str = ''

    def __post_init__(self):
        if not all(math.isfinite(x) for x in (self.checked_at,self.post_b_E_J,self.post_B_H_J)):
            raise ValueError('finite projected-state verification required')


@dataclass(frozen=True)
class TransferDecision:
    amount_J: float
    reason: str
    signal_brake: bool
    full_funding_insufficient: bool
    full_funding_verified: bool
    recover_ready: bool
    contact: ContactObservation | None
    proposal: TransferProposal | None
    verification: TransferVerification | None
    closure_error_J: tuple
    event_id: str


class PaidRecovery:
    """Pure deterministic admission/ledger transaction, not a state machine."""
    def __init__(self,config=RecoveryConfig(),*,event_prefix='paid-recovery'):
        self.config=config
        self.event_prefix=event_prefix
        self.events=[]
        self.contact=None
        self._last_slow=None
        self._terminal_seen=False

    def _event(self,now,kind,**data):
        event_id=f'{self.event_prefix}-{len(self.events)+1:06d}'
        self.events.append(dict(event_id=event_id,time_s=float(now),kind=kind,**data))
        return event_id

    def observe_contact(self,time_s,active):
        if type(active) is not bool:
            raise TypeError('independent contact activity Boolean required')
        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError('finite nonnegative contact timestamp required')
        old=self.contact;tol=self.config.clock_tolerance_s
        if old is not None and time_s <= old.time_s+tol:
            raise ValueError('strictly increasing contact sample timestamps required')
        gap=old is not None and time_s-old.time_s > self.config.max_contact_gap_s+tol
        recontact=bool(active and old is not None and not old.contact_active)
        since=None if active else (time_s if old is None or old.contact_active or gap else old.no_contact_since_s)
        duration=0. if since is None else time_s-since
        self.contact=ContactObservation(float(time_s),active,recontact,bool(gap),since,
            duration,not active and duration+tol>=self.config.no_contact_dwell_s)
        self._event(time_s,'contact_sample',active=active,recontact=recontact,
                    continuity_reset=bool(gap),no_contact_duration_s=duration)
        return self.contact

    def _decision(self,now,ledger,reason,*,amount=0.,brake=False,insufficient=False,
                  verified=False,ready=False,proposal=None,verification=None):
        closure=tuple(float(x) for x in ledger.closure())
        event_id=self._event(now,reason,amount_J=float(amount),signal_brake=bool(brake),
            full_funding_insufficient=bool(insufficient),full_funding_verified=bool(verified),
            recover_ready=bool(ready),closure_error_J=closure)
        return TransferDecision(float(amount),reason,bool(brake),bool(insufficient),bool(verified),
            bool(ready),self.contact,proposal,verification,closure,event_id)

    def step(self,now,mode,terminal_latched,ledger,state_signature,funding=None,verifier=None):
        """Attempt at most rho*Ts J; verify projected state before paid_refill.

The callback must be read-only and work on an isolated projected snapshot.
Repeated/missed slow ticks never grant accumulated catch-up credit. A full
funding failure is returned to the owner for its terminal-latch policy.
"""
        c=self.config;tol=c.clock_tolerance_s
        if not math.isfinite(now) or now < 0 or not state_signature:
            raise ValueError('identified finite nonnegative step time required')
        if self._last_slow is not None and now < self._last_slow-tol:
            raise ValueError('monotonic simulated slow clock required')
        mode=Mode(mode)
        self._terminal_seen=self._terminal_seen or bool(terminal_latched) or mode==Mode.TERMINAL_YIELD
        if self._terminal_seen:
            return self._decision(now,ledger,'terminal_latch_denies_transfer')
        if self.contact is None or abs(self.contact.time_s-now)>tol:
            return self._decision(now,ledger,'current_contact_sample_required')
        if self.contact.contact_active:
            return self._decision(now,ledger,'contact_freezes_transfer',
                brake=mode in (Mode.YIELD,Mode.RECOVER))
        if mode!=Mode.YIELD:
            return self._decision(now,ledger,'ordinary_yield_required')
        if self._last_slow is not None and now-self._last_slow < c.slow_period_s-tol:
            return self._decision(now,ledger,'slow_tick_not_due')
        self._last_slow=float(now)
        if not self.contact.dwell_ready:
            return self._decision(now,ledger,'no_contact_dwell_pending')
        state=ledger.state
        if state.b_E<0 or state.B_H<0:
            return self._decision(now,ledger,'actual_floor_violation')
        if not isinstance(funding,FundingBudget) or verifier is None:
            return self._decision(now,ledger,'verified_funding_plan_required')
        if funding.state_signature!=state_signature or abs(funding.sampled_at-now)>tol:
            return self._decision(now,ledger,'funding_plan_stale_or_wrong_state')
        gap=max(0.,c.target_B_H_J-state.B_H)
        if ledger.config.H_cap is not None and c.target_B_H_J>ledger.config.H_cap:
            return self._decision(now,ledger,'human_cap_below_target',insufficient=True)
        E_required=gap+funding.E_debit_J+funding.R_end_E_J+c.eta_E_J
        H_required=funding.H_debit_J+funding.R_end_H_J+c.eta_H_J
        if state.b_E<E_required or state.B_H+gap<H_required:
            return self._decision(now,ledger,'whole_funding_insufficient',insufficient=True)
        cap_room=math.inf if ledger.config.H_cap is None else ledger.config.H_cap-state.B_H
        amount=min(c.transfer_rate_J_s*c.slow_period_s,gap,
                   state.b_E-funding.R_end_E_J-c.eta_E_J,cap_room)
        amount=max(0.,amount)  # amount only; balances themselves are never clipped.
        proposal=TransferProposal(float(now),state_signature,amount,gap,state.b_E,state.B_H,
            state.E_c-amount-state.E_min,state.B_H+amount,funding)
        before=ledger.__dict__.copy()
        before_state=(state.E_c,state.B_H,state.E_min)
        error=None
        try:
            checked=verifier(proposal)
        except Exception as exc:
            error=exc;checked=None
        # The callback is an oracle boundary, not a place to settle real work.
        if before!=ledger.__dict__ or before_state!=(state.E_c,state.B_H,state.E_min):
            raise RuntimeError('transfer verifier mutated the actual ledger')
        if error is not None:
            return self._decision(now,ledger,'transfer_verifier_exception',proposal=proposal)
        if not isinstance(checked,TransferVerification):
            return self._decision(now,ledger,'transfer_verifier_bad_result',proposal=proposal)
        valid=(checked.valid and checked.state_signature==state_signature
            and abs(checked.checked_at-now)<=tol
            and checked.post_b_E_J==proposal.post_b_E_J
            and checked.post_B_H_J==proposal.post_B_H_J
            and checked.funding_plan_id==funding.plan_id
            and checked.both_accounts_checked and checked.physical_checked
            and checked.terminal_checked and checked.whole_refill_recover_checked
            and bool(checked.continuation_id) and checked.continuation is not None)
        if not valid:
            return self._decision(now,ledger,'transfer_post_state_rejected',proposal=proposal,
                verification=checked)
        # No rollback path: all rejection-capable physical work happened above.
        if amount:
            ledger.paid_refill(amount,funding.R_end_E_J+c.eta_E_J)
        if (state.b_E,state.B_H)!=(proposal.post_b_E_J,proposal.post_B_H_J):
            raise RuntimeError('paid transfer differs from verified projected balances')
        ready=c.target_B_H_J-state.B_H<=c.balance_tolerance_J
        reason='paid_transfer' if amount else ('funded_target_ready' if ready else 'funded_transfer_paused')
        return self._decision(now,ledger,reason,
            amount=amount,verified=True,ready=ready,proposal=proposal,verification=checked)
