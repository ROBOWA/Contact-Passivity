"""Deterministic multirate guard/latch manager; no physics or safety oracle.

Reserves are atomic paired measurements from ONE rollout. A fresh reserve is
not a continuation certificate: dispatch and candidate-successor admission also
require a root-owned current-state physical/two-account/terminal verification.
All clocks below are simulated clocks; measured wall time never stops a step.
"""
from dataclasses import dataclass
from enum import Enum
import heapq
import math
from typing import Any, Callable

import numpy as np

from .dual_candidate_qp import advance_shaping


class Mode(str, Enum):
    TRACK = 'Track'
    RECOVER = 'Recover'  # reserved; Stage 3 implements no recovery transition
    BRAKE = 'Brake'
    YIELD = 'Yield'
    TERMINAL_YIELD = 'TerminalYield'
    HALTED = 'Halted'


@dataclass(frozen=True)
class SupervisorConfig:
    fast_period_s: float = .001
    slow_period_s: float = .01
    eta_E_J: float = .001
    eta_H_J: float = .00001
    gamma_E_J_s: float = .5
    gamma_H_J_s: float = .1
    max_reserve_age_s: float = .05
    floor_tolerance_J: float = 1e-10
    yield_power_tolerance_W: float = 1e-8
    clock_tolerance_s: float = 1e-9
    fixed_yield_policy_id: str = 'fixed-compliant-yield-v1'

    def __post_init__(self):
        values = [getattr(self, key) for key in self.__dataclass_fields__
                  if key != 'fixed_yield_policy_id']
        if not all(math.isfinite(v) for v in values):
            raise ValueError('finite supervisor coefficients required')
        if min(self.fast_period_s, self.slow_period_s, self.max_reserve_age_s) <= 0:
            raise ValueError('positive simulated periods/reserve age required')
        if min(self.eta_E_J, self.eta_H_J, self.gamma_E_J_s, self.gamma_H_J_s,
               self.floor_tolerance_J, self.yield_power_tolerance_W,
               self.clock_tolerance_s) < 0:
            raise ValueError('nonnegative empirical margins/rates/tolerances required')
        if not self.fixed_yield_policy_id:
            raise ValueError('fixed Yield policy identity required')


@dataclass(frozen=True)
class ReserveMessage:
    order: int
    sampled_at: float
    sent_at: float
    available_at: float
    R_E_J: float
    R_H_J: float
    continuation_id: str = ''

    def __post_init__(self):
        if not isinstance(self.order, int) or self.order < 0:
            raise ValueError('nonnegative integer reserve send-order required')
        if not all(math.isfinite(v) for v in (self.sampled_at, self.sent_at,
                    self.available_at, self.R_E_J, self.R_H_J)):
            raise ValueError('finite paired reserve message required')
        if not (0 <= self.sampled_at <= self.sent_at <= self.available_at):
            raise ValueError('reserve timestamps must be sampled <= sent <= available')
        if min(self.R_E_J, self.R_H_J) < 0:
            raise ValueError('reserves include prefix zero and must be nonnegative')


@dataclass(frozen=True)
class SettledBalances:
    time: float
    b_E: float
    B_H: float
    p_H_max_W: float | None = None  # maximum over ALL just-settled substeps
    positive_human_work_J: float = 0.

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.time, self.b_E, self.B_H,
                                              self.positive_human_work_J)):
            raise ValueError('finite actual settled balance sample required')
        if self.p_H_max_W is not None and not math.isfinite(self.p_H_max_W):
            raise ValueError('finite resolved-substep maximum pH required')
        if self.positive_human_work_J < 0:
            raise ValueError('integral of positive pH must be nonnegative')


@dataclass(frozen=True)
class ContinuationRef:
    identifier: str
    state_signature: str
    created_at: float
    payload: Any = None

    def __post_init__(self):
        if not self.identifier or not self.state_signature or not math.isfinite(self.created_at) or self.created_at<0:
            raise ValueError('identified finite-time continuation required')


@dataclass(frozen=True)
class ContinuationVerification:
    valid: bool
    state_signature: str
    checked_at: float
    valid_through: float
    both_accounts_checked: bool
    terminal_checked: bool
    physical_checked: bool
    command_suffix: Any = None
    first_failure: str = ''
    yield_policy_id: str = 'fixed-compliant-yield-v1'

    def __post_init__(self):
        if not all(math.isfinite(t) for t in (self.checked_at,self.valid_through)) or self.valid_through<self.checked_at:
            raise ValueError('finite ordered continuation verification times required')


@dataclass(frozen=True)
class YieldEntryVerification:
    state_signature: str
    checked_at: float
    policy_id: str
    feasible: bool
    physical_checked: bool
    both_accounts_checked: bool
    slew_checked: bool
    max_positive_p_H_W: float
    horizon_s: float
    first_failure: str = ''

    def __post_init__(self):
        if not all(math.isfinite(t) for t in (self.checked_at,self.max_positive_p_H_W,self.horizon_s)) or self.horizon_s<=0:
            raise ValueError('finite positive tested Yield horizon required')


@dataclass(frozen=True)
class Decision:
    mode: str
    terminal_latched: bool
    qp_allowed: bool
    theta_sw_J: tuple | None
    theta_qp_J: tuple
    guard: str | None
    dispatch: Any
    reserve_order: int | None
    reserve_age_s: float | None
    failure: str | None
    event_id: str
    yield_policy_id: str | None = None
    qp_activation: bool = False
    shaping_update: str = 'not_active'


class DualSupervisor:
    FAULTS = {'qp_hard_infeasible', 'qp_timeout', 'qp_solved_rejected',
              'qp_solver_failure'}

    def __init__(self, config=SupervisorConfig(), *, theta_qp_J=(0., 0.),
                 event_prefix='supervisor'):
        self.config = config
        self.theta_qp = np.asarray(theta_qp_J, dtype=float).copy()
        if self.theta_qp.shape != (2,) or not np.all(np.isfinite(self.theta_qp)):
            raise ValueError('two finite shaping thresholds required')
        self.mode = Mode.TRACK
        self.terminal_latched = False
        self.terminal_latch_time = None
        self.strict_yield_entry_time = None
        self.destination = Mode.YIELD
        self.reserve = None
        self.theta_sw = None
        self.continuation = None
        self.initialized = False
        self.events = []
        self.failure = None
        self._event_prefix = event_prefix
        self._last_tick = None
        self._last_slow_sample = None
        self._last_guard = None
        self._last_check = None
        self._queue = []
        self._schedule_index = 0
        # QP activity is distinct from the hybrid mode (Recover may suspend it).
        self._qp_active = False
        self._shaping_tick = None
        self._shaping_action = 'not_active'
        self._qp_activation = False

    def _event(self, kind, now, **fields):
        event = dict(event_id=f'{self._event_prefix}-{len(self.events)+1:06d}',
                     kind=kind, time=float(now), mode=self.mode.value,
                     terminal_latched=self.terminal_latched, **fields)
        self.events.append(event)
        return event['event_id']

    @staticmethod
    def _time(now):
        if not math.isfinite(now) or now < 0:
            raise ValueError('finite nonnegative simulated time required')

    def slow_due(self, now):
        self._time(now)
        return self._last_slow_sample is None or now-self._last_slow_sample >= self.config.slow_period_s-self.config.clock_tolerance_s

    def note_slow_sample(self, now):
        self._time(now)
        if self._last_slow_sample is not None and now < self._last_slow_sample:
            raise ValueError('slow sample clock moved backward')
        self._last_slow_sample = now

    def schedule_reserve(self, message, now):
        self._time(now)
        self._schedule_index += 1
        heapq.heappush(self._queue, (message.available_at, message.order,
                                    self._schedule_index, message))
        self._event('reserve_scheduled', now, order=message.order,
                    sampled_at=message.sampled_at, sent_at=message.sent_at,
                    available_at=message.available_at)

    def receive_reserve(self, message, now):
        """Atomically accept the paired estimate; never merge E/H from jobs."""
        self._time(now)
        tol = self.config.clock_tolerance_s
        reason = None
        if message.available_at > now+tol:
            reason = 'not_yet_available'
        elif now-message.sampled_at > self.config.max_reserve_age_s+tol:
            reason = 'stale_sample_age'
        elif self.reserve is not None and message.order <= self.reserve.order:
            reason = 'nonincreasing_send_order'
        elif self.reserve is not None and (message.sampled_at < self.reserve.sampled_at-tol
                                          or message.sent_at < self.reserve.sent_at-tol):
            reason = 'older_sample_or_send_time'
        if reason:
            self._event('reserve_rejected', now, order=message.order, reason=reason,
                        sampled_at=message.sampled_at, available_at=message.available_at)
            return False
        self.reserve = message
        self.theta_sw = np.array([message.R_E_J+self.config.eta_E_J,
                                  message.R_H_J+self.config.eta_H_J])
        self._event('reserve_received', now, order=message.order,
                    sampled_at=message.sampled_at, sent_at=message.sent_at,
                    available_at=message.available_at,
                    age_s=now-message.sampled_at, theta_sw_J=self.theta_sw.tolist(),
                    trajectory_id=message.continuation_id)
        return True

    def deliver_due(self, now):
        delivered = []
        while self._queue and self._queue[0][0] <= now+self.config.clock_tolerance_s:
            *_, message = heapq.heappop(self._queue)
            delivered.append(self.receive_reserve(message, now))
        return delivered

    def _verify(self, continuation, now, signature, verifier):
        if continuation is None:
            return None, 'continuation_missing'
        if continuation.created_at > now+self.config.clock_tolerance_s:
            return None, 'continuation_not_yet_available'
        if verifier is None:
            return None, 'continuation_verifier_missing'
        try:
            proof = verifier(continuation, now, signature)
        except Exception as exc:
            return None, 'continuation_verifier_exception:'+type(exc).__name__
        if not isinstance(proof, ContinuationVerification):
            return None, 'continuation_verdict_type'
        if not proof.valid:
            return proof, proof.first_failure or 'continuation_invalid'
        tol = self.config.clock_tolerance_s
        if proof.state_signature != signature or abs(proof.checked_at-now) > tol:
            return proof, 'continuation_stale_state_or_time'
        if proof.valid_through < now+self.config.fast_period_s-tol:
            return proof, 'continuation_horizon_expired'
        if not (proof.both_accounts_checked and proof.terminal_checked and proof.physical_checked):
            return proof, 'continuation_incomplete_verification'
        if proof.yield_policy_id != self.config.fixed_yield_policy_id:
            return proof, 'continuation_wrong_fixed_yield_policy'
        if proof.command_suffix is None:
            return proof, 'continuation_has_no_dispatchable_suffix'
        if hasattr(proof.command_suffix,'__len__') and len(proof.command_suffix)==0:
            return proof, 'continuation_has_no_dispatchable_suffix'
        return proof, None

    def initialize(self, now, message, continuation, state_signature, verifier):
        if self.initialized:
            raise ValueError('supervisor cannot be reinitialized mid-run')
        if not self.receive_reserve(message, now):
            return self._halt(now, 'initial_reserve_unavailable')
        proof, reason = self._verify(continuation, now, state_signature, verifier)
        if reason:
            return self._halt(now, 'initial_'+reason)
        self.continuation, self._last_check = continuation, proof
        self.initialized = True
        event = self._event('initialized_valid_continuation', now,
                            continuation_id=continuation.identifier)
        return self._decision(now, event, False)

    def check_successor(self, continuation, now, state_signature, verifier):
        """Precheck a candidate-compatible successor tail without dispatching it."""
        if self.mode not in (Mode.TRACK,Mode.RECOVER) or self.terminal_latched:
            self._event('candidate_successor_disallowed',now,reason='QP_not_allowed_in_mode')
            return False,None
        proof, reason = self._verify(continuation, now, state_signature, verifier)
        self._event('successor_checked', now, valid=reason is None,
                    first_failure=reason, continuation_id=continuation.identifier)
        return reason is None, proof

    def install_continuation(self, continuation, now, state_signature, verifier):
        """Caller installs only at the matching actual (or resolved successor) state."""
        proof, reason = self._verify(continuation, now, state_signature, verifier)
        if reason:
            self._event('continuation_install_rejected', now, first_failure=reason)
            return False
        self.continuation, self._last_check = continuation, proof
        self._event('continuation_installed', now, continuation_id=continuation.identifier)
        return True

    def _decision(self, now, event, qp=False, dispatch=None):
        return Decision(self.mode.value, self.terminal_latched,
            bool(qp and self.mode in (Mode.TRACK,Mode.RECOVER) and not self.terminal_latched and self._qp_active),
            None if self.theta_sw is None else tuple(self.theta_sw), tuple(self.theta_qp),
            self._last_guard, dispatch, None if self.reserve is None else self.reserve.order,
            None if self.reserve is None else now-self.reserve.sampled_at,
            self.failure, event,
            self.config.fixed_yield_policy_id if self.mode in (Mode.YIELD,Mode.TERMINAL_YIELD) else None,
            self._qp_activation,self._shaping_action)

    def _halt(self, now, reason):
        self.suspend_qp(now,'halted')
        self.mode, self.failure = Mode.HALTED, reason
        event = self._event('halted_failed_fixture', now, first_failure=reason)
        return self._decision(now, event)

    def _dispatch(self, now, state_signature, verifier, reason):
        proof, failure = self._verify(self.continuation, now, state_signature, verifier)
        if failure:
            return self._halt(now, failure)
        self._last_check = proof
        event = self._event('verified_suffix_dispatch', now, reason=reason,
                    continuation_id=self.continuation.identifier,
                    valid_through=proof.valid_through)
        return self._decision(now, event, dispatch=proof.command_suffix)

    def suspend_qp(self, now, reason='non_QP_mode'):
        """End a QP-active interval without advancing its shaping filter."""
        was_active=self._qp_active
        self._qp_active=False;self._qp_activation=False;self._shaping_action='suspended'
        if was_active:
            self._event('qp_shaping_suspended',now,reason=reason,theta_qp_J=self.theta_qp.tolist())

    def activate_qp(self, now):
        """After this tick's actual guards, initialize entry or limit once.

        Yield->Recover can activate after a same-time guarded non-QP tick.
        Recover->Track and repeated same-tick consumers retain the filter.
        """
        tol=self.config.clock_tolerance_s
        if (not self.initialized or self.mode not in (Mode.TRACK,Mode.RECOVER)
            or self.terminal_latched or self._last_guard is not None
            or self._last_tick is None or abs(self._last_tick-now)>tol):
            raise ValueError('QP shaping activation requires current passed raw guards')
        if self._qp_active and self._shaping_tick is not None and abs(self._shaping_tick-now)<=tol:
            return False
        old=self.theta_qp.copy();entry=not self._qp_active
        self.theta_qp=(self.theta_sw.copy() if entry else advance_shaping(self.theta_qp,self.theta_sw,
            np.array([self.config.gamma_E_J_s,self.config.gamma_H_J_s]),self.config.fast_period_s))
        self._qp_active=True;self._shaping_tick=float(now)
        self._qp_activation=entry;self._shaping_action='activation_init' if entry else 'limiter'
        self._event('shaping_step',now,old_J=old.tolist(),raw_J=self.theta_sw.tolist(),
            bounded_J=self.theta_qp.tolist(),update_kind=self._shaping_action,qp_activation=entry)
        return entry

    def fast_tick(self, now, balances, state_signature, verifier, *, qp_requested=True):
        self._time(now)
        if not isinstance(balances, SettledBalances):
            raise ValueError('timestamped actual SettledBalances required')
        tol = self.config.clock_tolerance_s
        if abs(balances.time-now) > tol:
            raise ValueError('guard requires ACTUAL same-time settled balances')
        if self._last_tick is not None and abs(now-self._last_tick-self.config.fast_period_s) > tol:
            raise ValueError('distinct simulated fast ticks must follow configured period')
        if type(qp_requested) is not bool:raise TypeError('explicit QP activity Boolean required')
        self._last_tick = now
        self._qp_activation=False
        self.deliver_due(now)
        self._event('actual_balance_sample', now, b_E_J=balances.b_E,B_H_J=balances.B_H,
                    numerical_floor_crossing=[balances.b_E<0,balances.B_H<0],
                    positive_human_work_J=balances.positive_human_work_J)
        if self.mode == Mode.HALTED:
            return self._decision(now,self.events[-1]['event_id'])
        if not self.initialized:
            return self._halt(now,'valid_continuation_not_initialized')
        if balances.b_E < -self.config.floor_tolerance_J:
            self.terminal_latched = True
            self.destination = Mode.TERMINAL_YIELD
            self._last_guard = 'controller'
            if self.terminal_latch_time is None:self.terminal_latch_time=now
            return self._halt(now,'actual_controller_floor_crossing')
        if balances.B_H < -self.config.floor_tolerance_J:
            # A failed human-floor sample does not erase the higher-priority
            # simultaneous controller guard. Preserve the first *physical*
            # failure for diagnosis, but make the shutdown latch permanent.
            self._last_guard = 'human'
            if balances.b_E <= self.theta_sw[0]:
                self.terminal_latched = True
                self.destination = Mode.TERMINAL_YIELD
                self._last_guard = 'controller'
                if self.terminal_latch_time is None:self.terminal_latch_time=now
                self._event('controller_guard_terminal_latch',now,both_near=True,
                            theta_sw_J=self.theta_sw.tolist(),
                            actual_balances_J=[balances.b_E,balances.B_H],
                            failed_sample='actual_human_floor_crossing')
            return self._halt(now,'actual_human_floor_crossing')
        # RAW latest paired guards are checked BEFORE shaping/QP and E has priority.
        e_guard = balances.b_E <= self.theta_sw[0]
        h_guard = balances.B_H <= self.theta_sw[1]
        self._last_guard = 'controller' if e_guard else 'human' if h_guard else None
        if e_guard:
            self.terminal_latched = True
            if self.terminal_latch_time is None:self.terminal_latch_time=now
            self.destination = Mode.TERMINAL_YIELD
            if self.mode == Mode.YIELD:
                self.mode = Mode.TERMINAL_YIELD
            elif self.mode in (Mode.TRACK,Mode.RECOVER):
                self.mode = Mode.BRAKE
            self._event('controller_guard_terminal_latch',now,both_near=bool(h_guard),
                        theta_sw_J=self.theta_sw.tolist(),actual_balances_J=[balances.b_E,balances.B_H])
        elif h_guard and self.mode in (Mode.TRACK,Mode.RECOVER):
            self.mode,self.destination=Mode.BRAKE,Mode.YIELD
            self._event('human_guard_brake',now,theta_sw_J=self.theta_sw.tolist())
        if self.mode not in (Mode.TRACK,Mode.RECOVER):
            self.suspend_qp(now,'raw_guard_or_non_QP_mode')
        if self.mode in (Mode.YIELD,Mode.TERMINAL_YIELD):
            if balances.p_H_max_W is None:
                return self._halt(now,'yield_resolved_power_sample_missing')
            if balances.p_H_max_W > self.config.yield_power_tolerance_W:
                return self._halt(now,'yield_positive_human_power')
            return self._dispatch(now,state_signature,verifier,'fixed_yield')
        if self.mode == Mode.BRAKE:
            return self._dispatch(now,state_signature,verifier,self._last_guard or 'brake_continuation')
        if now-self.reserve.sampled_at > self.config.max_reserve_age_s+tol:
            self.mode,self.destination=Mode.BRAKE,Mode.YIELD
            self.suspend_qp(now,'reserve_expired')
            self._event('reserve_expired_brake',now,age_s=now-self.reserve.sampled_at)
            return self._dispatch(now,state_signature,verifier,'reserve_expired')
        proof,failure=self._verify(self.continuation,now,state_signature,verifier)
        if failure:
            return self._halt(now,failure)
        self._last_check=proof
        if not qp_requested:
            self.suspend_qp(now,'owner_suspended_QP')
            event=self._event('guards_pass_QP_suspended',now,continuation_id=self.continuation.identifier)
            return self._decision(now,event,False,dispatch=proof.command_suffix)
        self.activate_qp(now)
        event=self._event('guards_pass_ready_for_qp',now,continuation_id=self.continuation.identifier)
        return self._decision(now,event,True)

    def candidate_fault(self, reason, now, state_signature, verifier):
        if reason not in self.FAULTS:
            raise ValueError('explicit QP failure class required')
        if self.mode not in (Mode.TRACK,Mode.RECOVER):
            raise ValueError('QP is not permitted in the current mode')
        if self._last_tick is None or abs(now-self._last_tick)>self.config.clock_tolerance_s:
            raise ValueError('candidate fault must follow same-time fast guard check')
        self.mode=Mode.BRAKE
        self.suspend_qp(now,'candidate_failure')
        self.destination=Mode.TERMINAL_YIELD if self.terminal_latched else Mode.YIELD
        self._event('candidate_failure',now,reason=reason)
        return self._dispatch(now,state_signature,verifier,reason)

    def finish_brake(self, now, state_signature, entry):
        if self.mode != Mode.BRAKE:
            raise ValueError('Yield handoff requires Brake mode')
        if not isinstance(entry,YieldEntryVerification):
            raise ValueError('explicit fixed-Yield admission verification required')
        bad = (not entry.feasible or not entry.physical_checked or not entry.both_accounts_checked
               or not entry.slew_checked or entry.policy_id!=self.config.fixed_yield_policy_id
               or entry.state_signature!=state_signature
               or abs(entry.checked_at-now)>self.config.clock_tolerance_s
               or entry.max_positive_p_H_W>self.config.yield_power_tolerance_W
               or entry.horizon_s<self.config.fast_period_s)
        if bad:
            return self._halt(now,entry.first_failure or 'fixed_yield_entry_unverified')
        self.mode=Mode.TERMINAL_YIELD if self.terminal_latched else Mode.YIELD
        self.suspend_qp(now,'fixed_Yield_entry')
        if self.strict_yield_entry_time is None:self.strict_yield_entry_time=now
        event=self._event('strict_fixed_yield_entry',now,policy_id=entry.policy_id,
                          tested_horizon_s=entry.horizon_s,max_positive_p_H_W=entry.max_positive_p_H_W,
                          destination=self.destination.value)
        return self._decision(now,event)

    def request_resume(self):
        if self.terminal_latched:
            raise PermissionError('terminal Yield can never resume')
        raise NotImplementedError('recovery/rejoin is a subsequent stage')

    def request_transfer(self):
        if self.terminal_latched:
            raise PermissionError('terminal Yield can never transfer/refill')
        raise NotImplementedError('paid-refill policy is a subsequent stage')
