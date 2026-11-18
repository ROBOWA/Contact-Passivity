"""Bounded, transactional duration choice inside the existing quintic family.

The primitive CommonBrakeRollout and its legacy 80 ms default are unchanged.
A candidate is accepted only after its ENTIRE original-plant pending/Brake/
fixed-piY trajectory passes existing hard checks. Both reserves come from that
one selected trajectory. A preview with a different future force program is
not a final certificate; owners must verify that complete program separately.
"""
from dataclasses import dataclass,replace
from time import perf_counter
import math

from .common_brake import BrakeConfig,CommonBrakeRollout


FAMILY_ID='joint-quintic-duration-candidates-v1'


def brake_candidate_configs(config,durations_s=None,*,fast_period_s=.001):
    """Preserve declared order and every coefficient/limit except duration.

At most eight independently evaluated candidates bound the offline search.
No duration is inferred from a failed account trajectory or floor clipping.
"""
    if not isinstance(config,BrakeConfig):raise TypeError('BrakeConfig required')
    if not math.isfinite(fast_period_s) or fast_period_s<=0:
        raise ValueError('positive finite fast period required')
    values=(config.brake_duration_s,) if durations_s is None else tuple(durations_s)
    if not values or len(values)>8:raise ValueError('one to eight declared Brake durations required')
    if any(isinstance(t,bool) or not math.isfinite(t) or t<=0 for t in values):
        raise ValueError('positive finite Brake durations required')
    if len(set(values))!=len(values):raise ValueError('Brake candidate durations must be unique')
    if any(abs(t/fast_period_s-round(t/fast_period_s))>1e-8 for t in values):
        raise ValueError('Brake candidate durations must align with fast steps')
    return tuple(replace(config,brake_duration_s=float(t)) for t in values)


@dataclass(frozen=True)
class BrakeCandidateSearch:
    feasible: bool
    common: object | None
    result: object | None
    selected_duration_s: float | None
    trials: tuple
    seconds: float

    @property
    def first_failure(self):
        if self.feasible:return None
        return dict(kind='brake_candidate_search_exhausted',family_id=FAMILY_ID,
            reason='no declared duration has a verified full common continuation',
            trials=list(self.trials))


def select_common_brake(sim,augmented,*,hand=None,config=BrakeConfig(),durations_s=None):
    """Return one fully verified common policy or no dispatchable result.

Each native replay owns model/data and leaves the supplied physical snapshot,
controller, banks, queues and actual force program untouched. This helper does
not advance a supervisor, transfer funds or commit a command. Existing pending
commands in augmented are propagated for EVERY trial before its quintic starts.
"""
    started=perf_counter();trials=[]
    configs=brake_candidate_configs(config,durations_s,
                                    fast_period_s=sim.timing.control_period)
    for index,candidate_config in enumerate(configs):
        common=CommonBrakeRollout(sim,hand=hand,config=candidate_config)
        result=common.plan(augmented)
        trials.append(dict(index=index,brake_duration_s=candidate_config.brake_duration_s,
            feasible=result.feasible,first_failure=result.first_failure,
            full_horizon_completed=bool(result.metadata.get('full_horizon_completed',False)),
            paired_reserves_J=result.reserves_J.tolist(),
            handoff_joint_speed_max_rad_s=result.metadata.get('handoff_joint_speed_max_rad_s'),
            yield_entry_time_s=result.metadata.get('yield_entry_time_s'),
            minimum_balances_J=result.metadata.get('minimum_balances_J'),
            max_positive_p_H_Yield_W=result.metadata.get('max_positive_p_H_Yield_W'),
            positive_human_work_Yield_J=result.metadata.get('positive_human_work_Yield_J'),
            seconds=result.seconds))
        if result.feasible:
            result.metadata.update(brake_candidate_family=FAMILY_ID,
                selected_brake_duration_s=candidate_config.brake_duration_s,
                brake_candidate_trials=list(trials),
                candidate_scope='same known input, same quintic law and fixed piY; one paired full original-model trajectory')
            return BrakeCandidateSearch(True,common,result,candidate_config.brake_duration_s,
                                        tuple(trials),perf_counter()-started)
    return BrakeCandidateSearch(False,None,None,None,tuple(trials),perf_counter()-started)
