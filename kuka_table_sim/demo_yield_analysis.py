"""Posthoc same-entry fixed-piY comparison after removing the secondary hand.

This is an isolated deterministic input counterfactual, not a second accepted
main trajectory, an active-budget-benefit ablation, or a backup admission. The
actual recorded interval must match the certificate's complete strict-Yield
physical trace. No actual state, account, controller or source artifact changes.
"""
import json
import numpy as np
import mujoco

from .compliant_yield import replay_fixed_yield,YIELD_POWER_TOLERANCE_W
from .dual_fast_step import model_signature,snapshot_signature
from .dual_ledger import LedgerConfig
from .demo_hands import CompositeHand
from .holding import Simulation
from .oracle_physics import restore_state


def _arrays(trace):
    if hasattr(trace,'keys'):return trace
    if not trace:raise ValueError('actual native rows are required')
    names=['t','human_point','human_force','tau_a']
    names.extend(name for name in ['E_c','B_H'] if name in trace[0])
    power='p_H' if 'p_H' in trace[0] else 'pH'
    return {name:np.asarray([row[name] for row in trace]) for name in [*names,power]}


def compare_yield_without_secondary(sim_template,certificate,entry_cursor,
        program_without_secondary,actual_trace,*,horizon_s=2.5,return_trace=False):
    """Compare actual native positions with the SAME piY/entry minus one input.

    entry_cursor must be the certificate's first actual piY command. Supply
    actual native rows (or NPZ arrays), not sampled video frames. Full timestamp
    and torque/hand/point equality with the covered strict-Yield interval is
    required. Missing or changed actual coverage rejects instead of padding,
    resampling, smoothing, or treating later Recover as Yield.

    The counterfactual uses the actual entry accounts and actuator state. It
    may honestly fail a budget/physical/pH check while remaining a kinematic
    comparison; invalid counterfactual checks are returned, never repaired.
    """
    cert=certificate
    if not cert.feasible or 'Yield' not in cert.phases:
        raise ValueError('accepted certificate with a strict Yield entry required')
    if entry_cursor!=cert.phases.index('Yield'):
        raise ValueError('supply the FIRST piY entry, not an ongoing Yield sample')
    if not np.isfinite(horizon_s) or horizon_s<=0:
        raise ValueError('positive finite comparison horizon required')
    model=sim_template.model;dt=float(model.opt.timestep)
    if program_without_secondary is not None and type(program_without_secondary) is not CompositeHand:
        raise ValueError('structured CompositeHand or None required; no arbitrary counterfactual callback')
    for name in dir(mujoco):
        if name.startswith('get_mjcb_') and getattr(mujoco,name)() is not None:
            raise ValueError('custom native callback is not supported in isolated counterfactual')
    if model_signature(model)!=cert.identity.model_sha256:
        raise ValueError('counterfactual model differs from the actual certificate')
    count=round(horizon_s/dt);interval=sim_template.timing.control_interval
    if abs(count*dt-horizon_s)>1e-10 or count%interval:
        raise ValueError('comparison horizon must contain complete native/fast steps')
    stop=entry_cursor+count//interval
    if stop>len(cert.commands) or any(p!='Yield' for p in cert.phases[entry_cursor:stop]):
        raise ValueError('certificate does not cover requested full fixed-Yield horizon')
    entry=cert.snapshots[entry_cursor]
    data=mujoco.MjData(model);restore_state(model,data,entry.state)
    t0=float(data.time)
    original=cert._common.hand
    body=original.body if original is not None else 'link5'
    local=original.local if original is not None else (0.,.04,.12)
    if program_without_secondary is not None and (program_without_secondary.body!=body or
            not np.array_equal(program_without_secondary.local,local)):
        raise ValueError('same material point/body required for input counterfactual')
    removed=[]
    if type(original) is CompositeHand:
        encode=lambda episode:json.dumps(episode,sort_keys=True,separators=(',',':'),allow_nan=False)
        original_episodes=original.to_dict()['episodes']
        retained=[] if program_without_secondary is None else program_without_secondary.to_dict()['episodes']
        remaining={encode(episode):episode for episode in original_episodes}
        for episode in retained:
            if encode(episode) not in remaining:
                raise ValueError('counterfactual may remove secondary input only, not change/add other episodes')
            remaining.pop(encode(episode))
        removed=list(remaining.values())
        if len(removed)>1 or any(episode['start']<t0-1e-10 for episode in removed):
            raise ValueError('remove at most one secondary episode beginning at/after strict Yield entry')
    elif original is not None:
        raise ValueError('actual source must use a structured CompositeHand program or None')
    elif program_without_secondary is not None and program_without_secondary.episodes:
        raise ValueError('counterfactual cannot add episodes to an inactive actual program')
    arrays=_arrays(actual_trace);times=np.asarray(arrays['t'])
    mask=(times>=t0-1e-10)&(times<t0+horizon_s-1e-10)
    indices=np.flatnonzero(mask)
    expected=slice(entry_cursor*interval,stop*interval)
    if len(indices)!=count or not np.array_equal(times[indices],cert.trace['t'][expected]):
        raise ValueError('complete exact native actual Yield timestamp coverage required')
    for name in ['human_point','human_force','tau_a']:
        if not np.array_equal(np.asarray(arrays[name])[indices],cert.trace[name][expected]):
            raise ValueError('actual recorded interval left the covered fixed-Yield physical route: '+name)
    power_name='p_H' if 'p_H' in arrays else 'pH'
    actual_power=np.asarray(arrays[power_name])[indices]
    if not np.array_equal(actual_power,cert.trace['pH'][expected]):
        raise ValueError('actual outgoing human power differs from covered Yield trace')

    # Construct only an isolated physical entry. The shared accepted helper
    # performs actual native fixed-piY dynamics; it never edits the actual sim.
    source=Simulation.__new__(Simulation)
    source.model,source.data,source.timing,source.arm=model,data,sim_template.timing,sim_template.arm
    source.q_home=sim_template.q_home.copy()
    source.data.qfrc_actuator[:]=entry.previous
    source.n_steps=round(t0/dt);source.n_control_updates=source.n_steps//interval
    if source.n_steps%interval or abs(source.n_steps*dt-t0)>1e-8:
        raise ValueError('saved entry is not on declared fast/native time grid')
    ledger=LedgerConfig(entry.E_c,entry.E_min,entry.B_H,entry.E_cap,entry.H_cap,entry.controller_accounting,entry.gravity_reference_z)
    _,counter,summary=replay_fixed_yield(source,ledger,hand=program_without_secondary,
        horizon_s=horizon_s,rates=cert._common.config.limits.slew_Nm_s,
        config=cert._common.yield_config)
    if not np.array_equal(counter['t'],times[indices]):
        raise ValueError('counterfactual native clock differs from actual coverage')
    actual_points=np.asarray(arrays['human_point'])[indices]
    counter_points=counter['human_point']
    if not np.array_equal(actual_points[0],counter_points[0]):
        raise ValueError('counterfactual material point entry does not exactly match actual')
    actual_displacement=np.linalg.norm(actual_points-actual_points[0],axis=1)
    counter_displacement=np.linalg.norm(counter_points-counter_points[0],axis=1)
    extra=np.linalg.norm(actual_points-counter_points,axis=1)
    tolerance=min(YIELD_POWER_TOLERANCE_W,cert._common.config.yield_pH_tolerance_W)
    valid=all(summary['checks'].values()) and summary['max_positive_p_H_W']<=tolerance
    metrics=dict(verified=True,actual_strict_yield_coverage_verified=True,
        scope='same-entry fixed-piY input/deflection counterfactual; not active-budget benefit or backup admission',
        horizon_s=float(horizon_s),native_samples=int(count),native_step_s=dt,
        entry_time_s=t0,entry_snapshot_sha256=snapshot_signature(entry),
        removed_secondary_episode_count=len(removed),
        actual_deflection_peak_m=float(actual_displacement.max()),
        without_secondary_deflection_peak_m=float(counter_displacement.max()),
        actual_minus_without_secondary_peak_m=float(extra.max()),
        actual_minus_without_secondary_final_sample_m=float(extra[-1]),
        displacement_sampling='raw native pre-integration material points; no filtering/interpolation',
        actual_max_positive_p_H_W=float(max(0.,actual_power.max())),
        actual_positive_human_work_J=float(np.maximum(actual_power,0).sum()*dt),
        counterfactual_valid_within_tested_limits=bool(valid),
        counterfactual_max_positive_p_H_W=summary['max_positive_p_H_W'],
        counterfactual_positive_human_work_J=summary['positive_human_work_J'],
        counterfactual_minimum_E_c_J=summary['E_c_min_J'],
        counterfactual_minimum_B_H_J=summary['B_H_min_J'],
        counterfactual_checks=summary['checks'],actual_state_modified=False)
    if 'E_c' in arrays and 'B_H' in arrays:
        metrics.update(actual_minimum_E_c_J=float(min(entry.E_c,np.asarray(arrays['E_c'])[indices].min())),
                       actual_minimum_B_H_J=float(min(entry.B_H,np.asarray(arrays['B_H'])[indices].min())))
    return (metrics,counter) if return_trace else metrics
