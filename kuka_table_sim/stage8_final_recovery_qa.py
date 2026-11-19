"""Saved-data/reference-only QA for the final C8 mass-damping recovery.

No MuJoCo model/data is created, no dynamics/integration or physical replay is
run, and no existing artifact is modified. Curve evaluation uses the accepted
pure Cartesian-quintic/circle/force reference formulas on logged boundary jets.
"""
import argparse,json,hashlib
from pathlib import Path
import numpy as np


def audit(run,out):
    from .circular_reference import CircleConfig
    from .recover_reference import CircleRecoveryReference,C2ForceRamp,circle_state
    from .trajectories import poly_eval
    run,out=Path(run),Path(out)
    if out.exists():raise FileExistsError(out)
    plan=json.loads((run/'recovery_plan_0.json').read_text());cfg=json.loads((run/'config.json').read_text())
    rows=plan['rows'];ticks=json.loads((run/'ticks.json').read_text());events=json.loads((run/'events.json').read_text())
    ci=next(i for i,r in enumerate(rows) if r['status']=='Connector')
    created=float(plan['recovery_start_s']);t0=float(rows[ci]['t_s']);duration=plan['reference_config']['connector_duration_s']
    # Each detail row contains post-fast-step actual/reference measurements.
    # The preceding row's post-state is therefore exactly this entry's pre-state.
    prior=rows[ci-1];entry=tuple(np.asarray(prior[k],float) for k in ('actual_x','actual_v','actual_a'))
    circle=CircleConfig(**cfg['circle']);origin=np.asarray(cfg['reference_origin_m'],float).copy();origin[2]=entry[0][2]
    phase0=float(rows[ci]['phase']);omega=2*np.pi/circle.period_s;phase1=phase0+omega*duration
    ref=CircleRecoveryReference(origin,circle,t0,duration,*entry,phase1,phase_start=phase0)
    end=t0+duration
    # First target is logged at the first post-step state. Infer the measured
    # start target from the specified zero-rate/acceleration quintic, then check
    # every logged force sample. This is identified as an inference, not new FT.
    force_duration=float(plan['reference_config']['force_ramp_s']);amplitude=circle.force_amplitude_N
    steady=next(r for r in rows if r['status']=='Track')
    steady_t=float(steady['t_s'])+.001
    base=float(steady['force_target_N'])-amplitude*np.sin(ref.sample(steady_t).phase)
    zero=C2ForceRamp(ref,base,amplitude,force_duration,0.)
    one=C2ForceRamp(ref,base,amplitude,force_duration,1.)
    firstpost=t0+.001
    start_force=(float(rows[ci]['force_target_N'])-zero.sample(firstpost)[0])/(one.sample(firstpost)[0]-zero.sample(firstpost)[0])
    force=C2ForceRamp(ref,base,amplitude,force_duration,start_force)
    def jet(t):
        s=ref.sample(t)
        return dict(time_s=t,position_m=s.position.tolist(),velocity_m_s=s.velocity.tolist(),acceleration_m_s2=s.acceleration.tolist(),
            phase_rad=s.phase,phase_rate_rad_s=s.phase_rate,phase_acceleration_rad_s2=s.phase_accel,
            force_reference_N=float(force.sample(t)[0]),force_reference_slope_N_s=float(force.sample(t)[1]),
            force_reference_curvature_N_s2=float(force.sample(t)[2]))
    logged_errors=[];force_errors=[]
    for row in rows[ci:]:
        t=float(row['t_s'])+.001;s=ref.sample(t)
        if row.get('reference_x') is not None:
            logged_errors.append([np.max(abs(s.position-np.asarray(row['reference_x']))),
                np.max(abs(s.velocity-np.asarray(row['reference_v']))),
                np.max(abs(s.acceleration-np.asarray(row['reference_a'])))])
        force_errors.append(abs(force.sample(t)[0]-float(row['force_target_N'])))
    start=ref.sample(t0);endpoint=ref.sample(end);poly_end=ref.cartesian.sample(end)
    expected_end=circle_state(origin,circle,phase1,omega,0.)
    start_error=[float(np.max(abs(value-exact))) for value,exact in zip((start.position,start.velocity,start.acceleration),entry)]
    endpoint_error=[float(np.max(abs(value-exact))) for value,exact in zip(poly_end,expected_end)]
    force_poly_end=np.asarray(poly_eval(force.coefficients,force.duration));force_nom_end=np.asarray(force.nominal(end))
    phase_poly_end=np.asarray(poly_eval(ref.phase_coefficients,ref.duration))
    phase_join_error=phase_poly_end-np.array([phase1,omega,0.])
    handoff=next(e for e in events if e['kind']=='verified_recover_handoff_track')
    handoff_t=float(handoff['time']);hi=next(i for i,r in enumerate(ticks) if abs(r['t_s']-handoff_t)<1e-8)
    ready=next(i for i,r in enumerate(rows) if r.get('handoff_window_ready'))
    first=ready
    while first>0 and rows[first-1].get('handoff_sample_pass'):first-=1
    start_good=float(rows[first]['t_s'])+.001;ready_t=float(rows[ready]['t_s'])+.001
    at_handoff=min(range(len(rows)),key=lambda j:abs(float(rows[j]['t_s'])+.001-handoff_t))
    # Record actual continuous samples through actual handoff. Full controller
    # native accelerations are logged evaluations, not asserted C2 at contact.
    passed=[r for r in rows[first:at_handoff+1]]
    errs=np.asarray([r['handoff_errors'] for r in passed]);tol=plan['handoff_tolerances']
    tolerances=np.array([tol[k] for k in ('position_m','velocity_m_s','acceleration_m_s2','force_N')])
    prehandoff=rows[at_handoff];prevhandoff=rows[at_handoff-1]
    actual_force_slope=(float(prehandoff['actual_force_N'])-float(prevhandoff['actual_force_N']))/(float(prehandoff['t_s'])-float(prevhandoff['t_s']))
    # Native saved-path identity is checked directly; no simulator is invoked.
    with np.load(run/'recovery_planned_0.npz') as z:planned={k:z[k].copy() for k in ('t','q','qvel','tau_a')}
    with np.load(run/'physical_log.npz') as z:actual={k:z[k].copy() for k in ('t','q','qvel','tau_a','task_force')}
    begin=int(np.argmin(abs(actual['t']-planned['t'][0])));finish=begin+len(planned['t'])
    parity={k:bool(actual[k][begin:finish].dtype==value.dtype and actual[k][begin:finish].tobytes()==value.tobytes()) for k,value in planned.items()}
    # Every four native substeps share one actual command. Inspect actual fast
    # torque differences over the recovery interval including both boundaries.
    fast_t=actual['t'][::4];fast_tau=actual['tau_a'][::4]
    mask=(fast_t>=planned['t'][0]-1e-9)&(fast_t<=handoff_t+.1+1e-9)
    indices=np.flatnonzero(mask);delta=np.diff(fast_tau[np.r_[indices[0]-1,indices]],axis=0)
    slew=np.max(abs(delta)/.001,axis=0);limits=np.array([300.,300.,250.,250.,200.,150.,150.])
    jumps=[]
    for name,time in (('Recover activation',created),('Connector activation',t0),('Analytic circle/force join',end),('Supervisor Track handoff',handoff_t)):
        j=int(np.argmin(abs(fast_t-time)))
        jumps.append(dict(boundary=name,reference_time_s=time,actual_fast_sample_s=float(fast_t[j]),
            torque_change_Nm=(fast_tau[j]-fast_tau[j-1]).tolist(),
            maximum_change_Nm=float(abs(fast_tau[j]-fast_tau[j-1]).max()),
            within_original_slew=bool(np.all(abs(fast_tau[j]-fast_tau[j-1])<=limits*.001+1e-7))))
    precontact_index=int(np.argmin(abs(actual['t']-(t0-.00025))))
    reference_boundaries=dict(entry=jet(t0),circle_and_force_join=jet(end),actual_supervisor_handoff=jet(handoff_t))
    # Circle-chain rule independently checked using Cartesian second differences;
    # this is an analytical calculation, not dynamics or a new experiment.
    step=1e-4;phi=phase1;x,v,a=circle_state(origin,circle,phi,omega,0.)
    xp=circle_state(origin,circle,phi+omega*step,omega,0.)[0];xm=circle_state(origin,circle,phi-omega*step,omega,0.)[0]
    chain=dict(step_s=step,velocity_error_max_m_s=float(np.max(abs((xp-xm)/(2*step)-v))),
        acceleration_error_max_m_s2=float(np.max(abs((xp-2*x+xm)/(step*step)-a))),
        nominal_tangential_speed_m_s=float(np.linalg.norm(v)),centripetal_acceleration_m_s2=float(np.linalg.norm(a)))
    checks=dict(entry_cartesian_jet_matched=max(start_error)<1e-12,endpoint_cartesian_jet_matches_nonzero_circle_curvature=max(endpoint_error)<1e-11,
        phase_value_rate_acceleration_matches=bool(np.max(abs(phase_join_error))<1e-12),
        complete_logged_reference_matches=bool(np.max(logged_errors)<1e-8),force_target_all_samples_match=max(force_errors)<1e-8,
        force_join_value_rate_acceleration_matches=bool(np.max(abs(force_poly_end-force_nom_end))<1e-12),
        continuous_capture_100ms=ready_t-start_good>=.1-1e-8,actual_capture_errors_inside_tolerance=bool(np.all(errs<=tolerances)),
        planned_native_path_equals_applied=all(parity.values()),actual_slew_within_existing_limits=bool(np.all(slew<=limits+1e-4)),
        handoff_does_not_reset_qp_activation=not bool(ticks[hi].get('qp_activation')),
        handoff_limiter_retained=ticks[hi].get('shaping_update')=='limiter')
    def real_roots_in_interval(coeff,T):
        coeff=np.trim_zeros(np.asarray(coeff,float),'b')
        roots=[] if len(coeff)<=1 else np.polynomial.polynomial.polyroots(coeff)
        return [float(z.real) for z in roots if abs(z.imag)<1e-7 and 0.<z.real<T]
    def norm_bound(coefficients,order,T):
        # Polynomial Cartesian derivative; norm² extrema are roots of its
        # derivative. This evaluates prescribed curves, never physical dynamics.
        parts=[np.polynomial.polynomial.polyder(c,m=order) for c in coefficients]
        squared=np.array([0.])
        for c in parts:squared=np.polynomial.polynomial.polyadd(squared,np.polynomial.polynomial.polymul(c,c))
        ts=[0.,T]+real_roots_in_interval(np.polynomial.polynomial.polyder(squared),T)
        values=[float(np.sqrt(max(0.,np.polynomial.polynomial.polyval(t,squared)))) for t in ts]
        j=int(np.argmax(values));return dict(maximum=values[j],at_elapsed_s=ts[j])
    def scalar_bounds(coeff,order,T):
        derivative=np.polynomial.polynomial.polyder(coeff,m=order)
        ts=[0.,T]+real_roots_in_interval(np.polynomial.polynomial.polyder(derivative),T)
        values=[float(np.polynomial.polynomial.polyval(t,derivative)) for t in ts]
        return dict(minimum=min(values),maximum=max(values),maximum_absolute=max(abs(x) for x in values))
    prescribed_bounds=dict(connector_velocity_norm_m_s=norm_bound(ref.cartesian.coefficients,1,duration),
        connector_acceleration_norm_m_s2=norm_bound(ref.cartesian.coefficients,2,duration),
        active_force_target_N=scalar_bounds(force.coefficients,0,force.duration),
        active_force_rate_N_s=scalar_bounds(force.coefficients,1,force.duration),
        active_force_acceleration_N_s2=scalar_bounds(force.coefficients,2,force.duration),
        method='closed polynomial interval endpoints and numerically evaluated real stationary roots; prescribed reference only, not physical trajectory bounds')
    result=dict(schema='saved-final-recovery-reference-qa-v1',run=str(run),passed=all(checks.values()),checks=checks,
        reference=dict(circle=cfg['circle'],reference_config=plan['reference_config'],normal_approach_started_s=created,
            connector_entry_s=t0,analytic_circle_and_force_join_s=end,first_logged_steady_reference_mode_s=float(steady['t_s']),
            actual_supervisor_Track_handoff_s=handoff_t,boundaries=reference_boundaries,
            entry_cartesian_jet_error_max=start_error,endpoint_cartesian_jet_error_max=endpoint_error,
            logged_reference_error_max_m_m_s_m_s2=np.max(logged_errors,axis=0).tolist(),
            logged_force_target_error_max_N=max(force_errors),force_start_target_inferred_N=start_force,
            force_start_inference='from first logged post-step force target and accepted zero-start-rate/acceleration quintic; independently compared to prior native force',
            prior_native_contact_force_N=float(actual['task_force'][precontact_index,2]),
            force_join_error_value_rate_acceleration=(force_poly_end-force_nom_end).tolist(),
            phase_join_error_value_rate_acceleration=phase_join_error.tolist(),chain_rule=chain,prescribed_polynomial_bounds=prescribed_bounds),
        capture=dict(first_continuously_good_poststate_s=start_good,first_100ms_ready_poststate_s=ready_t,
            ready_interval_s=ready_t-start_good,actual_handoff_s=handoff_t,observed_good_interval_to_handoff_s=handoff_t-start_good,
            samples_to_handoff=len(passed),tolerances=tol,error_max_m_m_s_m_s2_N=errs.max(axis=0).tolist(),
            actual_handoff_errors=prehandoff['handoff_errors'],actual_handoff_force_N=prehandoff['actual_force_N'],
            force_reference_at_handoff_N=jet(handoff_t)['force_reference_N'],force_reference_slope_at_handoff_N_s=jet(handoff_t)['force_reference_slope_N_s'],
            actual_logged_force_backward_difference_N_s=actual_force_slope,
            actual_force_difference_scope='raw 1 ms backward difference of logged original-model force evaluations; not a smooth-force or continuous-time claim'),
        actual_native_parity=dict(samples=len(planned['t']),byte_identity=parity),
        applied_torque=dict(maximum_slew_Nm_s=slew.tolist(),original_limits_Nm_s=limits.tolist(),boundary_jumps=jumps),
        clock_alignment='detail-row actual/reference/force measurements are at t_s+1 ms; phase and mode stamps refer to the pre-step fast tick',
        physical_limitations='C2 applies to the measured-jet connector and active force ramp into their circular endpoints. Contact activation initializes from actual state/measured force; no global reference smoothness across an inactive-to-contact branch is asserted. Native transitions and measured qacc/force need not be smooth; physical evidence is sampled original-model checks, not continuous invariance.',
        execution_scope='read saved JSON/NPZ plus pure quintic/circle/force algebra; no model/data, simulation, dynamics replay, controller change or rebuild')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',required=True);p.add_argument('--out',required=True);a=p.parse_args(argv);r=audit(a.run,a.out)
    print(json.dumps(dict(passed=r['passed'],checks=r['checks'],connector=r['reference']['connector_entry_s'],join=r['reference']['analytic_circle_and_force_join_s'],handoff=r['capture']['actual_handoff_s'],capture=r['capture']['ready_interval_s'],max_errors=r['capture']['error_max_m_m_s_m_s2_N'],native_identity=r['actual_native_parity'])))
if __name__=='__main__':main()
