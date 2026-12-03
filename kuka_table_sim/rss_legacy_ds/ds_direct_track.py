"""Opt-in geometric DS in contact and free space; no recovery trajectory.

Only current encoders/FT and the existing causal FF history select this field.
The initial admission blend is retained; it is never restarted after Yield.
"""
import numpy as np
from .force_control import APPROACH,SLIDE,smootherstep


def enabled(c,t):
    p=getattr(c,'ds_parameters',{})
    return bool(p.get('direct_Track_restart',False) and t>=p['admission_time_s']+p['handoff_s']-1e-12)


def configure(c):
    if c.phase!=SLIDE or c.normal_traj is not None:
        raise ValueError('direct DS starts at the original established-wipe admission')
    c.ds_parameters.update(direct_Track_restart=True,recontact_calibration=False,
        acquisition_speed_m_s=.004,acquisition_creep_m_s=.0015,
        acquisition_gap_scale_m=.002,acquisition_damping_Ns_m=500.,
        engagement_low_N=.2,engagement_full_N=2.,
        acquisition_normal_limit_N=10.,contact_entry_N=6.,contact_exit_N=5.,
        contact_entry_samples=20,contact_exit_samples=10)
    c.ds_contact_state=dict(high_samples=20,low_samples=0,stable=True)
    c.ds_direct_events=[]
    c.ds_normal_phase='contact';c.ds_normal_weight=1.
    c.ds_gap_m=0.;c.ds_acquisition_speed_m_s=0.


def update_contact(c,t,fn,z,vz):
    p=c.ds_parameters;s=c.ds_contact_state;old=c.phase
    s['high_samples']=s['high_samples']+1 if fn>p['contact_entry_N'] else 0
    s['low_samples']=s['low_samples']+1 if fn<p['contact_exit_N'] else 0
    if s['low_samples']>=p['contact_exit_samples']:s['stable']=False
    if s['high_samples']>=p['contact_entry_samples']:s['stable']=True
    c.contact_model_stable=bool(s['stable']);c.contact_resuming=False
    c.phase=SLIDE if s['stable'] else APPROACH
    c.ds_normal_phase='contact' if s['stable'] else 'acquire'
    if c.normal_traj is not None:raise ValueError('direct DS cannot use a legacy normal trajectory')
    if c.phase!=old:
        c.ds_direct_events.append(dict(time_s=float(t),old=old,new=c.phase,Fn_N=float(fn),
            source='causal compensated tool FT hysteresis; no clock/schedule reference'))


def diagnostic_reference(c,t):
    # Position-dependent diagnostic, not a time-indexed position anchor. The
    # final translational wrench is exclusively the DS branch below.
    x=np.asarray(c.ds_current_position);P=np.eye(3)-np.outer(c.normal,c.normal)
    e=P@(x-np.asarray(c.ds_parameters['center_m']))
    angle=float(np.arctan2(e[1],e[0]));previous=float(c.circle_phase)
    c.circle_phase=previous+float(np.arctan2(np.sin(angle-previous),np.cos(angle-previous)))
    c.circle_phase_rate=0.;c.circle_phase_accel=0.;c.circle_velocity=np.zeros(3)
    return P@(x-c.x_ref),np.zeros(3),np.zeros(3)


def normal_request(c,delta,delta_dot,fn):
    from .ds_equal_translation import validate
    validate(c)
    if not np.isfinite([delta,delta_dot,fn]).all():raise ValueError('finite DS normal measurements required')
    p=c.ds_parameters;gap=max(0.,-float(delta))
    speed=p['acquisition_creep_m_s']+(p['acquisition_speed_m_s']-p['acquisition_creep_m_s'])*np.tanh((gap/p['acquisition_gap_scale_m'])**2)
    acquire=float(np.clip(p['acquisition_damping_Ns_m']*(speed-delta_dot),
        -p['acquisition_normal_limit_N'],p['acquisition_normal_limit_N']))
    contact=p['target_force_N']+p['K_delta_N_m']*(p['delta_ref_m']-delta)-p['B_normal_Ns_m']*delta_dot
    weight=float(smootherstep(np.clip((fn-p['engagement_low_N'])/(p['engagement_full_N']-p['engagement_low_N']),0.,1.)))
    c.ds_normal_weight=weight;c.ds_gap_m=gap;c.ds_acquisition_speed_m_s=float(speed)
    return (1-weight)*acquire+weight*contact


def wrench(c,data,legacy,velocity,orientation):
    from .ds_nominal import circle_field
    from .ds_feedforward import extra_force
    p=c.ds_parameters;n=c.normal;P=np.eye(3)-np.outer(n,n);x=data.site_xpos[c.tcp].copy();v=np.asarray(velocity)
    field,radial,tangent,rho=circle_field(x,p['center_m'],n,p['radius_m'],p['speed_m_s'],p['radial_gain_s'])
    D=p['d_tangent_Ns_m']*np.outer(tangent,tangent)+p['d_radial_Ns_m']*np.outer(radial,radial)
    delta=float(c.z_surface-x@n);rate=-float(n@v)
    un=normal_request(c,delta,rate,float(c.f_n))
    request=P@D@(field-P@v)-n*un
    extra=np.zeros(3)
    if hasattr(c,'nominal_ff_config'):
        extra,c.nominal_ff_last=extra_force(c.nominal_ff_config,c.nominal_ff_state,
            time_s=float(data.time),normal=n,field=field,slip=P@v,
            penetration_m=delta,penetration_rate_m_s=rate,measured_force_N=float(c.f_n),
            target_force_N=p['target_force_N'],stable_contact=c.contact_model_stable,
            active=True,radial_error_m=rho-p['radius_m'])
        if c.nominal_ff_config['mode']!='off':request=request+extra
        c.nominal_ff_last.update(force_N=extra.copy(),normal_request_N=un,DS_blend=1.)
    if hasattr(c,'normal_adaptation_state'):
        from .ds_normal_adaptation import extra_force as normal_extra
        request=request+normal_extra(c,time_s=float(data.time),normal=n,
                                    measured_force_N=float(c.f_n),penetration_m=delta)
    result=np.asarray(legacy).copy();result[:3]=request
    if orientation is not None:result[3:]=orientation
    c.ds_active=True;c.ds_weight=1.;c.ds_field_m_s=field.copy();c.ds_wrench_N=request.copy()
    c.ds_radius_m=rho;c.ds_delta_m=delta;c.ds_delta_dot_m_s=rate;c.ds_un_N=float(un)
    return result
