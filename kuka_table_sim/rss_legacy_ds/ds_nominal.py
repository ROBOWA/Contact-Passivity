"""Opt-in flat-table adaptation of MEAM6230 src/ds.py, no online modulation.

Only the nominal Track translational wrench changes. Existing approach/search,
orientation/compensation, actuators, QP and native continuation stay authoritative.
"""
from copy import deepcopy

import numpy as np


def circle_field(position, center, normal, radius, speed, radial_gain=6.):
    n=np.asarray(normal,float);P=np.eye(3)-np.outer(n,n)
    e=P@(np.asarray(position)-np.asarray(center));rho=float(np.linalg.norm(e))
    radial=e/rho if rho>1e-4 else np.array([1.,0.,0.])
    tangent=np.cross(n,radial)
    # Exact constant omega*R tangent, as in the executed reference source.
    field=(-radial_gain*(rho-radius)*radial+speed*tangent if rho>1e-4
           else speed*radial)
    return field,radial,tangent,rho


def nominal_wrench(controller,data,legacy,velocity,orientation_wrench=None):
    c=controller;p=c.ds_parameters;n=c.normal
    from .ds_direct_track import enabled,wrench
    if enabled(c,float(data.time)):return wrench(c,data,legacy,velocity,orientation_wrench)
    # Reacquisition deliberately uses A's existing measured-force ramp and
    # SEARCH blending. Autonomous constant-force Track starts only after it.
    contact_time=getattr(c,'t_contact',None)
    ramp=getattr(getattr(c,'cfg',None),'force_ramp_time',0.)
    ramp_complete=(contact_time is None or float(data.time)>=contact_time+ramp-1e-12)
    active=(c.phase=='slide' and getattr(c,'recovery_status','Track')=='Track'
            and not getattr(c,'contact_resuming',False) and ramp_complete)
    c.ds_active=bool(active)
    if not active:
        if hasattr(c, 'nominal_ff_config'):
            from .ds_feedforward import extra_force
            x=data.site_xpos[c.tcp]
            _,c.nominal_ff_last=extra_force(c.nominal_ff_config,c.nominal_ff_state,
                time_s=float(data.time),normal=n,field=np.zeros(3),slip=velocity,
                penetration_m=float(c.z_surface-x@n),penetration_rate_m_s=-float(n@velocity),
                measured_force_N=float(c.f_n),target_force_N=p['target_force_N'],
                stable_contact=False,active=False,radial_error_m=0.)
        return legacy
    x=data.site_xpos[c.tcp].copy();v=np.asarray(velocity)
    field,radial,tangent,rho=circle_field(x,p['center_m'],n,p['radius_m'],
        p['speed_m_s'],p['radial_gain_s'])
    # Preserve the existing reference governor on deliberate contact suspension.
    phase_scale=float(getattr(getattr(c,'contact_clock',None),'alpha',1.))
    field*=phase_scale
    P=np.eye(3)-np.outer(n,n)
    D=p['d_tangent_Ns_m']*np.outer(tangent,tangent)+p['d_radial_Ns_m']*np.outer(radial,radial)
    u_parallel=P@D@(field-P@v)
    delta=float(c.z_surface-x@n);delta_dot=-float(n@v)
    if p.get('recontact_calibration',False) and contact_time is not None:
        epoch=float(contact_time)
        previous=p.get('recontact_last_contact_time_s',p['recontact_initial_contact_time_s'])
        if previous is None or epoch>previous:
            # A has completed its measured-force ramp and is still authoritative
            # at this switch. Match its complete normal request once per contact,
            # without using measured-force error or the diagnostic bias observer.
            u_A=-float(n@np.asarray(legacy)[:3])
            K=p['K_delta_N_m'];B=p['B_normal_Ns_m'];target=p['target_force_N']
            if K<=0 or not np.isfinite([epoch,float(data.time),delta,delta_dot,u_A,K,B,target]).all():
                raise ValueError('finite recontact equilibrium data and positive K_delta required')
            reference=delta+(u_A-target+B*delta_dot)/K
            if not np.isfinite(reference):
                raise ValueError('finite recontact equilibrium reference required')
            record=dict(contact_time_s=epoch,calibrated_at_s=float(data.time),
                recovery_created_at_s=getattr(c,'recovery_created_at',None),
                position_m=x.tolist(),velocity_m_s=v.tolist(),delta_m=delta,
                delta_dot_m_s=delta_dot,legacy_normal_request_N=u_A,
                delta_ref_before_m=p['delta_ref_m'],delta_ref_after_m=reference,
                matched_ds_normal_request_N=target+K*(reference-delta)-B*delta_dot,
                blend_epoch_before_s=p['admission_time_s'],blend_epoch_s=float(data.time),
                handoff_s=p['handoff_s'])
            # A private/shallow controller query must not alter another owner's
            # shared dictionary or calibration history. Recover's existing deep
            # copy also carries these plain serializable epochs and records.
            p=deepcopy(p)
            p['delta_ref_m']=reference;p['admission_time_s']=float(data.time)
            p['recontact_last_contact_time_s']=epoch
            p.setdefault('recontact_calibrations',[]).append(record)
            c.ds_parameters=p
    un=p['target_force_N']+p['K_delta_N_m']*(p['delta_ref_m']-delta)-p['B_normal_Ns_m']*delta_dot
    requested=u_parallel-n*un
    extra=np.zeros(3)
    if hasattr(c, 'nominal_ff_config'):
        from .ds_feedforward import extra_force
        extra,c.nominal_ff_last=extra_force(c.nominal_ff_config,c.nominal_ff_state,
            time_s=float(data.time),normal=n,field=field,slip=P@v,
            penetration_m=delta,penetration_rate_m_s=delta_dot,
            measured_force_N=float(c.f_n),target_force_N=p['target_force_N'],
            stable_contact=bool(getattr(c,'contact_model_stable',True)),active=active,
            radial_error_m=rho-p['radius_m'])
        # OFF is an exact arithmetic no-op. The original damping frame,
        # field, normal wrench and rotational/null torques are untouched.
        if c.nominal_ff_config['mode']!='off':requested=requested+extra
    u=np.clip((float(data.time)-p['admission_time_s'])/p['handoff_s'],0.,1.)
    weight=float(u**3*(10.-15.*u+6.*u*u))
    W=np.asarray(legacy).copy();W[:3]=(1.-weight)*W[:3]+weight*requested
    if hasattr(c,'nominal_ff_last'):
        c.nominal_ff_last['force_N']=weight*extra
        c.nominal_ff_last['normal_request_N']=un
        c.nominal_ff_last['DS_blend']=weight
    if orientation_wrench is not None:
        W[3:]=(1.-weight)*W[3:]+weight*np.asarray(orientation_wrench)
    c.ds_field_m_s=field.copy();c.ds_wrench_N=requested.copy();c.ds_weight=weight
    c.ds_radius_m=rho;c.ds_delta_m=delta;c.ds_delta_dot_m_s=delta_dot;c.ds_un_N=un
    return W


def configure(controller,data,*,d_tangent=1800.,d_radial=500.,K_delta=1000.,B_normal=40.,handoff_s=.3,
              recontact_calibration=False):
    """Fixed admission calibration, optionally matching A at later recontacts."""
    # An integration snapshot restores q/v/solver state, NOT MuJoCo's Cartesian
    # caches. Reconstruct geometry on private FK data without touching physical
    # state, actuator channels or the native warmstart of the admitted plant.
    import mujoco
    if isinstance(data,mujoco.MjData):
        fresh=mujoco.MjData(controller.model);fresh.qpos[:]=data.qpos;fresh.time=data.time
        mujoco.mj_kinematics(controller.model,fresh);mujoco.mj_comPos(controller.model,fresh)
        data=fresh
    n=controller.normal;x=data.site_xpos[controller.tcp].copy()
    delta=float(controller.z_surface-x@n)
    if delta<=0:raise ValueError('DS admission needs the original captured positive penetration')
    e1=np.array([np.cos(controller.circle.orientation_rad),np.sin(controller.circle.orientation_rad),0.])
    center=controller.x_ref-controller.circle.radius_m*e1
    controller.ds_parameters=dict(center_m=center.tolist(),normal=n.tolist(),radius_m=float(controller.circle.radius_m),
        speed_m_s=float(2*np.pi*controller.circle.radius_m/controller.circle.period_s),radial_gain_s=6.,
        d_tangent_Ns_m=float(d_tangent),d_radial_Ns_m=float(d_radial),K_delta_N_m=float(K_delta),
        B_normal_Ns_m=float(B_normal),target_force_N=10.,delta_ref_m=delta,
        admission_time_s=float(data.time),handoff_s=float(handoff_s),observer_feedback=False,
        source='MEAM_6230_Final_Example/src/ds.py PolishingDS.compute; planar geometric field and directional damping')
    if recontact_calibration:
        contact_time=getattr(controller,'t_contact',None)
        controller.ds_parameters.update(recontact_calibration=True,
            recontact_initial_contact_time_s=None if contact_time is None else float(contact_time))
    controller.ds_active=False
    return controller.ds_parameters
