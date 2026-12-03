"""Opt-in upstream tangent assistance from causal, completed measurements.

This module neither settles accounts nor chooses a QP/fallback. Plain dict
state is owned by the controller and follows its exact route identity. Gamma
uses actual SETTLED H endpoints, including legitimate paid transfers, not port
work. Interaction evidence is a tool-FT-subtracted inverse-dynamics residual;
no injected human force, hand schedule or contact-solver wrench is an input.
Force-free moving-link evidence is a release heuristic, not an HRI estimator.
"""
from copy import deepcopy
import math

import numpy as np


def smooth_rise(value, lo, hi):
    u = float(np.clip((value-lo)/(hi-lo), 0., 1.))
    return u*u*u*(10.+u*(-15.+6.*u))


def parameters(mode='off', *, k_hat_N_m, b_hat_Ns_m=40., mu=.15, fraction=.5,
               sensor_trusted=True):
    """mu is a declared local sliding-drag prior, not live MuJoCo truth.

    The quiet archived compensated tool FT gives about 0.163 tangent/normal;
    the fixed 0.15 prior and 0.5 fraction are restricted to the local slip/load
    support below.  This is a nominal model, never a dissipation lower bound.
    """
    if mode not in ('off', 'fixed', 'estimated', 'gated'):
        raise ValueError('unknown DS feedforward arm')
    if not all(math.isfinite(float(x)) for x in (k_hat_N_m,b_hat_Ns_m,mu,fraction)):
        raise ValueError('finite contact/FF parameters required')
    if min(k_hat_N_m,b_hat_Ns_m,mu,fraction)<0 or fraction>1 or k_hat_N_m==0:
        raise ValueError('positive stiffness, nonnegative mu and fraction in [0,1] required')
    return dict(mode=mode,k_hat_N_m=float(k_hat_N_m),b_hat_Ns_m=float(b_hat_Ns_m),
        mu=float(mu),fraction=float(fraction),sensor_trusted=bool(sensor_trusted),
        beta_tau_s=.15,beta_limit_N=2.,residual_clip_N=2.,load_cap_N=15.,
        field_full_m_s=.002,slip_full_m_s=.002,slip_fade_m_s=.04,slip_zero_m_s=.08,
        penetration_full_m=.0001,force_zero_N=5.,force_full_N=8.,
        high_full_N=13.,high_zero_N=15.,
        spatial_full_m=.005,spatial_zero_m=.025,
        history_period_s=.01,window_s=.15,drain_on_W=.001,drain_off_W=.0002,
        gamma_decay_per_s=4.,gamma_restore_per_s=.5,
        human_on_N=.1,human_off_N=.05,release_dwell_s=.2,
        release_motion_m=.001,release_speed_m_s=.002,
        proxy_tau_s=.01,proxy_force_limit_N=20.,proxy_unexplained_limit_Nm=.05,
        gamma_max_step_s=.001,
        algorithm='settled-H-endpoints-IDproxy-spatial-Track-v2')


def initial_state(time_s):
    return dict(last_completed_s=float(time_s),beta_N=0.,gamma_H=1.,
        history=[],last_bin_s=float(time_s),last_H_J=None,last_paid_J=None,
        last_gamma_s=float(time_s),account_epoch=0,history_resets=0,
        history_reset_reason='startup',history_elapsed_s=0.,window_H_start_J=0.,
        net_drain_W=0.,draining=False,human_latched=False,
        release_quiet_s=0.,release_motion_m=0.,release_witness=False,
        H_before_J=0.,H_after_J=0.,observations=0,beta_updates=0,
        last_force_N=0.,last_point_speed_m_s=0.,proxy_force_N=[0.,0.,0.],
        interaction_proxy_valid=False,dispatch_phase='unbound',dispatch_time_s=-1.,
        dispatch_track_allowed=False)


def attach(controller, mode='off', *, human_body='link6',
           human_local=(.052502078891799,.07008914343255171,.005654805746720813),**kwargs):
    """Supported contact-load sensor is the rigid tool's compensated FT.

    Human load below that FT would contaminate it.  Reject that configuration
    rather than subtracting privileged applied-force truth from the sensor.
    """
    body=int(controller.model.body(human_body).id)
    ft=int(controller.model.body('ft_sensor').id)
    b=body
    while b:
        if b==ft:
            raise ValueError('human port inside supported FT subtree is not a trusted table-load channel')
        b=int(controller.model.body_parentid[b])
    b=int(controller.model.body('table').id)
    while b:
        if controller.model.body_dofnum[b] or controller.model.body_mocapid[b]>=0:
            raise ValueError('DS FF supports the declared static table only')
        b=int(controller.model.body_parentid[b])
    pars=controller.ds_parameters
    cfg=parameters(mode,k_hat_N_m=.9*pars['target_force_N']/pars['delta_ref_m'],**kwargs)
    controller.nominal_ff_config=cfg
    controller.nominal_ff_proxy_geometry=dict(body=human_body,local=list(human_local))
    controller.nominal_ff_state=initial_state(pars['admission_time_s'])
    controller.nominal_ff_last=dict(computed_at_s=-1.,force_N=np.zeros(3),
        tau_nominal_raw_Nm=np.zeros(7),tau_nominal_returned_Nm=np.zeros(7))
    return deepcopy(cfg)


def _reset_window(state,t,H,paid,reason):
    state.update(history=[[float(t),float(H)]],last_bin_s=float(t),last_H_J=float(H),
        last_paid_J=float(paid),net_drain_W=0.,draining=False,history_elapsed_s=0.,
        history_resets=state['history_resets']+1,history_reset_reason=reason,
        release_quiet_s=0.,release_motion_m=0.,release_witness=False)


def _balance_sample(cfg,state,t,H,paid,*,allow_physical_drop=False,epoch=None):
    """H is the book balance, never H corrected by port work or cap spill."""
    t,H,paid=float(t),float(H),float(paid)
    if not np.isfinite([t,H,paid]).all():raise ValueError('finite settled H packet required')
    epoch=state['account_epoch'] if epoch is None else epoch
    if epoch!=state['account_epoch']:
        state['account_epoch']=epoch;_reset_window(state,t,H,paid,'explicit_account_epoch')
    elif state['last_H_J'] is None:
        _reset_window(state,t,H,paid,'startup')
    elif not allow_physical_drop:
        delta_paid=paid-state['last_paid_J']
        if delta_paid < -1e-12 or abs(H-state['last_H_J']-delta_paid)>1e-10:
            _reset_window(state,t,H,paid,'unexplained_balance_discontinuity')
    hist=state['history']
    # A transfer at the same physical timestamp replaces that endpoint with
    # its actual post-payment book value. It is INCLUDED, not subtracted out.
    if abs(t-hist[-1][0])<1e-10:hist[-1][1]=H
    elif t-state['last_bin_s']>=cfg['history_period_s']-1e-10:
        hist.append([t,H]);state['last_bin_s']=t
    while len(hist)>1 and hist[1][0]<=t-cfg['window_s']+1e-10:hist.pop(0)
    elapsed=t-hist[0][0]
    state.update(last_H_J=H,last_paid_J=paid,history_elapsed_s=elapsed,
        window_H_start_J=hist[0][1],net_drain_W=(hist[0][1]-H)/elapsed if elapsed>1e-12 else 0.)


def set_dispatch_context(controller, *, time_s, H_settled_J, paid_total_J,
                         dispatch_phase, account_epoch=None):
    """Standard pre-QP and actual-dispatch entry, on the OWNED controller.

    Track permission is supplied by the supervisor's planned/executed route,
    not inferred from the nominal contact FSM. A Recover controller may be in
    internal SLIDE while its actual dispatch is still Recover.
    """
    if not hasattr(controller,'nominal_ff_state'):return
    cfg,s=controller.nominal_ff_config,controller.nominal_ff_state;t=float(time_s)
    if s['last_completed_s']>t+1e-9:raise ValueError('future completed FF history')
    if t<s['last_gamma_s']-1e-9:raise ValueError('gamma clock cannot run backwards')
    if t-s['last_completed_s']>1e-9:
        _reset_window(s,t,H_settled_J,paid_total_J,'physical_time_discontinuity')
    _balance_sample(cfg,s,t,H_settled_J,paid_total_J,epoch=account_epoch)
    dt=min(t-s['last_gamma_s'],cfg['gamma_max_step_s'])
    rate=s['net_drain_W'];draining=s['draining']
    if s['history_elapsed_s']<cfg['window_s']-1e-9:draining=False
    elif rate>=cfg['drain_on_W']:draining=True
    elif rate<=cfg['drain_off_W']:draining=False
    gamma=s['gamma_H']
    if cfg['mode']=='gated':
        if draining:gamma=max(0.,gamma-cfg['gamma_decay_per_s']*dt)
        elif s['release_witness'] and not s['human_latched'] and rate<=cfg['drain_off_W']:
            gamma=min(1.,gamma+cfg['gamma_restore_per_s']*dt)
    else:gamma=1.
    s.update(gamma_H=gamma,draining=draining,last_gamma_s=t,dispatch_time_s=t,
             dispatch_phase=str(dispatch_phase),dispatch_track_allowed=str(dispatch_phase)=='Track')


def observe_completed(cfg, state, *, time_s, dt_s, H_before_J, H_after_J,
                      paid_total_J, interaction_force_proxy_N, point_velocity_m_s,
                      proxy_valid, normal_force_N,penetration_m,
                      penetration_rate_m_s, stable_contact,account_epoch=None):
    """Completed book samples and independent sensor-equivalent proxy only.

    No p_H argument exists: port signed work remains in the separate existing
    ledger/log. Gamma is selected at the next dispatch boundary AFTER any paid
    transaction, with a fully matching settled-H endpoint.
    """
    t,dt=float(time_s),float(dt_s)
    if not math.isfinite(t+dt) or dt<=0:raise ValueError('finite native sample required')
    if t<state['last_completed_s']-1e-9:raise ValueError('future FF history')
    if t-state['last_completed_s']>1e-9:
        _reset_window(state,t,H_before_J,paid_total_J,'physical_time_discontinuity')
    _balance_sample(cfg,state,t,H_before_J,paid_total_J,epoch=account_epoch)
    _balance_sample(cfg,state,t+dt,H_after_J,paid_total_J,allow_physical_drop=True)
    raw=np.asarray(interaction_force_proxy_N,float)
    if raw.shape!=(3,) or not np.isfinite(raw).all():proxy_valid=False;raw=np.zeros(3)
    alpha=-math.expm1(-dt/cfg['proxy_tau_s'])
    filtered=np.asarray(state['proxy_force_N'])+alpha*(raw-np.asarray(state['proxy_force_N']))
    force=float(np.linalg.norm(filtered));speed=float(np.linalg.norm(np.asarray(point_velocity_m_s)[:2]))
    if not math.isfinite(speed):proxy_valid=False;speed=0.
    raw_force=float(np.linalg.norm(raw))
    if max(raw_force,force)>=cfg['human_on_N'] or not proxy_valid:state['human_latched']=True
    quiet=(proxy_valid and max(raw_force,force)<=cfg['human_off_N'] and state['net_drain_W']<=cfg['drain_off_W']
           and speed>=cfg['release_speed_m_s'])
    if quiet:
        state['release_quiet_s']+=dt
        state['release_motion_m']+=speed*dt
    else:
        state['release_quiet_s']=0.;state['release_motion_m']=0.
    released=(state['release_quiet_s']>=cfg['release_dwell_s']-1e-10
              and state['release_motion_m']>=cfg['release_motion_m'])
    if released:state['human_latched']=False
    # Freeze residual learning throughout sensed human interaction and its
    # uncertain release. This does not adapt k, inject a human-force correction,
    # or read the contact solver. The supported-subtree check is also mandatory.
    beta=state['beta_N'];beta_gate=False
    if (cfg['sensor_trusted'] and proxy_valid and stable_contact and not state['human_latched']
            and force<=cfg['human_off_N'] and penetration_m>0 and normal_force_N>5.
            and all(math.isfinite(float(x)) for x in
                    (penetration_m,penetration_rate_m_s,normal_force_N))):
        prediction=cfg['k_hat_N_m']*penetration_m+cfg['b_hat_Ns_m']*penetration_rate_m_s+beta
        innovation=float(np.clip(normal_force_N-prediction,-cfg['residual_clip_N'],cfg['residual_clip_N']))
        beta=float(np.clip(beta-math.expm1(-dt/cfg['beta_tau_s'])*innovation,
                           -cfg['beta_limit_N'],cfg['beta_limit_N']))
        beta_gate=True
    state.update(last_completed_s=t+dt,beta_N=beta,release_witness=released,
        H_before_J=float(H_before_J),H_after_J=float(H_after_J),
        observations=state['observations']+1,beta_updates=state['beta_updates']+int(beta_gate),
        last_force_N=force,last_point_speed_m_s=speed,proxy_force_N=filtered.tolist(),
        interaction_proxy_valid=bool(proxy_valid))
    return beta_gate


def interaction_residual(model,data,*,mass,bias,velocity,tool_force_world,
                         normal,tip_radius,penetration_m,body,local,config):
    """Sensor-equivalent planar residual at a DECLARED possible hand site.

    M*qddot+bias-tau_motor-tau_viscous-J_tool_hat.T*F_tool_FT.
    q/qdot/qddot and motor torque are ideal encoder/acceleration/current signals
    here. F_tool_FT is the independent compensated tool sensor. No external
    injected-force or contact-solver field is read. The half-penetration contact
    point is a flat-plane/spherical-tool geometric model, not solver truth.
    Missing moment/model errors remain a residual and can invalidate support.
    """
    import mujoco
    n=np.asarray(normal,float);v=np.asarray(velocity,float)
    tcp=model.site('tcp').id;tip_body=int(model.site_bodyid[tcp])
    point=data.site_xpos[tcp]-n*(tip_radius-.5*max(float(penetration_m),0.))
    jt=np.zeros((3,model.nv));mujoco.mj_jac(model,data,jt,None,point,tip_body)
    bid=int(model.body(body).id)
    hand_point=data.xpos[bid]+data.xmat[bid].reshape(3,3)@np.asarray(local,float)
    jh=np.zeros((3,model.nv));mujoco.mj_jac(model,data,jh,None,hand_point,bid)
    residual=(np.asarray(mass)@data.qacc+np.asarray(bias)-data.qfrc_actuator
              +model.dof_damping*v-jt.T@np.asarray(tool_force_world))
    A=jh[:2].T;gram=A.T@A
    eigen=np.linalg.eigvalsh(gram)
    estimate=np.linalg.solve(gram+1e-10*np.eye(2),A.T@residual)
    unexplained=float(np.linalg.norm(residual-A@estimate))
    magnitude=float(np.linalg.norm(estimate))
    valid=bool(np.isfinite(np.r_[estimate,residual,unexplained,eigen]).all()
        and eigen[0]>1e-8 and unexplained<=config['proxy_unexplained_limit_Nm']
        and magnitude<=config['proxy_force_limit_N'])
    bounded=estimate*min(1.,config['proxy_force_limit_N']/max(magnitude,1e-12))
    return np.r_[bounded,0.],jh@v,dict(valid=valid,unexplained_Nm=unexplained,
        joint_residual_Nm=residual.copy(),raw_planar_force_N=np.r_[estimate,0.],
        condition_number=float(eigen[-1]/max(eigen[0],1e-30)))


def extra_force(cfg,state,*,time_s,normal,field,slip,penetration_m,
                penetration_rate_m_s,measured_force_N,target_force_N,
                stable_contact,active,radial_error_m):
    """One tangent nominal contribution; pure read of completed causal state."""
    if state['last_completed_s']>float(time_s)+1e-9:
        raise ValueError('future human-account/estimator state cannot select nominal FF')
    n=np.asarray(normal,float);P=np.eye(3)-np.outer(n,n)
    f=P@np.asarray(field,float);v=P@np.asarray(slip,float)
    nf,nv=float(np.linalg.norm(f)),float(np.linalg.norm(v))
    estimated=cfg['k_hat_N_m']*max(float(penetration_m),0.)+cfg['b_hat_Ns_m']*float(penetration_rate_m_s)+state['beta_N']
    finite=bool(np.isfinite(np.r_[f,v,penetration_m,penetration_rate_m_s,measured_force_N,estimated]).all())
    estimated=float(np.clip(estimated,0.,cfg['load_cap_N'])) if finite else 0.
    load=float(target_force_N) if cfg['mode']=='fixed' else estimated
    direction=f/nf if finite and nf>1e-12 else np.zeros(3)
    alignment=(smooth_rise(float(direction@(v/nv)),0.,1.) if finite and nv>1e-12 else 0.)
    support=0.
    spatial=1.-smooth_rise(abs(radial_error_m),cfg['spatial_full_m'],cfg['spatial_zero_m'])
    permission=(state['dispatch_track_allowed'] and abs(state['dispatch_time_s']-time_s)<1e-9)
    if (finite and stable_contact and active and cfg['sensor_trusted'] and permission
            and state['interaction_proxy_valid']):
        support=(smooth_rise(penetration_m,0.,cfg['penetration_full_m'])*
            smooth_rise(measured_force_N,cfg['force_zero_N'],cfg['force_full_N'])*
            (1.-smooth_rise(measured_force_N,cfg['high_full_N'],cfg['high_zero_N']))*
            smooth_rise(nf,0.,cfg['field_full_m_s'])*smooth_rise(nv,0.,cfg['slip_full_m_s'])*
            (1.-smooth_rise(nv,cfg['slip_fade_m_s'],cfg['slip_zero_m_s'])))*spatial
    mu=(state['mu_estimator']['mu_hat'] if cfg.get('mu_online',False) else cfg['mu'])
    if cfg.get('mu_online',False) and state['mu_estimator']['last_completed_s']>time_s+1e-9:
        raise ValueError('future sliding estimator cannot select nominal FF')
    base=cfg['fraction']*mu*max(0.,load)*support*alignment
    gamma=state['gamma_H'] if cfg['mode']=='gated' else 1.
    force=np.zeros(3) if cfg['mode']=='off' else direction*(gamma*base)
    info=dict(estimated_load_N=estimated,used_load_N=load,beta_N=state['beta_N'],
        gamma_H=gamma,support=support,alignment=alignment,
        spatial_weight=spatial,radial_error_m=float(radial_error_m),track_permission=permission,
        friction_model_N=mu*max(0.,load),ungated_extra_N=base,
        field_m_s=f.copy(),slip_m_s=v.copy(),force_N=force.copy(),
        computed_at_s=float(time_s),last_completed_s=state['last_completed_s'])
    if 'mu_estimator' in state:
        info.update(mu_used=mu,force_input_N=float(measured_force_N),
                    proxy_valid_used=bool(state['interaction_proxy_valid']))
    return force,info
