"""Standalone revised RSS I-A(1-3) nominal DS. SI, outward world normal.

No tank, QP, Brake or plant-truth input. query() is pure; commit() consumes one
completed START-phase wrist-FT/geometry packet. mu is diagnostic, never FF input.
"""
from __future__ import annotations
import copy
import math
import numpy as np


def S(x):
    z=float(np.clip(x,0.,1.))
    return z*z*z*(10.+z*(-15.+6.*z))


def toward(x,target,up,down,dt):
    return float(x+np.clip(target-x,-down*dt,up*dt))


class RevisedDS:
    def __init__(self,cfg,*,freeze_beta=False):
        self.cfg=copy.deepcopy(cfg);self.h=cfg['native_dt_s'];self.n=np.array([0.,0.,1.])
        self.freeze_beta=freeze_beta
        self.state=dict(tick=0,beta=0.,mu=.15,delta_c=2./cfg['km_N_m'],contact=False,
            entry=0,exit=0,confirmed_tick=None,ramp_age=0.,rho=0.,blend_start=0.,
            blend_goal=0.,blend_age=0.,blend_duration=cfg['handover_slow_s'],switches=0)

    def reference(self):
        st=self.state
        return 2.+8.*S(st['ramp_age']/self.cfg['force_ramp_s']) if st['contact'] else 2.

    def query(self,g):
        c,st,n=self.cfg,self.state,self.n
        x=np.asarray(g['x']);v=np.asarray(g['v']);delta=float(g['delta']);dd=float(g['delta_dot'])
        radial=x[:2]-np.array(c['centre_xy_m']);r=float(np.linalg.norm(radial))
        if not np.isfinite(r) or r<c['radial_domain_min_m']:raise ValueError('undefined radial direction')
        er=np.r_[radial/r,0.];et=np.cross(n,er)
        wipe=c['speed_m_s']*et-c['radial_gain_s']*(r-c['radius_m'])*er
        wn=float(np.linalg.norm(wipe));ell=wipe/wn if wn>0 else np.zeros(3)
        psi=math.sin(math.pi/2*(1-math.tanh(max(-delta,0.)/c['approach_La_m'])))
        vd_raw=c['penetration_gain_s']*(st['delta_c']-delta)
        vd=float(np.clip(vd_raw,-c['normal_speed_out_m_s'],c['normal_speed_in_m_s']))
        L=c['km_N_m']*max(delta,0.)+c['cm_Ns_m']*dd+st['beta']
        hat=float(np.clip(L,0.,c['model_Fmax_N']))
        an=st['rho']*S(max(delta,0.)/c['blend_depth_m'])
        # Strictly zero in air, independent of lingering detector/rho memory.
        model_ff=an*hat
        preload=(1-an)*psi*2.
        inward=c['d_normal_Ns_m']*(vd-dd)+preload+model_ff
        measured=np.asarray(g['measured_force']);fn=float(n@measured);vt=v-n*(n@v);speed=float(np.linalg.norm(vt))
        chi=S(float(ell@vt)/speed) if speed>0 and wn>0 else 0.
        gates=np.array([S(max(delta,0.)/c['blend_depth_m']),S((fn-5.)/3.),
            1-S((fn-13.)/2.),S(speed/.002),1-S((speed-.04)/.04),
            1-S((abs(r-c['radius_m'])-.005)/.020)])
        aT=st['rho']*float(np.prod(gates))
        resistance=max(-float(ell@(measured-n*fn)),0.)
        ff=.5*aT*chi*resistance*ell
        parallel=c['d_tangent_Ns_m']*(psi*wipe-vt)+ff
        Fref=self.reference()
        raw_star=(Fref-st['beta'])/c['km_N_m'] if st['contact'] else 2./c['km_N_m']
        star=float(np.clip(raw_star,0.,c['max_target_depth_m']))
        return dict(Fref=Fref,delta_star=star,target_depth_limited=star!=raw_star,
            delta_c=st['delta_c'],v_delta=vd,normal_speed_limited=vd!=vd_raw,
            L=L,Fn_hat=hat,model_prediction_limited=hat!=L,Fn_inward=inward,
            model_ff=model_ff,preload_ff=preload,a_n=an,a_T=aT,chi=chi,gates=gates,
            Fff=ff,Fparallel=parallel,v_wipe=wipe,v_geo=psi*wipe-vd*n,
            psi=psi,beta=st['beta'],mu=st['mu'],rho=st['rho'],contact=st['contact'],
            radial_error=r-c['radius_m'],tangent_speed=float(et@vt),
            task_error=float(np.linalg.norm(vt-wipe)),resistance=resistance)

    def commit(self,g,applied,*,intervened=False):
        st,c=self.state,self.cfg
        if g['tick']!=st['tick']:raise ValueError('duplicate/skipped commit')
        force=np.asarray(g['measured_force']);valid=bool(g['valid'] and np.isfinite(force).all())
        fn=float(force@self.n) if valid else None;delta=g['delta'];dd=g['delta_dot']
        was=st['contact']
        entry=valid and delta>0 and fn>=c['contact_enter_N']
        absent=valid and (delta < -c['separation_tolerance_m'] or fn<c['contact_exit_N'])
        st['entry']=st['entry']+1 if entry else 0
        st['exit']=st['exit']+1 if absent else 0
        if not was and st['entry']>=round(c['contact_entry_s']/self.h):st['contact']=True
        if was and st['exit']>=round(c['contact_exit_s']/self.h):st['contact']=False
        if st['contact']!=was:
            st['switches']+=1;st['ramp_age']=0.
            st['confirmed_tick']=g['tick']+1 if st['contact'] else None
            st['blend_start']=st['rho'];st['blend_goal']=float(st['contact']);st['blend_age']=0.
            st['blend_duration']=(c['handover_fast_s'] if abs(applied['Fn_hat']-2.*applied['psi'])<=c['handover_force_difference_N'] else c['handover_slow_s'])
        elif st['contact']:st['ramp_age']=min(c['force_ramp_s'],st['ramp_age']+self.h)
        st['blend_age']+=self.h
        st['rho']=st['blend_start']+(st['blend_goal']-st['blend_start'])*S(st['blend_age']/st['blend_duration'])
        raw_beta=bool(valid and st['contact'] and delta>0 and fn>=c['beta_min_force_N'])
        residual=None if not valid else fn-(c['km_N_m']*max(delta,0.)+c['cm_Ns_m']*dd+st['beta'])
        beta_update=raw_beta and not self.freeze_beta
        if beta_update:
            innovation=float(np.clip(residual,-c['beta_innovation_N'],c['beta_innovation_N']))
            inc=-math.expm1(-self.h/c['beta_tau_s'])*innovation
            st['beta']=float(np.clip(st['beta']+inc,-c['beta_bound_N'],c['beta_bound_N']))
        slip=np.asarray(g['slip']);slip=slip-self.n*(self.n@slip);speed=float(np.linalg.norm(slip))
        raw_mu=bool(valid and st['contact'] and delta>0 and fn>=5. and .003<=speed<=.08)
        obs=None
        if raw_mu:
            obs=-float((force-self.n*fn)@slip)/(fn*speed)
            raw_mu=bool(np.isfinite(obs) and obs>=0.)
        if raw_mu:
            target=float(np.clip(obs,.02,1.2));inc=-math.expm1(-self.h/.12)*(target-st['mu'])
            st['mu']=float(np.clip(st['mu']+np.clip(inc,-4.*self.h,4.*self.h),.02,1.2))
        # Target uses newly available estimate/reference; affects only NEXT native interval.
        Fref=self.reference();star=(Fref-st['beta'])/c['km_N_m'] if st['contact'] else 2./c['km_N_m']
        star=float(np.clip(star,0.,c['max_target_depth_m']))
        st['delta_c']=toward(st['delta_c'],star,c['depth_rate_in_m_s'],c['depth_rate_out_m_s'],self.h)
        st['tick']+=1
        return dict(u_beta=beta_update,u_mu=raw_mu,raw_beta=raw_beta,mu_obs=obs,
            beta_post=st['beta'],mu_post=st['mu'],residual=residual,
            beta_reason='updated' if beta_update else 'frozen' if self.freeze_beta and raw_beta else 'invalid_or_unloaded',
            mu_reason='updated' if raw_mu else 'invalid_or_unloaded_or_slip',
            contact_post=st['contact'],transition=st['contact']!=was,intervened=intervened)
