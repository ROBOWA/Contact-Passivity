"""Opt-in equal BASE translation feedback; contact gates/clips stay explicit.

The 10 N contact injection, delta model, force estimator and bounded adaptation
remain in newtons. Only their velocity-equivalent normalization changes to d.
Orientation/nullspace and physical table damping are separate, unchanged laws.
"""
import math

GAIN_KEYS=('d_tangent_Ns_m','d_radial_Ns_m','B_normal_Ns_m','acquisition_damping_Ns_m')


def configure(controller,gain_Ns_m):
    d=float(gain_Ns_m)
    if not math.isfinite(d) or d<=0:raise ValueError('positive finite shared translation gain required')
    p=controller.ds_parameters
    if not p.get('direct_Track_restart'):raise ValueError('equal translation requires the direct DS path')
    controller.ds_parameters=dict(p,**{key:d for key in GAIN_KEYS},equal_translation_gain_Ns_m=d)
    validate(controller)


def validate(controller):
    p=controller.ds_parameters
    if 'equal_translation_gain_Ns_m' not in p:return
    d=p['equal_translation_gain_Ns_m']
    if not math.isfinite(d) or d<=0 or any(p[k]!=d for k in GAIN_KEYS):
        raise ValueError('all active base translation gains must equal the declared shared d')
