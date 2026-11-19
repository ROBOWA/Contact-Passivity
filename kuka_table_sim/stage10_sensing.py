"""Opt-in causal sensor-channel experiments; never changes native ledger truth.

The baseline sensor uses ideal simulator subtree acceleration.  This module
adds a deterministic scalar normal-force measurement error at a controller
tick, to that *past, time-aligned* FTSample only.  It is not an estimator or a
robust work bound.  The original sensor sample, MuJoCo data, physical force,
human input, native verifier and settled work remain unmodified.
"""
from dataclasses import replace
import numpy as np


def tick_noise(time_s, sigma_N, seed=0, period_s=.001):
    """Counter-based N(0,sigma²) value; repeatable without future measurements."""
    if not np.isfinite(time_s) or sigma_N < 0 or not np.isfinite(sigma_N):
        raise ValueError('finite time and nonnegative finite noise RMS required')
    if period_s <= 0 or not np.isfinite(period_s):
        raise ValueError('positive finite period required')
    tick=int(round(float(time_s)/period_s))
    if tick < 0: raise ValueError('nonnegative simulation time required')
    return float(np.random.default_rng(np.random.SeedSequence([int(seed),tick])).normal(0.,sigma_N))


def normal_sensor_adapter(controller, time_s, case):
    """Shared planner/committer hook; add normal error exactly once per sample.

    Mutates only this private controller's FTSample.  The original raw sample
    is retained on the controller so repeat calls at the same tick are idempotent.
    ``case.extras`` binds the configuration to the experiment metadata.
    """
    cfg=case.extras.get('normal_sensor_noise',{})
    sigma=float(cfg.get('sigma_N',0.));seed=int(cfg.get('seed',0))
    sample=controller.ft_latest
    if sample is None: raise ValueError('causal injection requires a past FT sample')
    if float(sample.t)>float(time_s)+1e-12:
        raise ValueError('future FT evaluation cannot be consumed causally')
    stamp=(float(time_s),float(sample.t))
    if getattr(controller,'_stage10_noise_stamp',None)==stamp:
        return
    noise=tick_noise(time_s,sigma,seed)
    # corrected = -R raw - mg + ma.  Minus R.T*n*epsilon gives +n*epsilon.
    raw=sample.raw_site.copy()
    injected=replace(sample,raw_site=raw-sample.rot.T@controller.normal*noise)
    controller._stage10_noise_stamp=stamp
    controller._stage10_noise_original=sample
    controller._stage10_noise_N=noise
    controller._stage10_noise_source_time_s=float(sample.t)
    controller.ft_latest=injected


def sensor_scope(sigma_N,seed):
    return dict(kind='causal scalar normal FT-channel injection',sigma_N=float(sigma_N),seed=int(seed),
        sample_distribution='Gaussian iid counter-based by absolute 1ms control tick',
        injection='raw FT sample changed so corrected normal is Fn_est + epsilon',
        source='latest real simulator FT evaluation, normally one native 0.25ms step old',
        true_force_and_ledger_unchanged=True,predictor_human_force_noise=False,
        native_truth_verifier=True,deployable_estimator=False,
        limitation='ideal COM acceleration remains; no f/g/contact-point uncertainty bound, no robust guarantee')
