"""Opt-in Stage13 A native-force diagnostics and conservative credit eligibility.

No eligible task-dissipation provider is supplied by Stage13. Its booked credit
remains exactly zero. These caps must never turn raw signed task power into a
credit. A native interval with ANY start/end Fn > 15 N has zero cap throughout.
"""
import numpy as np


def contact_credit_cap(fn, fn_end, *, eligible_W=0., stable=False,
                       model_valid=False, first_contact=False, searching=False):
    fn, end = np.asarray(fn, float), np.asarray(fn_end, float)
    eligible = np.broadcast_to(np.asarray(eligible_W, float), fn.shape)
    if fn.shape != end.shape or not fn.size or not np.all(np.isfinite(np.r_[fn.ravel(),end.ravel(),eligible.ravel()])):
        raise ValueError('complete finite native start/end force and eligible credit required')
    if np.any(eligible < 0): raise ValueError('certified eligible credit must be nonnegative')
    zero = (not stable or not model_valid or first_contact or searching or
            np.any(fn <= 0) or np.any(end <= 0) or np.any(fn > 15) or np.any(end > 15))
    # Weak contact fades between 0.5 and 5 N; high side is full at 13, zero at 15.
    low = np.clip((np.minimum(fn,end)-.5)/4.5,0.,1.)
    high = np.clip((15.-np.maximum(fn,end))/2.,0.,1.)
    cap = np.zeros_like(fn) if zero else low*high
    return cap, cap*eligible


def native_force_diagnostics(fn, fn_end):
    fn, end = np.asarray(fn,float), np.asarray(fn_end,float)
    _, credit = contact_credit_cap(fn,end)  # no integrated eligible provider
    return dict(native_Fn_margin_N=15.-fn, native_Fn_end_N=end,
        native_Fn_end_margin_N=15.-end,
        native_interval_over_15=np.full(fn.shape,bool(np.any(fn>15) or np.any(end>15))),
        contact_eligible_credit_W=np.zeros_like(fn),contact_booked_credit_W=credit)


def attach_native_diagnostics(rows, trace):
    """Attach bound endpoint predictions after actual per-substep parity checks.

    Fn_end is a verified native endpoint evaluation under the held command,
    not a claim that the next control interval executes the same torque.
    """
    diagnostics=native_force_diagnostics(trace['Fn'],trace['Fn_end'])
    for i,row in enumerate(rows):
        if row['task_force'][2] != trace['Fn'][i]: raise ValueError('actual/native Fn mismatch')
        for key,value in diagnostics.items():
            row[key] = value[i]
        if row['c_T'] != 0 or row['c_R'] != 0: raise ValueError('Stage13 has no certified credit provider')
