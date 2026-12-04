"""Nominal normal laws for the QP study (both built on the frozen C ControlClockDS).

measured  : archived law, paper eq. (2) with phi(delta, delta_dot)     (frozen class, unchanged)
reference : proposed law, phi(delta_c, delta_c_dot) at the commanded state
            (identical to kuka_table_sim.nf_runner.OursDS(ff_eval='reference') at 10 N; see
             research/normal-force-tracking-20261204)
"""
import numpy as np
from frozen_c import clock


class ReferenceFFDS(clock.ControlClockDS):
    """Only the evaluation point of the model feedforward changes; query stays pure."""

    def __init__(self, c):
        super().__init__(c)
        self.delta_c_rate = 0.

    def commit(self, g, applied, *, intervened=False):
        before = self.state['delta_c']
        out = super().commit(g, applied, intervened=intervened)
        self.delta_c_rate = (self.state['delta_c'] - before) / self.h
        return out

    def query(self, g):
        q = super().query(g)
        c, st = self.cfg, self.state
        Lref = c['km_N_m'] * st['delta_c'] + c['cm_Ns_m'] * self.delta_c_rate + st['beta']
        hat_ref = float(np.clip(Lref, 0., c['model_Fmax_N']))
        q['model_ff_measured_law'] = q['model_ff']
        q['Fn_hat_ref'] = hat_ref
        q['model_ff'] = q['a_n'] * hat_ref
        q['Fn_inward'] = c['d_normal_Ns_m'] * (q['v_delta'] - float(g['delta_dot'])) + q['preload_ff'] + q['model_ff']
        return q


def make_ds(law, c):
    if law == 'measured':
        return clock.ControlClockDS(c)
    if law == 'reference':
        return ReferenceFFDS(c)
    raise ValueError(law)
