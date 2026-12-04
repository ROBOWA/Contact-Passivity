"""Condition lists for the normal-force study (see docs/normal_force_tracking_20261204/PRE_REGISTRATION.md).

    python -m kuka_table_sim.nf_grids   # writes configs/normal_force_tracking_20261204/grid_*.json
"""
from __future__ import annotations
import itertools, json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'configs/normal_force_tracking_20261204'

METHODS = {  # label -> condition fields
    'amanhoud': dict(method='amanhoud'),
    'mirror50': dict(method='amanhoud_mirror50'),
    'ours_measured': dict(method='ours', ff_eval='measured'),
    'ours_reference': dict(method='ours', ff_eval='reference'),
}


def cond(label, tag, **kw):
    c = dict(METHODS[label]); c.update(kw); c['tag'] = tag; c['label'] = label
    return c


def ablation():
    out = [cond(m, f'nominal__{m}') for m in METHODS]
    for gm in (0.25, 0.5, 0.75):
        out.append(cond('ours_measured', f'gamma{gm:g}__ours', ff_gamma=gm))
    out.append(cond('ours_measured', 'kdelta253__ours_measured', ctrl_overrides={'penetration_gain_s': 38000. / 150.}))
    out.append(cond('ours_measured', 'freezebeta__ours_measured', freeze_beta=True))
    out.append(cond('ours_measured', 'noise0__ours_measured', noise_sigma_N=0.))
    for m in METHODS:
        out.append(cond(m, f'ctrl1khz__{m}', control_period_ticks=1))
    return out


def evaluation():
    out = []
    for ks, ft, v, mu in itertools.product((26600., 38000., 49400.), (5., 10., 15.), (0.0125, 0.025), (0.15, 0.30)):
        key = f'k{ks/1000:g}_F{ft:g}_v{v*1000:g}_mu{mu:g}'
        for m in METHODS:
            out.append(cond(m, f'{key}__{m}', plant_k_N_m=ks, target_force_N=ft, speed_m_s=v, mu_plant=mu, log_decimate=10))
    return out


def extras():
    out = []
    for sigma in (0.01, 0.05):
        for seed in (3122026, 1, 2):
            for m in METHODS:
                out.append(cond(m, f'noise{sigma:g}_seed{seed}__{m}', noise_sigma_N=sigma, noise_seed=seed, log_decimate=10))
    return out


def compliance():
    out = []
    for peak in (6., 8., 9., 10., 11., 12., 13., 14., 16., 20.):
        ev = [dict(onset=20., rise=.5, hold=1., release=.5, force=[0., 0., peak])]
        for m in METHODS:
            out.append(cond(m, f'lift{peak:g}__{m}', human_events=ev, duration_s=30., steady_window_s=[10., 20.]))
    ev14 = [dict(onset=20., rise=.5, hold=.25, release=.5, force=[0., 0., 14.])]
    push = [dict(onset=20., rise=.3, hold=1., release=.3, force=[1.5 / math.sqrt(2), -1.5 / math.sqrt(2), 0.])]
    for m in METHODS:
        out.append(cond(m, f'lift14_existing__{m}', human_events=ev14, duration_s=30., steady_window_s=[10., 20.]))
        out.append(cond(m, f'push_lateral__{m}', human_events=push, duration_s=30., steady_window_s=[10., 20.]))
    return out


ROBOT = dict(armature=[0.2, 0.2, 0.1, 0.1, 0.05, 0.05, 0.02], frictionloss=[0.3, 0.3, 0.2, 0.2, 0.1, 0.1, 0.05],
             damping=[0.1, 0.1, 0.05, 0.05, 0.02, 0.02, 0.01])


def realistic_grid():
    out = []
    for c in evaluation():
        c = dict(c); c['robot'] = ROBOT; c['control_period_ticks'] = 1; c['tag'] = 'R1k_' + c['tag']
        out.append(c)
    return out


def realistic_extra():
    out = []
    for m in METHODS:
        out.append(cond(m, f'R500_nominal__{m}', robot=ROBOT))
        out.append(cond(m, f'R1k_nominal__{m}', robot=ROBOT, control_period_ticks=1))
        for name, srf in [('offset+0.1mm', dict(offset_m=1e-4)), ('offset-0.1mm', dict(offset_m=-1e-4)),
                          ('wave50um_20mm', dict(wave_amp_m=5e-5, wave_len_m=0.02)),
                          ('wave50um_80mm', dict(wave_amp_m=5e-5, wave_len_m=0.08))]:
            out.append(cond(m, f'R1k_surface_{name}__{m}', robot=ROBOT, control_period_ticks=1, surface=srf))
    return out


def grid_1khz():
    out = []
    for c in evaluation():
        c = dict(c); c['control_period_ticks'] = 1; c['tag'] = 'C1k_' + c['tag']
        out.append(c)
    return out


def teammate():
    """Comparison with the teammate's law (a_n*F_ref, track/compliance 1e7b087): same harness, same conditions."""
    out = []
    ev = lambda F: [dict(onset=20., rise=.5, hold=1., release=.5, force=[0., 0., F])]
    for lab, extra in [('ours_target', dict(method='ours', ff_eval='target')), ('ours_reference', dict(method='ours', ff_eval='reference')),
                       ('ours_measured', dict(method='ours', ff_eval='measured'))]:
        cases = [('nominal', {}), ('khat47500', dict(model_k_N_m=47500.)),
                 ('k26.6_F10_v12.5_mu0.15', dict(plant_k_N_m=26600., log_decimate=10)),
                 ('lift9', dict(human_events=ev(9.), duration_s=30., steady_window_s=[10., 20.])),
                 ('lift10', dict(human_events=ev(10.), duration_s=30., steady_window_s=[10., 20.]))]
        for key, kw in cases:
            if lab != 'ours_target' and key != 'khat47500':
                continue  # already run in the pre-registered grids
            c = dict(extra); c.update(kw); c['tag'] = f'{key}__{lab}'; c['label'] = lab
            out.append(c)
    return out


def posthoc():
    """POST-HOC diagnostic (not pre-registered): the estimator bias bound (6 N) and innovation clip (4 N) were
    left at their 10 N values; at 15 N on the -30% surface the needed bias is -6.4 N. Scale both with target/10."""
    out = []
    for v, mu in itertools.product((0.0125, 0.025), (0.15, 0.30)):
        key = f'k26.6_F15_v{v*1000:g}_mu{mu:g}'
        for grid, extra in [('', {}), ('R1k_', dict(robot=ROBOT, control_period_ticks=1))]:
            out.append(cond('ours_reference', f'{grid}{key}_betascaled__ours_reference', plant_k_N_m=26600., target_force_N=15.,
                            speed_m_s=v, mu_plant=mu, log_decimate=10, ctrl_overrides={'beta_bound_N': 9., 'beta_innovation_N': 6.},
                            **extra))
    return out


def main():
    for name, fn in [('ablation', ablation), ('evaluation', evaluation), ('extras', extras), ('compliance', compliance),
                     ('realistic_grid', realistic_grid), ('realistic_extra', realistic_extra), ('posthoc', posthoc),
                     ('grid_1khz', grid_1khz), ('teammate', teammate)]:
        conds = fn()
        tags = [c['tag'] for c in conds]
        assert len(tags) == len(set(tags)), name
        (OUT / f'grid_{name}.json').write_text(json.dumps(dict(name=name, conditions=conds), indent=1) + '\n')
        print(name, len(conds))


if __name__ == '__main__':
    main()
