"""Normal-force study controller: archived mode is bit-identical, proposed mode uses the commanded depth."""
import copy, json, unittest
import numpy as np
from kuka_table_sim import nf_runner as R
from kuka_table_sim.sphere_wiping import SphereRevisedDS
from kuka_table_sim.revised_normal_ds import S


def base_cfg(**kw):
    c = json.loads(R.BASE_CONFIG.read_text())
    c.update(target_force_N=10., control_dt_s=0.002); c.update(kw)
    return c


def geometry(delta=2.6e-4, delta_dot=1e-4, fn=9.6):
    return dict(x=np.array([.63, 0., .159]), v=np.array([0., .0125, -.0001]), point=np.array([.63, 0., .15]),
                normal=np.array([0., 0., 1.]), P=np.diag([1., 1., 0.]), meridian=np.array([1., 0., 0.]),
                azimuth=np.array([0., 1., 0.]), delta=delta, delta_dot=delta_dot, lift_scale=1.,
                slip=np.array([0., .0125, -.0001]), measured_force=np.array([0., -1.2, fn]), tick=0, valid=True)


def steady(ctl, beta=.3, delta_c=2.55e-4):
    ctl.state.update(contact=True, rho=1., ramp_age=2., beta=beta, delta_c=delta_c, blend_start=1., blend_goal=1.)
    return ctl


class OursDSTests(unittest.TestCase):
    def test_measured_mode_is_bit_identical_to_archived_query(self):
        c = base_cfg()
        for delta, dd, fn in [(2.6e-4, 1e-4, 9.6), (3.1e-4, -2e-4, 11.4), (5e-5, 0., 2.1), (-1e-3, 3e-3, 0.)]:
            a = steady(SphereRevisedDS(copy.deepcopy(c))); b = steady(R.OursDS(copy.deepcopy(c), 'measured'))
            qa, qb = a.query(geometry(delta, dd, fn)), b.query(geometry(delta, dd, fn))
            self.assertEqual(qa['Fn_inward'], qb['Fn_inward'])
            np.testing.assert_array_equal(qa['Fparallel'], qb['Fparallel'])
            self.assertEqual(a.reference(), b.reference())

    def test_reference_mode_evaluates_model_at_commanded_depth(self):
        c = base_cfg(); ctl = steady(R.OursDS(c, 'reference'), beta=.3, delta_c=2.55e-4); ctl.delta_c_rate = 1e-5
        for delta in (2.0e-4, 2.6e-4, 3.2e-4):  # the measured depth must not enter the feedforward
            q = ctl.query(geometry(delta=delta, delta_dot=0.))
            expected = q['a_n'] * (c['km_N_m'] * 2.55e-4 + c['cm_Ns_m'] * 1e-5 + .3)
            self.assertAlmostEqual(q['model_ff'], expected, places=12)
            self.assertAlmostEqual(q['a_n'], 1., places=12)

    def test_restoring_stiffness_of_each_law(self):
        """d(inward)/d(delta) in steady unsaturated contact: -d_n*k_delta + k_m (archived) vs -d_n*k_delta (proposed)."""
        c = base_cfg(); h = 1e-7
        for mode, extra in [('measured', c['km_N_m']), ('reference', 0.)]:
            ctl = steady(R.OursDS(c, mode))
            f0 = ctl.query(geometry(delta=2.6e-4, delta_dot=0.))['Fn_inward']
            f1 = ctl.query(geometry(delta=2.6e-4 + h, delta_dot=0.))['Fn_inward']
            self.assertAlmostEqual((f1 - f0) / h, -c['d_normal_Ns_m'] * c['penetration_gain_s'] + extra, delta=5.)

    def test_target_scaling_only_changes_force_constants(self):
        c15 = base_cfg(target_force_N=15.); ctl = R.OursDS(c15, 'reference'); ctl.state.update(contact=True, ramp_age=2.)
        self.assertEqual(ctl.reference(), 15.)
        ctl.state.update(ramp_age=0.); self.assertEqual(ctl.reference(), 2.)

    def test_resolve_keeps_gains_equal_and_separates_plant_from_model(self):
        cond, base, plant, ctrl = R.resolve(dict(method='ours', plant_k_N_m=26600.))
        self.assertEqual((plant['km_N_m'], ctrl['km_N_m']), (26600., 38000.))
        for m in R.METHODS:
            ctrl = R.resolve(dict(method=m))[3]
            self.assertEqual((ctrl['d_normal_Ns_m'], ctrl['d_tangent_Ns_m']), (150., 150.))
        with self.assertRaises(ValueError):
            R.resolve(dict(method='ours', ctrl_overrides={'d_normal_Ns_m': 400.}))


if __name__ == '__main__':
    unittest.main()
