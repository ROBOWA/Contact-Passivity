"""Controller/plant parameter separation, without constructing/integrating a model."""
import copy,json,math,unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from kuka_table_sim.sphere_controller_stiffness import Model47500,ROOT,sw


class StiffnessTests(unittest.TestCase):
    def setUp(self):
        self.patches=[]
        for name in ['MjModel','MjData','mj_step','mj_step1','mj_step2']:
            p=patch('mujoco.'+name,side_effect=AssertionError('real physics forbidden'))
            self.patches.append((p,p.start()))
        self.base=json.loads((ROOT/'configs/sphere_revised50_D150_v12p5_20261203.json').read_text())

    def tearDown(self):
        for p,m in self.patches:
            self.assertEqual(m.call_count,0);p.stop()

    def fixture(self):
        ctl=Model47500(self.base)
        ctl.state.update(contact=True,rho=1.,ramp_age=2.,beta=.3,blend_start=1.,blend_goal=1.)
        g=dict(x=np.array([.63,0.,.159]),v=np.array([0.,.0125,0.]),point=np.array([.63,0.,.15]),
            normal=np.array([0.,0.,1.]),P=np.diag([1.,1.,0.]),meridian=np.array([1.,0.,0.]),azimuth=np.array([0.,1.,0.]),
            delta=.0002,delta_dot=.0001,lift_scale=1.,slip=np.array([0.,.0125,-.0001]),
            measured_force=np.array([0.,-1.2,8.]),tick=0,valid=True)
        return ctl,g

    def test_initial_inverse_and_no_alias(self):
        before=copy.deepcopy(self.base);ctl=Model47500(self.base)
        self.assertEqual(self.base,before);self.assertEqual(self.base['km_N_m'],38000.)
        self.assertEqual(ctl.cfg['km_N_m'],47500.)
        self.assertEqual(ctl.state['delta_c'],2/47500.)
        self.assertEqual(ctl.h,.002)
        self.assertEqual({k for k in ctl.cfg if ctl.cfg[k]!=before[k]},{'km_N_m'})

    def test_prediction_inverse_and_independent_plant_law(self):
        ctl,g=self.fixture();q=ctl.query(g)
        self.assertAlmostEqual(q['L'],47500*.0002+40*.0001+.3)
        self.assertAlmostEqual(q['delta_star'],(10-.3)/47500.)
        N,_=sw.SpherePlant.sample(SimpleNamespace(c=self.base),g)
        self.assertAlmostEqual(N,38000*.0002+40*.0001)
        self.assertEqual(self.base['km_N_m'],38000.)

    def test_bias_residual_and_next_inverse_use_same_khat(self):
        ctl,g=self.fixture();q=ctl.query(g);ctl.state['delta_c']=q['delta_star']
        residual=8-(47500*.0002+40*.0001+.3)
        expected_beta=.3+(-math.expm1(-.002/.15))*residual
        update=ctl.commit(g,q)
        self.assertAlmostEqual(update['residual'],residual)
        self.assertAlmostEqual(ctl.state['beta'],expected_beta)
        self.assertAlmostEqual(ctl.state['delta_c'],(10-expected_beta)/47500.)
        self.assertEqual(self.base['km_N_m'],38000.)


if __name__=='__main__':unittest.main(verbosity=2)
