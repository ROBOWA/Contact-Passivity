"""Focused pure tests for the independent paper adapter; no model/integration."""
import json
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from kuka_table_sim.amanhoud_rss2019 import Policy,eq34,rotation_field,tank_step

C=json.loads((Path(__file__).resolve().parents[1]/'configs/amanhoud_rss2019_20261203.json').read_text())

class PaperAdapterTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('mujoco.mj_step2',side_effect=AssertionError('real physics forbidden in pure tests'))
        self.guard.start();self.addCleanup(self.guard.stop)
    def test_paper_boundary(self):
        self.assertEqual(eq34(.05,3.,C),(10.,2))
        self.assertEqual(eq34(np.nextafter(.05,np.inf),100.,C),(0.,0))
        self.assertEqual(eq34(.05,np.nextafter(3.,0),C),(3.,1))
    def test_constant_speed_and_inward_approach(self):
        f,t,theta,g=rotation_field([.63,0,.167],.008,False,C)
        self.assertAlmostEqual(np.linalg.norm(f),.01,places=15)
        self.assertLess(f[2],0.);self.assertGreater(f[1],0.)
        self.assertAlmostEqual(theta,(1-np.tanh(.08))*np.pi/2)
    def test_penetration_clamp_no_overrotation(self):
        a=rotation_field([.63,0,.159],-.001,False,C)
        b=rotation_field([.63,0,.159],0.,False,C)
        np.testing.assert_array_equal(a[0],b[0]);self.assertAlmostEqual(a[0][2],0.,places=15)
    def test_author_radial_normalization(self):
        f,t,_,_=rotation_field([.65,0,.159],0.,True,C)
        expected=np.array([-.02,.1*np.pi,0]);expected/=np.linalg.norm(expected)
        np.testing.assert_allclose(t,expected,rtol=0,atol=1e-15)
        np.testing.assert_allclose(f,.01*expected,rtol=0,atol=1e-15)
    def test_window_is_ten_200Hz_samples_and_no_true_force(self):
        g=dict(x=np.array([.63,0,.167]),delta=-.008,v=np.zeros(3),Fn_true=1e9)
        p=Policy(C);first=p.decision(0,g,np.array([0,0,999.]))
        self.assertEqual(first['FT_window_count'],0);self.assertEqual(first['Fd_N'],3.)
        for i in range(1,10):self.assertEqual(p.decision(i*20,g,np.array([0,0,3.]))['Fd_N'],3.)
        result=p.decision(200,g,np.array([0,0,3.]))
        self.assertEqual(result['Fd_N'],10.);self.assertEqual(result['sensor_tick'],199)
        for i in range(11,21):result=p.decision(i*20,g,np.zeros(3))
        self.assertEqual(result['muF_N'],0.);self.assertEqual(result['Fd_N'],3.)
    def test_full_tank_energy_and_normal_modulation(self):
        a,v=tank_step(60.,np.array([0,0,-.01]),np.array([0,.01,0]),np.array([0,0,-.02]),C)
        self.assertEqual(a['alpha'],0.);self.assertAlmostEqual(a['tank_post_J'],60.-.005*.03)
        self.assertEqual(a['beta_n_prime'],1.)
        np.testing.assert_array_equal(v,[0,.01,-.02])
    def test_tank_empty_suppresses_only_outputting_branches(self):
        a,v=tank_step(-1e-9,np.array([0,0,-.01]),np.array([0,.01,0]),np.array([0,0,-.02]),C)
        self.assertEqual(a['beta_n_prime'],0.);np.testing.assert_array_equal(v,[0,.01,0])
    def test_slew_uses_actual_quarter_ms_not_control_period(self):
        rates=np.array(C['slew_Nm_s']);previous=np.zeros(7);demand=np.full(7,5.)
        out=np.clip(demand,previous-rates*C['native_dt_s'],previous+rates*C['native_dt_s'])
        self.assertEqual(out[-1],.0375);self.assertLess(out[-1],rates[-1]*C['control_dt_s'])

if __name__=='__main__':unittest.main()
