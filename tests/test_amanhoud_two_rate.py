"""Small pure scheduler/interface checks; no robot/model/physics invocation."""
import json
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from kuka_table_sim.amanhoud_two_rate import Policy, inner_due, inner_force
from kuka_table_sim.amanhoud_rss2019 import Policy as FrozenPolicy


class TwoRateTests(unittest.TestCase):
    def setUp(self):
        self.guard=patch('mujoco.mj_step2',side_effect=AssertionError('physics forbidden in pure test'))
        self.guard.start();self.addCleanup(self.guard.stop)
    def test_inherit_exact_outer_policy(self):
        self.assertIs(Policy,FrozenPolicy)
    def test_4k_updates_every_native_step(self):
        self.assertEqual([i for i in range(40) if inner_due(i,1)],list(range(40)))
    def test_500_clock_not_reset_by_outer_clock(self):
        updates=[i for i in range(41) if inner_due(i,8)]
        self.assertEqual(updates,[0,8,16,24,32,40])
        used=[i//20*20 for i in updates]
        self.assertEqual(used,[0,0,0,20,20,40])
        self.assertFalse(inner_due(20,8))
    def test_velocity_hold_is_not_force_hold(self):
        desired=np.array([.01,0,-.02])
        first=inner_force(desired,np.zeros(3),150.)
        second=inner_force(desired,np.array([.003,0,-.01]),150.)
        np.testing.assert_array_equal(first,[1.5,0,-3.])
        np.testing.assert_array_equal(second,[1.05,0,-1.5])
        np.testing.assert_array_equal(desired,[.01,0,-.02])
    def test_configs_change_only_inner_cadence(self):
        root=Path(__file__).resolve().parents[1]
        a=json.loads((root/'configs/amanhoud_two_rate_4000_20261203.json').read_text())
        b=json.loads((root/'configs/amanhoud_two_rate_500_20261203.json').read_text())
        self.assertEqual({k for k in a if a[k]!=b[k]},{'inner_rate_hz','inner_dt_s'})
        self.assertEqual(a['control_dt_s'],.005);self.assertEqual(b['native_dt_s'],.00025)
        self.assertEqual(a['d_normal_Ns_m'],150.);self.assertEqual(b['Fn_hard_N'],15.)
    def test_slew_remains_native_time_for_both_inner_rates(self):
        limit=150*.00025
        for stride in [1,8]:
            previous=0.;observed=[]
            for tick in range(24):
                if inner_due(tick,stride):raw=10.
                applied=np.clip(raw,previous-limit,previous+limit)
                self.assertLessEqual(applied-previous,limit+1e-15)
                observed.append(applied);previous=applied
            self.assertAlmostEqual(observed[7],.3)

if __name__=='__main__':unittest.main()
