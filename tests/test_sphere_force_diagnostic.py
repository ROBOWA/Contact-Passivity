"""Pure guard fixtures; no model/controller construction or native integration."""
from types import SimpleNamespace as NS
import unittest
import numpy as np
from kuka_table_sim.revised_ds_experiment import physical


class GuardTest(unittest.TestCase):
    def setUp(self):
        self.m=NS(jnt_range=np.array([[-3.,3.]]))
        self.d=NS(qpos=np.zeros(1),qvel=np.zeros(1),ncon=0)
        self.g=dict(x=np.array([.5,0.,.2]),J=np.zeros((3,1)),Jc=np.zeros((3,1)),slip=np.zeros(3),rotation=np.eye(3))
        self.c=dict(joint_speed_limit_rad_s=2.,Fn_hard_N=15.,workspace_min_m=[0.,-1.,0.],workspace_max_m=[1.,1.,1.])
        self.a=NS(joint_ids=np.array([0]))
    def check(self,N=16.,**kw):return physical(self.m,self.d,self.g,N,self.c,self.a,**kw)
    def test_default_keeps_original_stop(self):
        with self.assertRaisesRegex(RuntimeError,'physical violation'):self.check()
    def test_observe_retains_real_negative_margin(self):
        self.assertEqual(self.check(normal_force_record_only=True)['force_margin'],-1.)
    def test_other_speed_guard_still_stops_with_force_over(self):
        self.d.qvel[:]=3.
        with self.assertRaisesRegex(RuntimeError,'physical violation'):self.check(normal_force_record_only=True)
    def test_collision_still_stops(self):
        self.d.ncon=1
        with self.assertRaisesRegex(RuntimeError,'physical violation'):self.check(normal_force_record_only=True)
    def test_workspace_still_stops(self):
        self.g['x'][0]=2.
        with self.assertRaisesRegex(RuntimeError,'physical violation'):self.check(normal_force_record_only=True)
    def test_joint_position_still_stops(self):
        self.d.qpos[:]=4.
        with self.assertRaisesRegex(RuntimeError,'physical violation'):self.check(normal_force_record_only=True)
    def test_nonfinite_force_still_stops(self):
        with self.assertRaisesRegex(RuntimeError,'nonfinite'):self.check(float('nan'),normal_force_record_only=True)


if __name__=='__main__':unittest.main()
