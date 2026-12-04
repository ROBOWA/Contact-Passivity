"""Small force-wiring checks; no robot/model/native integration."""
import copy
import json
import unittest
from unittest.mock import patch
import numpy as np
from kuka_table_sim.sphere_amanhoud_mirror50 import MirrorFF,add_mirror_force,mirror_config,ROOT,sw


class MirrorTests(unittest.TestCase):
    def setUp(self):
        self.trips=[]
        for name in ['MjModel','MjData','mj_step','mj_step1','mj_step2']:
            p=patch('mujoco.'+name,side_effect=AssertionError('real physics forbidden'))
            self.trips.append((p,p.start()))
        self.c=json.loads((ROOT/'configs/sphere_common_1000_500_v12p5_20261203.json').read_text())

    def tearDown(self):
        for p,m in self.trips:
            self.assertEqual(m.call_count,0)
            p.stop()

    def fixture(self,*,loaded=True):
        n=np.array([0.,0.,1.]);P=np.eye(3)-np.outer(n,n)
        g=dict(x=np.array([.63,0.,.159]),v=np.array([0.,.01,0.]),slip=np.array([0.,.01,0.]),delta=10/38000,
               delta_dot=0.,point=np.array([.63,0.,.15]),normal=n,P=P,
               meridian=np.array([1.,0.,0.]),azimuth=np.array([0.,1.,0.]),
               lift_scale=1.,gap=-10/38000,r_contact=.08,
               measured_force=np.array([0.,-1.5,10.]),valid=True)
        m=MirrorFF(mirror_config(self.c))
        if loaded:m.core.state.update(contact=True,rho=1.)
        return m,g

    def test_forward_half_drag_and_no_normal_takeover(self):
        m,g=self.fixture();q=m.advance(g,None,g['measured_force'])
        np.testing.assert_allclose(q['Fff'],[0.,.75,0.],rtol=0,atol=1e-12)
        base=np.array([.2,.3,-10.]);q['Fn_inward']=1e9;q['Fparallel']=np.ones(3)*1e9
        parallel,inward,total=add_mirror_force(g,base,q)
        np.testing.assert_allclose(parallel,[.2,1.05,0.],atol=1e-12)
        self.assertEqual(inward,10.)
        np.testing.assert_array_equal(base,[.2,.3,-10.])
        np.testing.assert_allclose(total,[.2,1.05,-10.],atol=1e-12)

    def test_reverse_zero_perpendicular_and_air(self):
        for velocity in [[0.,-.01,0.],[0.,0.,0.],[.01,0.,0.]]:
            with self.subTest(velocity=velocity):
                m,g=self.fixture();g['v']=np.array(velocity)
                q=m.advance(g,None,g['measured_force']);np.testing.assert_allclose(q['Fff'],np.zeros(3),rtol=0,atol=1e-14)
        m,g=self.fixture();g['delta']=-.001;g['gap']=.001
        q=m.advance(g,None,g['measured_force']);np.testing.assert_array_equal(q['Fff'],np.zeros(3))

    def test_mirror_does_not_mutate_original_policy_or_geometry(self):
        m,g=self.fixture();g_before=copy.deepcopy(g)
        ca=copy.deepcopy(self.c);ca.update(d_normal_Ns_m=150.,d_tangent_Ns_m=150.,force_distance_m=.05,
            force_threshold_N=3.,precontact_force_N=3.,desired_force_N=10.,tank_cap_J=60.,tank_transition_J=6.)
        p=sw.SphereAmanhoud(ca);before=p.decision(0,g,0.)
        q=m.advance(g,None,g['measured_force'])
        after=sw.SphereAmanhoud(ca).decision(0,g,0.)
        for k in before:np.testing.assert_equal(before[k],after[k])
        for k in g:np.testing.assert_equal(g[k],g_before[k])
        Fc=150*(before['vd']-g['v']);_,inward,_=add_mirror_force(g,Fc,q)
        self.assertEqual(inward,-float(g['normal']@Fc))

    def test_cold_contact_gate_and_rho_use_real_control_dt(self):
        m,g=self.fixture(loaded=False)
        q=m.advance(g,None,g['measured_force'])
        np.testing.assert_array_equal(q['Fff'],np.zeros(3))
        for k in range(1,45):
            q=m.advance(g,g,g['measured_force'])
            if k<20:self.assertFalse(q['contact'])
        self.assertEqual(m.commits,44)
        self.assertEqual(q['rho'],1.)
        np.testing.assert_allclose(q['Fff'],[0.,.75,0.],rtol=0,atol=1e-12)


if __name__=='__main__':unittest.main(verbosity=2)
