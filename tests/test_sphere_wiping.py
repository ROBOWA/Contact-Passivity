"""Focused geometry/reference/controller tests, no model or native integration."""
import json,math
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from kuka_table_sim.sphere_wiping import sphere_center,surface_state,orientation_reference,SpherePlant,SphereRevisedDS,loaded_increments
from kuka_table_sim.ik import rotmat_from_quat

C=json.loads((Path(__file__).resolve().parents[1]/'configs/sphere_wiping_20261203.json').read_text())

def geom(gap=0.,phi=0.,v=None):
    n=np.array([.08*math.cos(phi),.08*math.sin(phi),math.sqrt(1-.08**2)])
    x=sphere_center(C)+(1+.009+gap)*n
    vel=np.zeros(3) if v is None else np.asarray(v)
    J=np.column_stack([np.eye(3),np.zeros((3,4))]);W=np.zeros((3,7));qv=np.r_[vel,np.zeros(4)]
    return surface_state(x,vel,J,W,qv,rotmat_from_quat([0,0,1,0]),.009,C)

class SphereTests(unittest.TestCase):
    def setUp(self):
        self.guards=[patch('mujoco.mj_step1',side_effect=AssertionError('physics forbidden')),patch('mujoco.mj_step2',side_effect=AssertionError('physics forbidden'))]
        for g in self.guards:g.start();self.addCleanup(g.stop)
    def test_contact_circle_on_real_sphere(self):
        for phi in np.linspace(0,2*np.pi,17):
            p=np.array([.55+.08*math.cos(phi),.08*math.sin(phi),.15])
            self.assertAlmostEqual(np.linalg.norm(p-sphere_center(C)),1.,places=14)
            g=geom(phi=phi);np.testing.assert_allclose(g['point'],p,atol=3e-16,rtol=0)
            self.assertAlmostEqual(np.linalg.norm(g['x'][:2]-C['centre_xy_m']),.08072)
    def test_gap_penetration_and_two_points_are_distinct(self):
        g=geom(-.0003);self.assertAlmostEqual(g['delta'],.0003,places=14)
        self.assertAlmostEqual(np.linalg.norm(g['projection']-sphere_center(C)),1.)
        self.assertAlmostEqual(np.linalg.norm(g['point']-sphere_center(C)),.9997)
        self.assertAlmostEqual(np.linalg.norm(g['point']-g['x']),.009)
    def test_normal_varies_and_tangents_are_local(self):
        a=geom(phi=0);b=geom(phi=np.pi/2)
        self.assertNotEqual(a['normal'].tolist(),b['normal'].tolist())
        for key in ['meridian','azimuth']:
            self.assertAlmostEqual(a['normal']@a[key],0.,places=14)
    def test_velocity_pullback_has_exact_contact_speed(self):
        g=geom(-.00026);vx=g['lift_scale']*.01*g['azimuth']
        n=g['normal'];B=np.outer(n,n)+(1-.009/g['rho_center'])*g['P']
        np.testing.assert_allclose(B@vx,.01*g['azimuth'],atol=2e-18,rtol=0)
        self.assertGreater(np.linalg.norm(vx),.01)
    def test_local_KV_and_tangent_friction(self):
        p=object.__new__(SpherePlant);p.c=C;g=geom(-.0002,v=[0,.006,0]);N,F=p.sample(g)
        self.assertAlmostEqual(N,7.6,places=10)
        self.assertAlmostEqual(F@g['normal'],N,places=12)
        self.assertLess((g['P']@F)@g['slip'],0.)
    def test_slerp_aligns_axis_without_fixed_yaw(self):
        g=geom(phi=1.2);o=orientation_reference(g['rotation'],g['normal'],0.,C)
        R=rotmat_from_quat(o['qd']);np.testing.assert_allclose(R[:,2],-g['normal'],atol=3e-16,rtol=0)
        self.assertEqual(o['weight'],1.)
        # If already aligned, any existing twist is preserved.
        yaw=np.array([[math.cos(.7),-math.sin(.7),0],[math.sin(.7),math.cos(.7),0],[0,0,1.]])
        rotated=R@yaw;o2=orientation_reference(rotated,g['normal'],0.,C)
        np.testing.assert_allclose(rotmat_from_quat(o2['qd']),rotated,atol=5e-16,rtol=0)
    def test_air_slerp_uses_measured_attitude(self):
        g=geom(.008);o=orientation_reference(g['rotation'],g['normal'],.008,C)
        self.assertAlmostEqual(o['weight'],1-math.tanh(.04))
        actual=rotmat_from_quat(o['qd'])[:,2]
        residual=math.acos(float(np.clip(actual@(-g['normal']),-1,1)))
        self.assertAlmostEqual(residual,(1-o['weight'])*math.radians(o['axis_error_deg']),places=11)
    def test_revised_air_model_is_zero(self):
        g=geom(.008);g.update(tick=0,measured_force=10*g['normal'],valid=True)
        ctl=SphereRevisedDS(C);ctl.state['rho']=1.;f=ctl.query(g)
        self.assertEqual(f['model_ff'],0.)
        np.testing.assert_allclose(ctl.n,g['normal'],atol=0,rtol=0)
    def test_reverse_motion_suppresses_drag_ff(self):
        g=geom(-.00026,v=[0,-.006,0]);g.update(tick=0,measured_force=10*g['normal']+1.5*g['azimuth'],valid=True)
        ctl=SphereRevisedDS(C);ctl.state['rho']=1.;f=ctl.query(g)
        self.assertEqual(f['chi'],0.);np.testing.assert_array_equal(f['Fff'],np.zeros(3))
    def test_loaded_unwrap_keeps_reverse_and_skips_air(self):
        ph=np.array([6.25,.1,.4]);en=np.array([.02,0.,1.4])
        a=np.column_stack([np.cos(ph),np.sin(ph),np.zeros(3)]);b=np.column_stack([np.cos(en),np.sin(en),np.zeros(3)])
        da,mask=loaded_increments(a,b,np.array([-1.,-1.,1.]),np.array([-1.,-1.,-1.]),np.ones(3),np.ones(3),[0.,0.])
        self.assertAlmostEqual(da[0],2*np.pi-6.25+.02);self.assertAlmostEqual(da[1],-.1);self.assertEqual(da[2],0.)
        self.assertEqual(mask.tolist(),[True,True,False])

if __name__=='__main__':unittest.main()
