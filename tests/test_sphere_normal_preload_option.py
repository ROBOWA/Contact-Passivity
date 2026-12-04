"""Opt-in force-law wiring, pure controller objects; no simulated trajectory."""
import builtins,copy,dis,json,unittest
from unittest.mock import patch
import numpy as np
from kuka_table_sim.sphere_normal_preload_option import ROOT,NormalPreloadOption,hz
from kuka_table_sim.sphere_normal_preload_option import run_case


class PreloadOptionTests(unittest.TestCase):
    def setUp(self):
        self.trips=[]
        for name in ['MjModel','MjData','mj_step','mj_step1','mj_step2']:
            p=patch('mujoco.'+name,side_effect=AssertionError('no physics in unit check'));self.trips.append((p,p.start()))
        self.base=json.loads((ROOT/'configs/sphere_revised50_D150_v12p5_20261203.json').read_text())

    def tearDown(self):
        for p,m in self.trips:self.assertEqual(m.call_count,0);p.stop()

    def geometry(self,delta):
        return dict(x=np.array([.63,0.,.159]),v=np.array([0.,.008,-.0005]),normal=np.array([0.,0.,1.]),
            point=np.array([.63,0.,.15]),meridian=np.array([1.,0.,0.]),azimuth=np.array([0.,1.,0.]),
            lift_scale=1.,delta=delta,delta_dot=.0005,measured_force=np.array([0.,-1.2,8.]),
            slip=np.array([0.,.008,-.0005]),valid=True,tick=0)

    def test_default_is_original_at_both_model_stiffnesses(self):
        for khat in [38000.,47500.]:
            c=copy.deepcopy(self.base);c['km_N_m']=khat
            expected=hz.ControlClockDS(c);actual=NormalPreloadOption(self.base,khat=khat)
            self.assertFalse(actual.drop_additive_preload);self.assertEqual(expected.state,actual.state)
            for delta in [-.001,.00026]:
                g=self.geometry(delta);q0=expected.query(g);q1=actual.query(g)
                for key in q0:np.testing.assert_equal(q0[key],q1[key])
                self.assertEqual(q1['preload_ff_original'],q0['preload_ff'])

    def test_opt_in_removes_only_the_additive_term(self):
        for khat in [38000.,47500.]:
            for delta,contact,rho in [(-.001,False,0.),(.00026,True,.6),(-.00001,False,.8)]:
                with self.subTest(khat=khat,delta=delta):
                    old=NormalPreloadOption(self.base,khat=khat)
                    new=NormalPreloadOption(self.base,khat=khat,drop_additive_preload=True)
                    for ctl in [old,new]:ctl.state.update(contact=contact,rho=rho,beta=-.2,ramp_age=1.)
                    g=self.geometry(delta);a=old.query(g);b=new.query(g)
                    self.assertEqual(b['preload_ff'],0.)
                    self.assertEqual(b['Fn_inward'],150*(b['v_delta']-g['delta_dot'])+b['model_ff'])
                    self.assertAlmostEqual(a['Fn_inward']-b['Fn_inward'],a['preload_ff'],places=12)
                    for key in a:
                        if key not in ['Fn_inward','preload_ff']:np.testing.assert_equal(a[key],b[key])
                    self.assertEqual(old.state,new.state)

    def test_commit_and_reference_do_not_depend_on_option(self):
        for khat in [38000.,47500.]:
            a=NormalPreloadOption(self.base,khat=khat);b=NormalPreloadOption(self.base,khat=khat,drop_additive_preload=True)
            g=self.geometry(.00026)
            for i in range(50):
                g['tick']=i;qa=a.query(g);qb=b.query(g)
                a.commit(g,qa);b.commit(g,qb)
                self.assertEqual(a.state,b.state);self.assertEqual(a.reference(),b.reference())
            self.assertEqual(a.cfg['km_N_m'],khat);self.assertEqual(self.base['km_N_m'],38000.)

    def test_copied_run_loop_has_all_global_dependencies(self):
        for instruction in dis.get_instructions(run_case):
            if instruction.opname=='LOAD_GLOBAL':
                self.assertTrue(instruction.argval in run_case.__globals__ or hasattr(builtins,instruction.argval),instruction.argval)


if __name__=='__main__':unittest.main(verbosity=2)
