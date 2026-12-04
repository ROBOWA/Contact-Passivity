"""Focused clock adapter checks; no model or native integration."""
import ast,json,unittest
from pathlib import Path
import numpy as np
from kuka_table_sim.sphere_common_hz import ControlClockDS,limit_at_control

ROOT=Path(__file__).resolve().parents[1]


class ClockTests(unittest.TestCase):
    def test_revised_seconds_and_contact_clock(self):
        c=json.loads((ROOT/'configs/sphere_common_1000_500_20261203.json').read_text());ctl=ControlClockDS(c)
        self.assertEqual(ctl.h,.002);self.assertEqual(ctl.cfg['native_dt_s'],.001)
        def commit(i):
            ctl.commit(dict(tick=i,measured_force=np.array([0.,0.,2.]),valid=True,delta=2/38000.,delta_dot=0.,slip=np.array([.01,0.,0.])),dict(Fn_hat=2.,psi=1.))
        for i in range(19):commit(i)
        self.assertFalse(ctl.state['contact'])
        commit(19);self.assertTrue(ctl.state['contact']);self.assertEqual(ctl.state['ramp_age'],0.)
        for i in range(20,1020):commit(i)
        self.assertEqual(ctl.state['ramp_age'],2.);self.assertEqual(ctl.reference(),10.)
    def test_control_slew_uses_two_ms(self):
        command,amp,slew=limit_at_control(np.array([10.,-10.]),np.zeros(2),np.array([100.,100.]),[150.,300.],.002)
        np.testing.assert_array_equal(command,np.array([.3,-.6]));self.assertFalse(amp);self.assertTrue(slew)
    def test_source_has_one_mj_step_site_and_no_split_steps(self):
        tree=ast.parse((ROOT/'kuka_table_sim/sphere_common_hz.py').read_text())
        names=[n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)]
        self.assertEqual(names.count('mj_step'),1);self.assertNotIn('mj_step1',names);self.assertNotIn('mj_step2',names)
    def test_config_only_time_grid_changed(self):
        a=json.loads((ROOT/'configs/sphere_wiping_20261203.json').read_text());b=json.loads((ROOT/'configs/sphere_common_1000_500_20261203.json').read_text())
        self.assertEqual({k for k in a if a[k]!=b[k]},{'schema','native_dt_s','control_dt_s'})
        self.assertEqual(set(a),set(b))


if __name__=='__main__':unittest.main()
