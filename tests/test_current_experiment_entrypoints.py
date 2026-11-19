"""Current CLI acceptance policy reaches runner; no simulation is executed."""
import argparse
import json
from pathlib import Path

import numpy as np
import pytest

from kuka_table_sim.continuous_demo import DemoConfig
from kuka_table_sim.current_experiment_policy import add_policy_arguments,policy_config_values
from kuka_table_sim.dual_fast_step import configured_fast_limits
from kuka_table_sim.stage12_study import PlanarConfig
from kuka_table_sim.stage13_study import GridConfig


def test_current_defaults_and_explicit_historical_selection():
    assert DemoConfig().tool_speed_m_s==.2 and DemoConfig().Track_force_low_N==6.
    for cls in (PlanarConfig,GridConfig):
        cfg=cls()
        assert cfg.tool_speed_m_s is None and cfg.Track_force_low_N is None
        assert configured_fast_limits(cfg).tool_speed_m_s is None
        assert cfg.force_amplitude_N==0. and cfg.circle_scale==5.
    parser=argparse.ArgumentParser();add_policy_arguments(parser)
    assert policy_config_values(parser.parse_args([]))==dict(tool_speed_m_s=None,Track_force_low_N=None)
    assert policy_config_values(parser.parse_args(['--tcp-speed-policy','old-enabled']))==dict(tool_speed_m_s=.2,Track_force_low_N=None)
    assert policy_config_values(parser.parse_args(['--keep-track-floor']))==dict(tool_speed_m_s=None,Track_force_low_N=6.)


class StopBeforeSimulation(Exception):pass


@pytest.mark.parametrize('stage',[12,13])
@pytest.mark.parametrize('flags,speed,floor',[
    ([],None,None),(['--tcp-speed-policy','old-enabled'],.2,None),
    (['--keep-track-floor'],None,6.),
    (['--tcp-speed-policy','old-enabled','--keep-track-floor'],.2,6.),
])
def test_cli_policy_and_new_output_are_forwarded_without_touching_plan(stage,flags,speed,floor,tmp_path,monkeypatch):
    from kuka_table_sim import stage12_study,stage13_study
    module=stage12_study if stage==12 else stage13_study
    anchor=tmp_path/'anchor.npz';np.savez(anchor,energy=4.,E_min=1.,B_H=.008)
    out=tmp_path/'new_run';captured={};writes={}
    def stop(path,cfg,**kwargs):
        captured.update(path=path,config=cfg);raise StopBeforeSimulation
    monkeypatch.setattr(module,'run',stop)
    monkeypatch.setattr(module,'write',lambda path,value:writes.update({Path(path).name:value}))
    monkeypatch.setattr(module.shutil,'copyfile',lambda *args:None)
    monkeypatch.setattr(module.subprocess,'check_output',lambda *args,**kwargs:'test-source-head\n')
    if stage==12:
        argv=['--anchor',str(anchor),'--out',str(out),*flags]
    else:
        original_out=tmp_path/'accepted_old_run'
        plan=tmp_path/'plan.json'
        plan.write_text(json.dumps(dict(cases=[dict(case_id='S4_D1',site_id='S4',direction_id='D1',phase_id='main',
            anchor=str(anchor),run_path=str(original_out),maximum_s=1.65,
            site=dict(body='link4',local_m=[0,.04,.12],normal_local=[0,1,0]),direction_world=[1,0,0])],
            site_catalog='unused-geometry-catalog',shared_native_model='unused-model')))
        before=plan.read_bytes();argv=['--plan',str(plan),'--case','S4_D1','--out',str(out),*flags]
    with pytest.raises(StopBeforeSimulation):module.main(argv)
    cfg=captured['config']
    assert captured['path']==out
    assert cfg.tool_speed_m_s==speed and cfg.Track_force_low_N==floor
    assert configured_fast_limits(cfg,force_low_N=cfg.Track_force_low_N).tool_speed_m_s==speed
    assert cfg.b_E0_J==3. and cfg.B_H0_J==.008 and cfg.controller_accounting=='gravity_settled'
    invocation=writes['new_run_invocation.json']
    assert invocation['config']['tool_speed_m_s']==speed
    assert invocation['config']['Track_force_low_N']==floor
    assert '--out '+str(out) in invocation['reproduction']
    if stage==13:
        assert plan.read_bytes()==before and not original_out.exists()
        assert invocation['case']['run_path']==str(out.resolve())
