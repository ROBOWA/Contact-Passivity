"""New deterministic stress adapters preserve accepted physical/control gates."""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.stage10_stress_inputs import StressCase,SITES,force_grid
from kuka_table_sim.stage10_stress_core import (stress_config,prepare_sources,load_source,
    run_applied_case,screen_case,make_predictor,native_footprint_audit)
from kuka_table_sim.stage5_wrench import DirectFastReplay,DirectSmoothWrench,direct_power_rate
from kuka_table_sim.dual_fast_step import FastSnapshot,model_signature
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.oracle_physics import HumanPort,integration_state
from kuka_table_sim.stage5_applied import observer
from kuka_table_sim.human_activity import human_branch_status


def test_stage10_fixture_constants_and_declared_axis_coverage():
    c=stress_config()
    assert c.circle_scale==5. and c.force_amplitude_N==0.
    assert c.b_E0_J==3. and c.b_E_cap_J==8.
    assert c.B_H0_J==c.H_cap_J==c.B_target_J==.008
    assert c.Track_force_low_N==6. and not c.include_yield_followup
    cases=force_grid()
    assert len({x.case_id for x in cases})==len(cases)
    assert {x.site for x in cases}==set(SITES)
    assert {x.phase_index for x in cases}=={0,1}
    assert {2.,5.,8.,12.,16.,100.,500.}<={x.magnitude_N for x in cases}
    assert any(x.direction==(0.,0.,-1.) and x.magnitude_N==500. for x in cases)


@pytest.mark.parametrize('kw',[dict(site='unknown'),dict(magnitude_N=-1.),dict(direction=(0.,0.,0.)),dict(ramp_s=0.),dict(frame='unknown')])
def test_input_case_rejects_undefined_force_geometry_or_clock(kw):
    with pytest.raises(ValueError):StressCase('bad',**kw)


def test_direct_wrench_transition_remains_active_at_zero_power_and_uses_direct_derivative():
    c=StressCase('sign',magnitude_N=2.)
    w=c.wrench(1.)
    sample=w.sample(w.start,np.zeros(3),np.zeros(3))
    assert np.all(sample.force==0.) and sample.p_H==0.
    branch=human_branch_status(w,w.start,sample)
    assert branch['contact_active'] and not branch['definitely_inactive']
    s=w.sample(w.start+w.ramp,np.zeros(3),np.array([0.,.04,0.]))
    r=direct_power_rate(s,np.array([0.,.04,0.]),np.array([0.,.2,0.]),np.zeros((3,7)),np.zeros(7))
    assert r['p_H']==pytest.approx(-.08) and r['dp_H_dt']==pytest.approx(-.4)


@pytest.fixture(scope='module')
def source(tmp_path_factory):
    return prepare_sources(tmp_path_factory.mktemp('stage10')/'sources',offsets_s=(0.,))[0]


def test_compiled_truth_model_and_complete_constant_200mm_source_restore_exactly(source):
    a=load_source(source);b=load_source(source)
    assert model_signature(a.model)==source['model_sha256']
    np.testing.assert_array_equal(integration_state(a.model,a.data),integration_state(b.model,b.data))
    assert a.controller.circle.radius_m==.1 and a.controller.circle.period_s==30.
    assert a.controller.circle.force_amplitude_N==0.
    assert a.controller._force_desired(float(a.data.time))==10.
    bad=dict(source,sha256='bad')
    with pytest.raises(ValueError,match='hash mismatch'):load_source(bad)


def test_material_points_use_distinct_generalized_wrench_maps(source):
    sim=load_source(source);mujoco.mj_step1(sim.model,sim.data);maps=[]
    for body,local in SITES.values():
        point,velocity,mapping,*_=HumanPort(sim.model,body,local).sample(sim.data,np.array([0.,1.,0.]))
        assert np.isfinite(point).all() and np.isfinite(velocity).all()
        maps.append(mapping)
    assert all(np.linalg.norm(a-b)>1e-5 for i,a in enumerate(maps) for b in maps[i+1:])


def test_actual_nominal_supervisor_native_truth_and_accounts_match(source,tmp_path):
    report=run_applied_case(source,StressCase('native_nominal',magnitude_N=0.,track_s=.004),tmp_path/'nominal')
    assert report['outcome']=='pass' and report['track_completed']
    assert report['regime']=='Track_completed'
    assert all(report['checks'].values())
    assert report['metrics']['native_rows']==16 and report['metrics']['raw_alignment']
    assert report['metrics']['min_BH_J']==.008
    assert report['metrics']['original_verifier_vs_actual_debit_error_J']==0.
    assert report['metrics']['power_identity_error_W']<=1e-10
    assert report['metrics']['track_force_RMS_N']<.02


def test_unfiltered_screen_is_distinct_from_applied_supervisor_and_has_independent_backup(source,tmp_path):
    case=StressCase('screen',magnitude_N=.2)
    result=screen_case(source,case,tmp_path/'screen',open_s=.04,backup_at_s=.02)
    assert result['open_complete'] and not result['applied_supervisor']
    assert result['backup']['feasible'] and 'NOT applied' in result['backup']['scope']
    assert result['max_power_crosscheck_error_W']<=1e-10
    assert result['max_settlement_replay_error_J']==0.
    assert max(abs(x) for x in result['ledger_closure_J'])<=1e-10
    geometry=native_footprint_audit(source,tmp_path/'screen/open_trace.npz')
    assert geometry['native_pose_samples']==160 and geometry['all_sampled_footprints_inside']


def test_noise_adapter_is_causal_identical_in_planner_and_actual_committer(source,tmp_path):
    from kuka_table_sim.stage10_sensing import normal_sensor_adapter
    case=StressCase('native_noise',magnitude_N=0.,track_s=.004,
        extras={'normal_sensor_noise':{'sigma_N':.1,'seed':17},'maximum_plan_steps':1})
    report=run_applied_case(source,case,tmp_path/'noise',nominal_adapter=normal_sensor_adapter)
    assert report['outcome']=='pass' and all(report['checks'].values())
    import json
    rows=json.loads((tmp_path/'noise/ticks.json').read_text())
    assert len(rows)==4 and all('nominal_sensor_injection' in r for r in rows)
    for row in rows:
        sample=row['nominal_sensor_injection']
        difference=np.asarray(sample['controller_ft_corrected_N'])-sample['uncorrupted_ft_corrected_N']
        assert difference[2]==pytest.approx(sample['noise_N'],abs=1e-12)
        assert sample['source_time_s']<row['t_s']


def test_causal_noise_fixture_denies_future_multi_tick_nominal_predictions_before_any_simulation():
    from kuka_table_sim.stage10_stress_core import plan_prefix
    case=StressCase('causal_guard',extras={'maximum_plan_steps':1})
    with pytest.raises(ValueError,match='future nominal prefix'):
        plan_prefix(None,None,2,[np.zeros(2)]*2,case,stress_config())
