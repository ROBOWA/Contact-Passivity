"""Screening is explicit native evidence, not an applied filter acceptance."""
from dataclasses import replace
import json

import numpy as np
import pytest

from kuka_table_sim.continuous_demo import DemoConfig
from kuka_table_sim.stage5_screen import (SITES,default_cases,prepare_sources,run_screen_case)


@pytest.fixture(scope='module')
def sources(tmp_path_factory):
    return prepare_sources(tmp_path_factory.mktemp('screen')/'sources')


def test_grid_keeps_same_world_vectors_and_explicit_massive_rows():
    cases=default_cases();assert len(cases)==62
    base=[c for c in cases if c.frame=='world' and not c.massive]
    assert len(base)==54 and len([c for c in cases if c.frame=='body'])==6
    assert [c.magnitude_N for c in cases if c.massive]==[100.,500.]
    for phase in range(2):
        for name in ['plusY','minusY','plusX']:
            same=[c.direction for c in base if c.phase_index==phase and c.direction_name==name]
            assert len(set(same))==1
    assert SITES['tool_tcp']==('sphere_tool',(0.,0.,.137))


def test_sources_are_complete_native_half_turn_apart_and_budget_not_reset_in_run(sources):
    assert sources[0]['actual_time_s']==pytest.approx(12.)
    assert sources[1]['actual_time_s']==pytest.approx(15.)
    assert sources[1]['circle_phase_rad']-sources[0]['circle_phase_rad']==pytest.approx(np.pi,abs=1e-8)
    with np.load(sources[0]['path']) as data:
        assert data['controller'].dtype==np.uint8
        assert int(data['n_steps'])%4==0
        assert data['previous'].shape==(7,)


def test_small_row_logs_actual_power_and_hypothetical_backup_separately(sources,tmp_path):
    case=next(c for c in default_cases() if c.case_id=='p0_forearm_plusY_world_0.2N')
    # Short declared test-only backup horizon; production grid retains2.5s.
    row=run_screen_case(case,sources[0],tmp_path/'small',replace(DemoConfig(),yield_s=.05))
    assert not row['applied_supervisor'] and row['start_g_zero']
    assert row['actual_native_samples']>0
    assert row['max_power_crosscheck_error_W']<1e-12
    assert row['max_settlement_replay_error_J']<1e-12
    assert max(abs(x) for x in row['ledger_closure_J'])<1e-10
    assert 'NOT applied' in row['backup']['scope']
    assert all(v>=0 for v in row['backup']['reserves_J'])
    saved=json.loads((tmp_path/'small'/'summary.json').read_text())
    assert saved['case_id']==case.case_id


@pytest.mark.parametrize('magnitude',[100.,500.])
def test_massive_direct_force_reaches_actual_first_physical_prefix_and_stops(sources,tmp_path,magnitude):
    case=next(c for c in default_cases() if c.massive and c.magnitude_N==magnitude)
    row=run_screen_case(case,sources[0],tmp_path/f'large{magnitude:g}',replace(DemoConfig(),yield_s=.05))
    assert not row['open_complete']
    assert row['first_violation']['kind']=='physical_prefix'
    assert row['task_force_range_N'][1]>15.
    assert row['actual_native_prefix_s']<.2
    with np.load(tmp_path/f'large{magnitude:g}'/'open_trace.npz') as trace:
        assert len(trace['t'])==row['actual_native_samples']
        assert trace['t_end'][-1]==row['first_violation']['time_s']
        assert np.linalg.norm(trace['human_force'][0])==0.
    assert row['max_power_crosscheck_error_W']<1e-10
