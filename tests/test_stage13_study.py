"""Small fixed grid/admission options, independent of experimental outcomes."""
import json
from pathlib import Path

import numpy as np

from kuka_table_sim.stage13_study import GridConfig


def test_opt_in_grid_preserves_limits_accounts_and_input():
    c=GridConfig()
    assert c.Track_force_low_N is None
    assert c.force_amplitude_N==0 and c.circle_scale==5
    assert c.controller_accounting=='gravity_settled'
    assert c.B_H0_J==c.H_cap_J==c.B_target_J==.008
    assert c.eta_E_J==.015 and c.eta_H_J==.00115
    assert c.no_contact_dwell_s==.3 and c.transfer_rate_J_s==.003
    assert (c.planar_K_N_m,c.planar_D_Ns_m,c.planar_offset_m)==(120.,15.,.01)
    assert (c.planar_ramp_s,c.planar_hold_s)==(.25,.8)


def test_declared_grid_is_matched_not_per_site_direction_flipping():
    p=Path('results/stage13_site_direction_20261119/plan.json')
    if not p.exists():p=Path('docs/stage13_site_direction_20261119/PLAN.json')
    plan=json.loads(p.read_text());cases=plan['cases'];main=[c for c in cases if c['phase_id']=='main']
    assert len(cases)==10 and len(main)==9 and len({c['case_id'] for c in cases})==10
    assert {(c['site_id'],c['direction_id']) for c in main}=={(s,d) for s in ('S3','S4','S5') for d in ('D1','D2','D3')}
    assert len({c['anchor'] for c in main})==1
    for did in ('D1','D2','D3'):
        values=[np.asarray(c['direction_world']) for c in main if c['direction_id']==did]
        for x in values[1:]:np.testing.assert_array_equal(x,values[0])
        assert values[0][2]==0 and abs(np.linalg.norm(values[0])-1.)<1e-14
    baseline=next(c for c in main if c['case_id']=='S4_D2');other=next(c for c in cases if c['case_id']=='S4_D2_P50')
    np.testing.assert_array_equal(baseline['direction_world'],other['direction_world'])
    np.testing.assert_array_equal(baseline['site']['local_m'],other['site']['local_m'])
    assert baseline['anchor']!=other['anchor']
