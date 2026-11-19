"""Explicit finite-horizon protocol; no fake E termination to call it complete."""
import json
from dataclasses import asdict
from pathlib import Path
import pytest
from kuka_table_sim.stage11_study import GravityProximalConfig,protocol_summary
from kuka_table_sim.stage10_enhanced import EnhancedConfig

def raw(**kw):
    return dict(passed=False,complete_continuous_pass=False,first_failure=None,prefix_verified=True,
        checks={'strict_Yield_power':False},duration_s=95.,terminal_latched=False,final_mode='Track',**kw)

def test_new_accounting_is_opt_in_and_initial_budgets_unchanged():
    new,old=GravityProximalConfig(),EnhancedConfig()
    assert old.controller_accounting=='actuator_work' and new.controller_accounting=='gravity_settled'
    assert new.b_E0_J==old.b_E0_J==3. and new.b_E_cap_J==old.b_E_cap_J==8.
    assert new.B_H0_J==new.H_cap_J==new.B_target_J==.008
    assert new.no_contact_dwell_s==.3 and new.transfer_rate_J_s==.003
    assert new.human_body=='link4' and new.force_amplitude_N==0 and new.circle_scale==5

def test_healthy_observation_accepts_real_horizon_without_E_latch(tmp_path):
    (tmp_path/'rounds.json').write_text(json.dumps([{'actual_gate_pass':True}]*3))
    result=protocol_summary(tmp_path,raw(),GravityProximalConfig(),False)
    assert result['protocol_completed'] and result['passed'] and not result['terminal_latched']
    assert result['final_mode']=='Track' and not result['E_terminal_required']

@pytest.mark.parametrize('failed,actual,seconds',[(True,3,95.),(False,2,95.),(False,3,50.)])
def test_no_full_claim_for_failure_incomplete_rounds_or_short_horizon(tmp_path,failed,actual,seconds):
    (tmp_path/'rounds.json').write_text(json.dumps([{'actual_gate_pass':True}]*actual))
    record=raw();record.update(first_failure='native refusal' if failed else None,duration_s=seconds)
    result=protocol_summary(tmp_path,record,GravityProximalConfig(),False)
    assert not result['passed'] and not result['protocol_completed']

def test_verified_component_is_never_labeled_completed_full_demo(tmp_path):
    (tmp_path/'rounds.json').write_text('[]')
    result=protocol_summary(tmp_path,raw(),GravityProximalConfig(episode_names=()),True)
    assert result['passed'] and result['component'] and not result['completed']

def test_legacy_comparison_metadata_does_not_claim_gravity_settlement(tmp_path):
    result=protocol_summary(tmp_path,raw(),GravityProximalConfig(
        controller_accounting='actuator_work',episode_names=()),True)
    assert result['controller_accounting']=='actuator_work'
    assert 'no gravitational exchange' in result['gravity_settlement_scope']
