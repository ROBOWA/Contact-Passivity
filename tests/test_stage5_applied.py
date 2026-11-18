"""Stage5 adapter admission/actual native parity and packet transport semantics."""
from dataclasses import replace
import json
import numpy as np
import pytest
from kuka_table_sim.stage3_supervised_study import prepare_entry
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.dual_supervisor import SupervisorConfig,ReserveMessage
from kuka_table_sim.demo_supervision import clone_supervisor
from kuka_table_sim.stage5_applied import AppliedCase,PacketSupervisor,run_case

@pytest.fixture(scope='module')
def source():return prepare_entry()[:2]

def test_real_direct_force_applied_prefix_and_source_untouched(source,tmp_path):
 sim,entry=source;before=entry.signature()
 r=run_case(sim,entry,tmp_path/'direct',AppliedCase('direct',magnitude_N=.02,track_s=.006))
 assert r['outcome']=='pass',r['first_failure']
 assert r['metrics']['native_rows']==24 and r['metrics']['raw_alignment']
 assert r['metrics']['human_net_work_J']>0
 assert r['metrics']['min_BH_J']<.0042
 assert r['metrics']['power_identity_error_W']<1e-12
 assert r['metrics']['original_verifier_vs_actual_debit_error_J']==0
 assert entry.signature()==before
 assert HybridSnapshot.capture(sim,sim.power_observer.ledger.state.E_c,sim.data.qfrc_actuator,np.zeros(7)).signature()==entry.signature()

def test_both_raw_guards_controller_priority_and_actual_fixed_yield(source,tmp_path):
 sim,entry=source;r=run_case(sim,entry,tmp_path/'both',AppliedCase('both',magnitude_N=0.,budget_variant='both_below'))
 assert r['outcome']=='pass',r['first_failure']
 assert r['terminal_latched'] and r['final_mode']=='TerminalYield'
 first=next(e for e in r['events'] if e['kind']=='controller_guard_terminal_latch')
 assert first['both_near'] is True
 assert not any(e['kind']=='human_guard_brake' for e in r['events'])
 assert min(r['final_balances_J'])>0 and r['metrics']['max_positive_Yield_pH_W']==0
 assert r['metrics']['Yield_added_vector_deflection_m']==0

def test_packet_transport_override_survives_forecast_clone():
 manager=PacketSupervisor(SupervisorConfig(),packet_latency_s=.06)
 shadow=clone_supervisor(manager)
 message=ReserveMessage(1,.01,.01,.013,.1,.01,'known')
 shadow.schedule_reserve(message,.01)
 assert manager._queue==[]
 assert shadow._queue[0][3].available_at==pytest.approx(.07)
 assert shadow._queue[0][3].sampled_at==.01
 default=PacketSupervisor(SupervisorConfig());default.schedule_reserve(message,.01)
 assert default._queue[0][3].available_at==.013
