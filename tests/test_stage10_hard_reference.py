from pathlib import Path

from kuka_table_sim.stage10_hard_reference import run


def test_archived_zero_human_bank_remains_genuine_hard_conflict_with_unchanged_zero_gradient(tmp_path):
    source=Path('tests/fixtures/stage6_lexicographic/BH0/problem.npz').read_bytes()
    result=run(tmp_path/'reference')
    assert result['passed'] and result['solver_status']=='hard_affine_infeasible'
    assert result['first_human_debit_J']==1.2572652916805338e-6
    assert result['first_human_torque_gradient_max_J_Nm']==0.
    assert result['first_human_row_tolerance_J']==1e-10
    assert result['coarse_conflict_groups']==[['account_prefix']]
    assert result['actuator_slew_only']['feasible']
    assert Path('tests/fixtures/stage6_lexicographic/BH0/problem.npz').read_bytes()==source
