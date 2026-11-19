"""Recheck the archived genuine BH=0 hard conflict without any simulation.

This separately labeled historical matrix fixture is not a fresh200mm run or
an applied controller. It preserves the original zero first-prefix torque
gradient and unavoidable1.257265microJ outgoing debit, distinguishing genuine
hard infeasibility from numerical solve failure and nonlinear rejection.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from time import perf_counter

import numpy as np

from .continuous_demo import write
from .stage5_feasibility import load_problem,diagnose_hard_rows,replay_saved_qp


def run(out,fixture=Path('tests/fixtures/stage6_lexicographic/BH0')):
    out,fixture=Path(out),Path(fixture);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    problem,qp,metadata=load_problem(fixture)
    hashes={name:hashlib.sha256((fixture/name).read_bytes()).hexdigest() for name in ('problem.npz','problem.json')}
    for name in hashes:shutil.copyfile(fixture/name,out/name)
    diagnostic=diagnose_hard_rows(problem);result=replay_saved_qp(fixture)
    write(out/'diagnostic.json',diagnostic)
    index=problem.hard_names.index('energy_J:1')
    canonical=Path(metadata['metadata']['source_summary']);root=canonical.parent.parent/'summary.json'
    physical=json.loads(root.read_text()).get('fixture') if root.exists() else None
    summary=dict(passed=not result.solved and result.status=='hard_affine_infeasible'
        and diagnostic['original_hard_problem']['feasible'] is False,
        evidence_kind='archived hard-row matrix reference, not new200mm applied experiment',
        fixture=str(fixture.resolve()),fixture_sha256=hashes,
        historical_source_summary=str(canonical),historical_physical_sample=physical,
        first_human_debit_J=-float(problem.hard_upper[index]),
        first_human_torque_gradient_max_J_Nm=float(abs(problem.hard_A[index]).max()),
        first_human_row_tolerance_J=float(problem.hard_tolerances[index]),
        solver_status=result.status,hard_affine_feasible=diagnostic['original_hard_problem']['feasible'],
        phase_one=diagnostic['phase_one'],
        coarse_conflict_groups=diagnostic['coarse_minimal_infeasible_group_sets'],
        constant_inconsistent_rows=diagnostic['constant_inconsistent_rows'],
        actuator_slew_only=next(r for r in diagnostic['group_subsets'] if r['groups']==['actuator_slew']),
        no_simulation_or_initial_state_modification=True,
        original_metadata=metadata['metadata'],wall_seconds=perf_counter()-began,
        interpretation='The account_prefix group alone conflicts at this archived sampled input/state. Soft shaping slack cannot alter the physical floor; no universal physical-impossibility or hardware guarantee follows.')
    write(out/'summary.json',summary)
    return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--fixture',type=Path,default=Path('tests/fixtures/stage6_lexicographic/BH0'));a=p.parse_args(argv)
    r=run(a.out,a.fixture)
    print(json.dumps({k:r[k] for k in ('passed','solver_status','first_human_debit_J',
        'first_human_torque_gradient_max_J_Nm','coarse_conflict_groups','wall_seconds')}),flush=True)


if __name__=='__main__':main()
