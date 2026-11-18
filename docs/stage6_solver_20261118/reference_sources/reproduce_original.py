"""Run frozen accepted solver, never the edited live Stage6 solver."""
from pathlib import Path
from time import perf_counter
import importlib.util,sys,json,hashlib
import numpy as np
OUT=Path(__file__).resolve().parent
name='kuka_table_sim.dual_candidate_qp'
spec=importlib.util.spec_from_file_location(name,OUT/'dual_candidate_qp.py');old=importlib.util.module_from_spec(spec);sys.modules[name]=old;spec.loader.exec_module(old)
from kuka_table_sim.stage5_feasibility import replay_saved_qp,load_problem,diagnose_hard_rows
source=Path('results/stage5_boundaries_20261118')
reports=[]
for label,folder in [('late',source/'late_level2_reconstruction/problem_02'),('BH0',source/'bh0_hard_diagnostic')]:
 problem,qp,record=load_problem(folder);diagnostic=diagnose_hard_rows(problem)
 (OUT/(label+'_hard_diagnostic.json')).write_text(json.dumps(diagnostic,indent=2)+'\n')
 for cap in (30000,300000):
  t=perf_counter();r=replay_saved_qp(folder,max_iter=cap)
  report=dict(case=label,cap=cap,status=r.status,solved=r.solved,level1_optimum=r.level1_optimum,normalized_slack_cost=r.normalized_slack_cost,timings=r.timings,diagnostics=r.diagnostics,wall_s=perf_counter()-t,source=str(folder),source_npz_sha256=hashlib.sha256((folder/'problem.npz').read_bytes()).hexdigest(),hard_original_feasible=diagnostic['original_hard_problem']['feasible'],phaseI_objective=diagnostic['phase_one']['objective_normalized'])
  reports.append(report);print(label,cap,r.status,r.level1_optimum,flush=True)
(OUT/'saved_matrix_replays.json').write_text(json.dumps(reports,indent=2)+'\n')
# The same frozen solver is imported by the immutable accepted reconstruction.
spec=importlib.util.spec_from_file_location('kuka_table_sim._stage6_frozen_reconstruct',OUT/'stage5_reconstruct.py');driver=importlib.util.module_from_spec(spec);sys.modules[spec.name]=driver;spec.loader.exec_module(driver)
r=driver.reconstruct('results/stage4b-continuous-attempt6-20261118',OUT/'causal_reconstruction')
print('causal',r.get('reproduced_failure_time_s'),r.get('reproduced_reason'),r.get('total_seconds'),flush=True)
