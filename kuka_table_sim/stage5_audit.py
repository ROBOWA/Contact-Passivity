"""Read-only independent Stage5 artifact checks; never executes robot dynamics."""
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np

BASE='e2cce534871ed9eff351373757255886e32cd224'
def digest(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def read(path):return json.loads(Path(path).read_text())
def check(root,screen):
 root=Path(root);screen=Path(screen);checks=[];rows=[]
 def require(name,value):
  checks.append(dict(name=name,passed=bool(value)))
  if not value:raise AssertionError(name)
 comparison=read(root/'canonical_comparison.json')
 require('accepted_main_all_50_physical_arrays_byte_identical',comparison['all_physical_arrays_byte_identical'] and comparison['array_count']==50)
 require('accepted_main_config_and_runner_unchanged',comparison['same_default_config'] and comparison['executed_runner_AST_same'])
 for parent in ('applied','applied_supplemental'):
  for path in sorted((root/parent).glob('*/summary.json')):
   d=read(path);row={k:d.get(k) for k in ('case_id','evidence_kind','body','local_m','direction_world','magnitude_N','phase_rad','outcome','first_failure','first_unexpected_failure','solver_status_counts','activated_hard_rows','activated_soft_rows','weighted_normalized_slack_peak','initial_reserves_J','initial_balances_J','final_balances_J','final_mode','terminal_latched','metrics','wall_s','artifact_dir')}
   row['reserve_comparison']=dict(predicted_J=None,realized_max_prefix_J=None,error_J=None,scope='N/A: actual Track prefix or pre-admission halt does not realize the initial hypothetical Brake trajectory')
   row['accepted_controller_base_SHA']=BASE;row['config_path']=str(path.parent/'config.json');row['starting_state_sha256']=digest(path.parent/'initial.npz')
   with np.load(path.parent/'physical_log.npz') as z:
    n=len(z['t']) if 't' in z else 0;require(d['case_id']+':recorded_native_count',n==d['metrics']['native_rows'])
    if d['outcome']=='pass':
     require(d['case_id']+':physical_rows_exist',n>0)
     require(d['case_id']+':both_actual_floors',min(z['b_E'].min(),z['B_H'].min())>=-1e-10)
     require(d['case_id']+':ledger_closure',abs(z['ledger_error']).max()<1e-10)
     require(d['case_id']+':independent_point_power',abs(z['power_identity_error']).max()<1e-10)
     require(d['case_id']+':native_replay_parity',d['metrics']['raw_alignment'] and d['metrics']['original_verifier_vs_actual_debit_error_J']==0)
     if d['case_id'] in ('strong_opposing_forearm','both_below','H_below','E_above','hard_injected','timeout_injected','verifier_reject_injected'):
      require(d['case_id']+':entire_initial_common_suffix_applied',n==2581*4)
      realized=np.maximum(0.,(np.asarray(d['initial_balances_J'])-np.stack([z['b_E'],z['B_H']],axis=1)).max(axis=0))
      predicted=np.asarray(d['initial_reserves_J']);error=realized-predicted
      require(d['case_id']+':same_trajectory_paired_reserve_error',abs(error).max()<1e-10)
      row['reserve_comparison']=dict(predicted_J=predicted.tolist(),realized_max_prefix_J=realized.tolist(),error_J=error.tolist(),scope='ENTIRE initial admitted common suffix actually applied, same trajectory including delay/Brake/Yield and caps; max prefixes include zero')
     if d['metrics']['max_positive_Yield_pH_W'] is not None:
      require(d['case_id']+':fixed_Yield_positive_power',d['metrics']['max_positive_Yield_pH_W']<=1e-7)
    else:
     require(d['case_id']+':explicit_pre_admission_halt',n==0 and d['first_failure']['stage']=='initial_common_backup')
     row['metrics']={k:(None if k.startswith(('min_','max_positive_Yield','positive_Yield','original_verifier','track_','Yield_','Fn_')) else v) for k,v in row['metrics'].items()}
     row['assessment_scope']='No actual applied steps; numeric zeros from empty arrays are N/A, not validation evidence.'
   row['physical_log_bytes']=(path.parent/'physical_log.npz').stat().st_size;row['physical_log_sha256']=digest(path.parent/'physical_log.npz');rows.append(row)
 require('applied_24_unique_rows',len(rows)==24 and len({r['case_id'] for r in rows})==24)
 require('applied_expected_20_finite_4_halts',sum(r['outcome']=='pass' for r in rows)==20)
 sc=read(screen/'audit.json');require('screen_62_rows',sc['rows']==62)
 require('screen_independent_work_crosscheck',sc['max_power_crosscheck_error_W']<1e-10 and sc['max_settlement_replay_error_J']==0)
 require('screen_two_actual_massive_first_physical_failures',sum('massive' in r['case'] for r in sc['first_native_failures'])==2)
 failure=read(root/'failure_categories.json');cats={r['case']:r for r in failure['cases']}
 require('late_numerical_failure_not_hard_conflict',cats['late_level2_nonconvergence']['original_hard_feasible'])
 require('BH0_genuine_account_conflict',not cats['genuine_BH0_first_prefix']['original_hard_feasible'] and cats['genuine_BH0_first_prefix']['first_human_gradient_J_Nm']==0)
 recovery=read(root/'main_config_recovery_final/summary.json')['cases']
 require('four_main_parameter_recovery_boundaries_pass',len(recovery)==4 and all(r['outcome']=='pass' for r in recovery))
 for r in recovery:
  require(r['case_id']+':both_floors_and_Yield_power',min(r['minimum_balances_J'])>=0 and r['max_positive_Yield_pH_W']<=1e-7 and r['ledger_closure_max_J']<1e-10)
 require('full_legacy_recovery_reproduction',read(root/'canonical_recovery/summary.json')['all_completed'])
 require('nominal_canonical_reproductions',all(read(root/p/'summary.json')['passed'] for p in ('canonical_ledgers','canonical_circle','canonical_continuous')))
 return dict(accepted_base_commit=BASE,scope='artifact consistency and sampled numerical evidence only; screening is not applied supervision or a uniform theorem',checks=checks,passed=True,applied_rows=rows,recovery_rows=recovery,screen_audit_path=str(screen/'audit.json'),failure_categories_path=str(root/'failure_categories.json'))
def main(argv=None):
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,default=Path('results/stage5_boundaries_20261118'));p.add_argument('--screen',type=Path,default=Path('results/stage5-direct-screen-grid-20261118'));p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
 d=check(a.root,a.screen);a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(d,indent=2)+'\n');print(json.dumps(dict(passed=d['passed'],checks=len(d['checks']),applied_rows=len(d['applied_rows']),out=str(a.out))))
if __name__=='__main__':raise SystemExit(main())
