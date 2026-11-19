"""Bounded independent actual native subprocess grid; one trial per case."""
import argparse
from concurrent.futures import ThreadPoolExecutor,as_completed
import json
import os
from pathlib import Path
import subprocess
import sys
from time import perf_counter


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('--plan',type=Path,default=Path('results/stage13_site_direction_20261119/plan.json'))
    p.add_argument('--workers',type=int,default=3);p.add_argument('--exclude',nargs='*',default=[]);a=p.parse_args(argv)
    if not 1<=a.workers<=4:p.error('1–4 bounded independent workers only')
    plan=json.loads(a.plan.read_text());cases=[c for c in plan['cases'] if c['case_id'] not in a.exclude]
    root=a.plan.parent;records=[];started=perf_counter()
    env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
    def worker(case):
        now=perf_counter();cid=case['case_id'];log=root/(cid+'.log')
        if Path(case['run_path']).exists() or log.exists():
            return dict(case_id=cid,not_started=True,reason='existing owned outputs preserved; no automatic rerun')
        with log.open('x') as stream:
            result=subprocess.run(['caffeinate','-i',sys.executable,'-u','-m','kuka_table_sim.stage13_study',
                '--plan',str(a.plan),'--case',cid],stdout=stream,stderr=subprocess.STDOUT,env=env)
        summary=Path(case['run_path'])/'summary.json'
        data=json.loads(summary.read_text()) if summary.exists() else {}
        return dict(case_id=cid,exit_code=result.returncode,wall_seconds=perf_counter()-now,
            summary_exists=summary.exists(),passed=data.get('passed'),first_failure=data.get('first_failure'),
            actual_duration_s=data.get('duration_s'),actual_H_guard=data.get('actual_H_guard_observed'),log=str(log.resolve()))
    with ThreadPoolExecutor(max_workers=a.workers) as pool:
        futures=[pool.submit(worker,c) for c in cases]
        for future in as_completed(futures):
            row=future.result();records.append(row)
            (root/'batch_checkpoint.json').write_text(json.dumps(dict(planned=[c['case_id'] for c in cases],
                exclude=a.exclude,workers=a.workers,completed=records,wall_seconds=perf_counter()-started),indent=2)+'\n')
            print(json.dumps(row),flush=True)
    (root/'batch_results.json').write_text(json.dumps(dict(plan=str(a.plan.resolve()),workers=a.workers,
        excluded=a.exclude,records=records,wall_seconds=perf_counter()-started,
        scope='one independent actually applied component per planned cell; failures retained, no parameter retry'),indent=2)+'\n')
    return 0


if __name__=='__main__':raise SystemExit(main())
