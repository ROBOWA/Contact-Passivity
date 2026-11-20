"""Bounded A-only experiment driver; copies historical inputs, never writes source.

Run with PYTHONPATH=. and the existing project venv. Each subprocess has a
wall-clock timeout; failed runs/logs remain evidence. No dependency installs.
"""
import argparse
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--historical',type=Path,default=Path('/Users/carl/code/contactPassivity/results/worktrees/kuka-dual-ledger-stage1-20261118/results/stage13_site_direction_20261119'))
    parser.add_argument('--cases',nargs='+',default=['S4_D2_P50','S4_D1','S3_D3'])
    parser.add_argument('--control',action='store_true');parser.add_argument('--maximum-s',type=float,default=3.)
    parser.add_argument('--jobs',type=int,default=3);parser.add_argument('--timeout',type=float,default=900.)
    a=parser.parse_args();root=Path.cwd().resolve()
    if root.name!='track-failure' or subprocess.check_output(['git','branch','--show-current'],text=True).strip()!='track/failure':
        raise ValueError('assigned A cwd/branch required')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    assets=out/'inputs';assets.mkdir();history=json.loads((a.historical/'plan.json').read_text())
    sources={};cases=[]
    def copy(p,dest):
        p=Path(p);shutil.copyfile(p,dest);sources[str(p)]={'sha256':sha(p),'copy':str(dest),'copy_sha256':sha(dest)}
    copy(history['shared_native_model'],assets/'native_model.mjb')
    copy(history['site_catalog'],assets/'sites.json')
    for cid in a.cases:
        c=next(dict(c) for c in history['cases'] if c['case_id']==cid)
        directory=assets/cid;directory.mkdir();anchor=Path(c['anchor'])
        copy(anchor,directory/'anchor.npz');copy(anchor.with_name('source.json'),directory/'source.json')
        c['anchor']=str(directory/'anchor.npz');c['run_path']=str(out/'runs'/cid);cases.append(c)
        for n in ['inputs.json','config.json','summary.json','initial.npz']:
            p=a.historical/'runs'/cid/n;sources[str(p)]={'sha256':sha(p)}
    plan=dict(history,cases=cases,site_catalog=str(assets/'sites.json'),shared_native_model=str(assets/'native_model.mjb'))
    plan_path=out/'plan.json';plan_path.write_text(json.dumps(plan,indent=2)+'\n')
    sources['HEAD']=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    sources['dirty_patch_sha256']=hashlib.sha256(subprocess.check_output(['git','diff','--binary','HEAD'])).hexdigest()
    (out/'sources.json').write_text(json.dumps(sources,indent=2)+'\n')
    (out/'runs').mkdir();(out/'logs').mkdir()
    def run(c):
        cid=c['case_id'];cmd=[sys.executable,'-B','-m','kuka_table_sim.stage13_study',
            '--plan',str(plan_path),'--case',cid,'--out',c['run_path'],
            '--tcp-speed-policy','old-enabled','--maximum-s',str(a.maximum_s)]
        if not a.control:cmd+=['--contact-policy-fixes']
        env=dict(os.environ,PYTHONPATH=str(root),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        result={'case':cid,'command':cmd,'cwd':str(root),'control':a.control,'timeout_s':a.timeout}
        with (out/'logs'/f'{cid}.log').open('w') as f:
            try:r=subprocess.run(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=a.timeout);result['exit_code']=r.returncode
            except subprocess.TimeoutExpired:result.update(exit_code=None,timed_out=True)
        print(json.dumps(result),flush=True);return result
    with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as pool:results=list(pool.map(run,cases))
    (out/'process_results.json').write_text(json.dumps(results,indent=2)+'\n')
    return int(any(r.get('exit_code')!=0 for r in results))
if __name__=='__main__':raise SystemExit(main())
