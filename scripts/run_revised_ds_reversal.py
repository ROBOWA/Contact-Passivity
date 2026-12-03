"""One predeclared matched/low-k pair for real reversed-slip FF coverage."""
from pathlib import Path
import argparse,hashlib,json,os,copy
import numpy as np
from kuka_table_sim.revised_ds_experiment import run_one,summary,plot,write,sha,ROOT

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    c=json.loads(a.config.read_text());a.out.mkdir(parents=True,exist_ok=False);write(a.out/'CONFIG.json',c)
    force=(8.*np.array([1.,-1.,0.])/np.sqrt(2)).tolist()
    cases=[dict(id='reverse8N_'+tag,k_N_m=c['km_N_m']*scale,c_Ns_m=c['cm_Ns_m'],freeze_beta=False,
        events=[dict(onset=11.,rise=.3,hold=1.,release=.3,force=force)]) for tag,scale in [('matched',1.),('stiffness_minus30',.7)]]
    write(a.out/'PLAN.json',dict(reason='Primary1.5Nopposingforce did not reverse actualtoolmotion; fixed8Npair adds actualreversalcoverage, no gain/model/limit changes',
        pre_data_static_evidence='docs/revised_ds_20261203/REVERSAL_STATIC_PLAN.json',scenarios=cases,cold_start=True,physical_guard='sameunchanged all-native limits; no retry'))
    refs=ROOT/'results/track-compliance/outputs/revised_rss_ds_20261203/matrix_attempt03/SOURCE.json';source=json.loads(refs.read_text())
    for name,digest in source['source_files'].items():assert sha(ROOT/name)==digest,name
    source=copy.deepcopy(source);source.update(pid=os.getpid(),argv=os.sys.argv,extra_runner_sha256=sha(__file__),reference_source_sha256=sha(refs))
    write(a.out/'SOURCE.json',source);results=[];dirs=[]
    for s in cases:
        print('START',s['id'],flush=True);out=a.out/s['id'];r=run_one(c,s,out);r['metrics']=summary(c,s,out);results.append(r);dirs.append(out)
        write(a.out/'RESULTS.json',results);print('CLOSED',s['id'],r['status'],r['native_intervals'],flush=True)
    plot(c,dirs,a.out)
    write(a.out/'MANIFEST.json',dict(files=[dict(path=str(q.relative_to(a.out)),bytes=q.stat().st_size,sha256=sha(q)) for q in sorted(a.out.rglob('*')) if q.is_file() and q.name!='MANIFEST.json']))
if __name__=='__main__':main()
