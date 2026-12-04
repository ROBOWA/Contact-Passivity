from pathlib import Path
import os,json,subprocess,time,shutil
J=Path(__file__).resolve().parent;PIN=json.loads((J/'SOURCE_PIN.json').read_text());env=os.environ.copy()
for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','VECLIB_MAXIMUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS']:env[k]='1'
env['PYTHONDONTWRITEBYTECODE']='1';parent=J/'compressed_trials';parent.mkdir(exist_ok=False)
all=[]
for speed in [10,15,20]:
    if shutil.disk_usage(J).free<128_000_000:raise RuntimeError('storage reserve for compressed trial')
    d=parent/f'speed_{speed}';d.mkdir();args=['/Users/carl/code/contactPassivity/.venv/bin/python','-B',str(J/'run_sphere.py'),'--speed-mm-s',str(speed),'--settings',str(J/'settings.toml'),'--duration','11','--alpha-h','.005','--human-cbf-r2','0','--out',str(d/'run')]
    (d/'COMMAND.json').write_text(json.dumps({'argv':args,'cwd':PIN['root'],'threads':1,'logging':'lossless compressed stream, controller unchanged'},indent=2)+'\n');print('SPHERE_STREAM_START',speed,str(d/'run'),flush=True);t=time.perf_counter()
    with (d/'stdout.log').open('w') as out,(d/'stderr.log').open('w') as err:r=subprocess.run(args,cwd=PIN['root'],env=env,stdout=out,stderr=err)
    result={'speed_mm_s':speed,'exit_code':r.returncode,'process_wall_s':time.perf_counter()-t,'run':str(d/'run')}
    p=d/'run/RESULT.json'
    if p.exists():
        x=json.loads(p.read_text());result.update(end_s=x['actual_sim_s'],status=x['status'],failure=x['failure']['message'] if x['failure'] else None,events=x['events'])
    (d/'PROCESS.json').write_text(json.dumps(result,indent=2)+'\n');all.append(result);print('SPHERE_STREAM_DONE',json.dumps(result,separators=(',',':')),flush=True)
(J/'PROCESSES_STREAM.json').write_text(json.dumps(all,indent=2)+'\n')
