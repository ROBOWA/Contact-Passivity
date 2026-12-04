from pathlib import Path
import subprocess,concurrent.futures,time,json,os,gzip,hashlib,shutil
J=Path(__file__).resolve().parent;PIN=json.loads((J/'SOURCE_PIN.json').read_text());env=os.environ.copy()
for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','VECLIB_MAXIMUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS']:env[k]='1'
env['PYTHONDONTWRITEBYTECODE']='1'
def one(speed):
    if shutil.disk_usage(J).free<400_000_000:raise RuntimeError('insufficient storage for a fresh sphere trial')
    d=J/f'speed_{speed}';d.mkdir();args=['/Users/carl/code/contactPassivity/.venv/bin/python','-B',str(J/'run_sphere.py'),'--speed-mm-s',str(speed),'--settings',str(J/'settings.toml'),'--duration','11','--alpha-h','.005','--human-cbf-r2','0','--out',str(d/'run')]
    (d/'COMMAND.json').write_text(json.dumps({'argv':args,'cwd':PIN['root'],'threads':1},indent=2)+'\n');t=time.perf_counter();print('SPHERE_START',speed,str(d/'run'),flush=True)
    with (d/'stdout.log').open('w') as out,(d/'stderr.log').open('w') as err:r=subprocess.run(args,cwd=PIN['root'],env=env,stdout=out,stderr=err)
    receipt={'speed_mm_s':speed,'exit_code':r.returncode,'wall_s':time.perf_counter()-t,'run':str(d/'run')}
    if (d/'run/RESULT.json').exists():
        v=json.loads((d/'run/RESULT.json').read_text());receipt.update(status=v['status'],end_s=v['actual_sim_s'],stop=v['failure']['message'] if v['failure'] else None,events=v['events'])
    compressed=[]
    for p in (d/'run').glob('*.json'):
        if p.stat().st_size>1_000_000:
            raw=p.read_bytes();blob=gzip.compress(raw,compresslevel=5,mtime=0);assert gzip.decompress(blob)==raw;target=p.with_suffix('.json.gz');target.write_bytes(blob)
            compressed.append({'path':p.name,'raw_bytes':len(raw),'raw_sha256':hashlib.sha256(raw).hexdigest(),'gzip_bytes':len(blob),'gzip_sha256':hashlib.sha256(blob).hexdigest()});p.unlink()
    (d/'COMPRESSION.json').write_text(json.dumps(compressed,indent=2)+'\n');(d/'PROCESS.json').write_text(json.dumps(receipt,indent=2)+'\n');print('SPHERE_DONE',json.dumps(receipt,separators=(',',':')),flush=True);return receipt
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:cases=list(pool.map(one,[10,15,20]))
(J/'PROCESSES.json').write_text(json.dumps(cases,indent=2)+'\n')
