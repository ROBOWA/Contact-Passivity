from pathlib import Path
import sys,json,hashlib,importlib.util
HERE=Path(__file__).resolve().parent;PIN=json.loads((HERE/'SOURCE_PIN.json').read_text());ROOT=Path(PIN['root']);sys.path.insert(0,str(ROOT))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
for rel,v in PIN['C_files'].items():
    assert sha(v['copy'])==v['sha256']
    if rel in PIN['validated_source']['files']:assert v['sha256']==PIN['validated_source']['files'][rel],rel
for rel,h in PIN['canonical_hashes'].items():assert sha(ROOT/rel)==h
def frozen(name,rel):
    p=HERE/'vendor'/rel;spec=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(spec);sys.modules[name]=m;spec.loader.exec_module(m);return m
ds=frozen('kuka_table_sim.revised_normal_ds','kuka_table_sim/revised_normal_ds.py')
rt=frozen('kuka_table_sim.revised_ds_experiment','kuka_table_sim/revised_ds_experiment.py')
author=frozen('kuka_table_sim.amanhoud_rss2019','kuka_table_sim/amanhoud_rss2019.py')
sw=frozen('kuka_table_sim.sphere_wiping','kuka_table_sim/sphere_wiping.py')
clock=frozen('kuka_table_sim.sphere_common_hz','kuka_table_sim/sphere_common_hz.py')
CONFIG=json.loads((HERE/'vendor/configs/sphere_common_1000_500_20261203.json').read_text())
