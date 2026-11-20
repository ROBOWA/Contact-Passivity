"""Verify frozen source, initial/policy matching, actual tables and old artifacts."""
import csv
import hashlib
import importlib.metadata
import json
from pathlib import Path
import subprocess
import sys
import mujoco
import numpy as np
from scripts.audit_c_three_push import OUT,ROOT,read,write
from kuka_table_sim.dual_fast_step import model_signature


def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def main():
    frozen=read(OUT/'EXECUTION_SOURCE_v2.json')
    for n,h in frozen['source_sha256'].items():assert sha(OUT/'execution_v2'/n)==h,n
    for n,h in frozen['source_sha256'].items():
        if n.startswith('kuka_table_sim/'):
            assert sha(OUT/'runs/ON_v2/executed_sources'/Path(n).name)==h
            assert sha(OUT/'execution'/n)==h
    reused=read(OUT/'OFF_REUSE.json')
    for n,r in reused['copied_files'].items():assert sha(OUT/'runs/OFF'/n)==r['sha256']
    selected={'OFF':OUT/'runs/OFF/run','ON':OUT/'runs/ON_v2/run'}
    cfg={a:read(p/'config.json')['config'] for a,p in selected.items()}
    differences={k:[cfg['OFF'][k],cfg['ON'][k]] for k in cfg['OFF'].keys()&cfg['ON'].keys() if cfg['OFF'][k]!=cfg['ON'][k]}
    assert set(differences)<= {'component_anchor_path'},differences
    initial={a:dict(np.load(p/'initial.npz',allow_pickle=False)) for a,p in selected.items()}
    initial_equal={k:bool(np.array_equal(initial['OFF'][k],initial['ON'][k])) for k in initial['OFF'].keys()&initial['ON'].keys() if k!='controller_blob'}
    assert all(initial_equal.values()),initial_equal
    model={a:model_signature(mujoco.MjModel.from_binary_path(str(p/'native_model.mjb'))) for a,p in selected.items()};assert model['OFF']==model['ON']
    m=read(OUT/'METRICS.json');native={a:dict(np.load(p/'physical_log.npz',allow_pickle=False)) for a,p in selected.items()}
    partial=read(OUT/'MEDIUM_CHECKPOINT_READBACK.json');N=partial['native_rows']
    for k,h in partial['prefix_sha256'].items():assert hashlib.sha256(native['ON'][k][:N].astype(partial['prefix_dtypes'][k]).tobytes()).hexdigest()==h,k
    errors=[];csvrows=list(csv.DictReader((OUT/'TABLE.csv').open()))
    for row in csvrows:
        a=native[row['arm']];z=next(p for p in m['arms'][row['arm']]['pushes'] if p['name']==row['push']);start,end=z['start_s'],z['protocol_end_s']
        use=(a['t']>=start-1e-9)&(a['t']<end-1e-9);norm=np.sqrt(np.sum(a['human_force']*a['human_force'],axis=1));active=use&(norm>1e-6)
        travel=float(np.sum(np.sum(a['human_force'][active]*a['human_velocity'][active],axis=1)/norm[active])*.25)
        errors.append(abs(travel-float(row['signed_travel_mm'])));assert errors[-1]<1e-10
        assert float(norm[use].max())==float(row['force_peak_N'])
        assert float(active.sum()*.00025)==float(row['force_active_s'])
        assert z['complete_interaction'] and z['admission']['actual_gate_pass'] and z['admission']['actual_B_H_J']==.008
    original_counts={}
    for directory in ['behavior_pairs','s3_recontact_diagnosis']:
        base=OUT.parent/directory;manifest=read(base/'MANIFEST.json')
        for n,r in manifest['files'].items():assert sha(base/n)==r['sha256'],(directory,n)
        original_counts[directory]=len(manifest['files'])
    old_video=read(OUT.parent/'videos/MANIFEST.json');video_count=0
    for n,h in old_video['source_files_sha256'].items():assert sha(ROOT/n)==h,n;video_count+=1
    # The old rendering manifest may contain a separate complete artifact map.
    for n,r in old_video.get('files',{}).items():assert sha(OUT.parent/'videos'/n)==r['sha256'];video_count+=1
    original_counts['old_video_manifest_entries']=video_count
    common=[]
    for name,c in m['common_Track'].items():
        for arm in ['OFF','ON']:
            for mask,z in c['arms'][arm].items():
                common.append(dict(push=name,arm=arm,mask=mask,common_Track_s=c['common_Track_duration_s'],duration_s=z['duration_s'],signed_travel_mm=z['realized_force_direction_signed_travel_mm'],fixed_axis_mm=z['fixed_axis_displacement_mm'],target_RMS_mm_s=z['diagnostic_target_RMS_mm_s'],Fn_peak_N=z['peak_table_Fn_N']))
    with (OUT/'COMMON_TRACK.csv').open('w',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(common[0]));w.writeheader();w.writerows(common)
    assert subprocess.run(['git','merge-base','--is-ancestor','7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96','HEAD'],cwd=ROOT).returncode==0
    result=dict(status='PASS',frozen_execution_files=len(frozen['source_sha256']),all158_control_modules_unchanged_between_v1_v2=True,original_OFF_files=len(reused['copied_files']),initial_common_numeric_fields_equal=initial_equal,config_path_only_differences=differences,model_signatures=model,source_field_module_sha256=sha(OUT/'execution_v2/kuka_table_sim/force_field.py'),partial_actual_prefix_preserved_native_rows=N,independent_signed_travel_max_error_mm=max(errors),original_artifacts_unchanged=original_counts,actual_active_field_commands=m['arms']['ON']['actual_active_field_candidates'],versions={name:importlib.metadata.version(name) for name in ['mujoco','numpy','scipy','osqp','Pillow']},python=sys.version,scope='actual161600/163244 native rows; rejected proposals and failed future recovery candidates excluded from motion/work; no extra closed-loop run')
    write(OUT/'VALIDATION.json',result);print(json.dumps(result,indent=2))


if __name__=='__main__':main()
