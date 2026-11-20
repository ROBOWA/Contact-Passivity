"""Freeze A's current three-push recipe and merge only verified C field code.

All writes stay in C-owned staging. A's branch, live run and archived inputs
are read-only. Conflicted files are recorded for explicit review, never run.
"""
import hashlib
import io
import json
from pathlib import Path
import re
import shutil
import subprocess
import tarfile

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a'
A=Path('/Users/carl/code/contactPassivity/results/worktrees/track-failure')
RECIPE=A/'results/track-failure/outputs/stage11_three_pushes_updated_09ce00a'
A_HEAD='09ce00a528a7f326b489e076f538d1dd352319ed'
BASE='7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96'
C_FIELD='ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3'
C_START='96b194b383f41f57c69d4890f9d18feec32a8c90'


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def git(*args):return subprocess.check_output(['git',*args],cwd=ROOT)
def blob(ref,name):return git('show',f'{ref}:{name}')
def write(p,value):p.write_text(json.dumps(value,indent=2)+'\n')


def resolve():
    replacements={
      'dual_fast_step.py':[
        '    task_dissipation_credit: bool = False\n    task_credit_in_run: bool = False\n    force_field_config: ForceFieldConfig = ForceFieldConfig()\n',
        "                           if self.controller_accounting=='gravity_settled' or cfg.force_field.enabled else None),\n                          cfg.native_force_upper_advisory and self.sim_truth,\n                          self.task_dissipation_credit,self.task_credit_in_run,cfg.force_field)\n"],
      'recovery_certificate.py':[
        "             if snapshot.controller_accounting=='gravity_settled' or self._prefix_replay.limits.force_field.enabled else None),\n            self._prefix_replay.limits.native_force_upper_advisory,\n            self._prefix_replay.task_dissipation_credit,self._prefix_replay.task_credit_in_run,\n            self._prefix_replay.limits.force_field)\n",
        "    from .force_field import canonical\n    objectives=[]\n    for k,encoded in enumerate(cert.objective_records[cursor:cursor+prefix]):\n        record=json.loads(encoded)\n        if record['field']['active']:\n            raise ValueError('active force-field prefix requires fresh post-payment optimization')\n        record['snapshot_sha256']=snapshot_signature(snapshots[k])\n        objectives.append(canonical(record))\n    return ExactRecoveryCertificate(failure is None,failure,identity,snapshots,\n"],
      'stage13_study.py':[
        "        native_force_upper_advisory=a.contact_policy_fixes or a.c_force_field or a.c_full_3d,\n        contact_governor=a.contact_policy_fixes or a.c_force_field or a.c_full_3d,\n        task_dissipation_credit=a.task_dissipation_credit or a.task_credit_in_run,\n        task_credit_in_run=a.task_credit_in_run,task_credit_period_s=a.task_credit_period_s,\n        nominal_block_steps=a.nominal_block_steps,\n        c_full_3d=a.c_full_3d,force_field=ForceFieldConfig(enabled=a.c_force_field),\n"]}
    manifest=json.loads((OUT/'PORT_PREPARATION.json').read_text())
    assert {Path(n).name for n in manifest['conflicts']}==set(replacements)
    for name in manifest['conflicts']:
        p=OUT/'execution'/name;s=p.read_text();parts=list(re.finditer(r'^<<<<<<<[^\n]*\n.*?^>>>>>>>[^\n]*\n',s,re.M|re.S))
        values=replacements[Path(name).name];assert len(parts)==len(values),(name,len(parts))
        for match,value in reversed(list(zip(parts,values))):s=s[:match.start()]+value+s[match.end():]
        assert '<<<<<<<' not in s;p.write_text(s)
        manifest['changes'][name].update(status='reviewed union: retain A credit identities/flags plus C field identity/objective',merged_sha256=sha(p))
    manifest['resolved_conflicts']=manifest.pop('conflicts');manifest['conflicts']=[]
    write(OUT/'PORT_PREPARATION.json',manifest)
    print('Resolved only documented credit/field union conflicts')


def main():
    assert Path.cwd()==ROOT and git('branch','--show-current').decode().strip()=='track/compliance'
    assert git('-C',str(A),'rev-parse','HEAD').decode().strip()==A_HEAD
    assert not git('-C',str(A),'status','--porcelain').strip()
    scenario=json.loads((RECIPE/'scenario.json').read_text());assert scenario['source_commit']==A_HEAD
    for name,expected in scenario['executed_source_sha256'].items():
        assert hashlib.sha256(blob(A_HEAD,name)).hexdigest()==expected,name
        assert sha(RECIPE/'executed_sources'/Path(name).name)==expected,name
    OUT.mkdir(exist_ok=False);frozen=OUT/'frozen_A_recipe';frozen.mkdir()
    for name in ['run_scenario.py','scenario.json']:
        before=sha(RECIPE/name);shutil.copyfile(RECIPE/name,frozen/name)
        assert sha(RECIPE/name)==sha(frozen/name)==before
    inputs=OUT/'inputs';inputs.mkdir();archive=inputs/'archive';archive.mkdir()
    for name in ['config.json','inputs.json','rounds.json','initial.npz','native_model.mjb']:
        source=RECIPE/'provenance'/('original_'+name);before=sha(source)
        shutil.copyfile(source,archive/name);assert sha(source)==sha(archive/name)==before
    assert sha(archive/'config.json')==scenario['original_config_sha256']
    assert sha(archive/'inputs.json')==scenario['original_input_sha256']
    assert sha(archive/'initial.npz')==scenario['original_initial_sha256']
    execution=OUT/'execution';execution.mkdir()
    tar=git('archive','--format=tar',A_HEAD,'kuka_table_sim','assets')
    with tarfile.open(fileobj=io.BytesIO(tar)) as t:t.extractall(execution,filter='data')
    versions=OUT/'source_versions';versions.mkdir();conflicts=[];changes={}
    names=git('diff','--name-only',BASE,C_FIELD,'--','kuka_table_sim').decode().splitlines()
    for name in names:
        target=execution/name;folder=versions/Path(name).name;folder.mkdir()
        c=blob(C_FIELD,name);(folder/'C.py').write_bytes(c)
        try:base=blob(BASE,name)
        except subprocess.CalledProcessError:base=b''
        try:a=blob(A_HEAD,name)
        except subprocess.CalledProcessError:a=b''
        (folder/'BASE.py').write_bytes(base);(folder/'A.py').write_bytes(a)
        if not base and not a:merged=c;status='C-added'
        else:
            result=subprocess.run(['git','merge-file','-p',str(folder/'A.py'),str(folder/'BASE.py'),str(folder/'C.py')],capture_output=True)
            # git merge-file returns the NUMBER of conflict regions (up to127).
            assert 0<=result.returncode<128,result.stderr.decode()
            merged=result.stdout;status='clean three-way' if result.returncode==0 else 'CONFLICT'
            if result.returncode:conflicts.append(name)
        target.write_bytes(merged)
        changes[name]=dict(status=status,BASE_sha256=hashlib.sha256(base).hexdigest(),A_sha256=hashlib.sha256(a).hexdigest(),C_sha256=hashlib.sha256(c).hexdigest(),merged_sha256=sha(target))
    write(OUT/'PORT_PREPARATION.json',dict(A_head=A_HEAD,C_start=C_START,C_field=C_FIELD,common_base=BASE,
        A_recipe_path=str(RECIPE),frozen_recipe_sha256={p.name:sha(p) for p in frozen.iterdir()},
        frozen_inputs_sha256={p.name:sha(p) for p in archive.iterdir()},changes=changes,conflicts=conflicts,
        scope='A current plant/runtime/solver/credit policies plus only verified C field delta; resolve conflicts preserving both'))
    print(json.dumps(dict(execution=str(execution),changed_files=len(names),conflicts=conflicts),indent=2))
    resolve()


if __name__=='__main__':main()
