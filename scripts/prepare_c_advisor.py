"""C-owned repaired A435 + verified C field freeze; no other-worktree writes."""
from pathlib import Path
import hashlib,json,shutil,subprocess,ast
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes'
OLD=OUT.parent/'three_pushes_A09ce00a'
A='e435384d740395e9ca256a33872ae20e25ca9b33'
BASE='09ce00a528a7f326b489e076f538d1dd352319ed'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def git(*a):return subprocess.check_output(['git',*a],cwd=ROOT)
def main():
 assert Path.cwd()==ROOT and git('branch','--show-current').decode().strip()=='track/compliance'
 target=OUT/'execution';target.mkdir(exist_ok=False)
 shutil.copytree(OLD/'execution_v2/kuka_table_sim',target/'kuka_table_sim')
 shutil.copytree(OLD/'execution/assets',target/'assets')
 version=OUT/'source_versions';version.mkdir()
 name='kuka_table_sim/recover_reference.py';ours=target/name
 (version/'A09ce.py').write_bytes(git('show',BASE+':'+name));(version/'Ae435.py').write_bytes(git('show',A+':'+name));(version/'C09ce.py').write_bytes(ours.read_bytes())
 result=subprocess.run(['git','merge-file','-p',str(version/'Ae435.py'),str(version/'A09ce.py'),str(version/'C09ce.py')],capture_output=True)
 assert 0<=result.returncode<128
 text=result.stdout.decode()
 if result.returncode:
  import re
  matches=list(re.finditer(r'^<<<<<<<[^\n]*\n.*?^>>>>>>>[^\n]*\n',text,re.M|re.S));assert len(matches)==1
  h=matches[0].group();print(h)
  a=h.split('=======\n')[0].split('\n',1)[1]
  c=h.split('=======\n')[1].rsplit('\n>>>>>>>',1)[0]
  assert "force_field_config" in c and '_recover_contact_governor' in a
  text=text[:matches[0].start()]+"        if hasattr(previous,'force_field_config'):\n            obj.force_field_config=previous.force_field_config\n"+a+text[matches[0].end():]
 assert '<<<<<<<' not in text;ours.write_text(text)
 for x in (target/'kuka_table_sim').glob('*.py'):ast.parse(x.read_text())
 inputs=OUT/'inputs';inputs.mkdir();shutil.copytree(OLD/'inputs/archive',inputs/'original')
 aref=Path('/Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_advisor_continuous_20261120')
 reference=OUT/'A_reference';reference.mkdir()
 for n in ['PROTOCOL.md','candidate_02/scenario.json','candidate_02/SOURCE_COMMIT.json','candidate_02/run_scenario.py','diagnostic_01b/scenario.json']:
  source=aref/n
  if source.exists():d=reference/n;d.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(source,d)
 manifest=dict(A_repair_commit=A,base_A=BASE,C_field_commit='ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3',C_start=git('rev-parse','HEAD').decode().strip(),source_sha256={'kuka_table_sim/'+x.name:sha(x) for x in sorted((target/'kuka_table_sim').glob('*.py'))},inputs_sha256={x.name:sha(x) for x in sorted((inputs/'original').iterdir())},merge_scope='A e435 contact-governor recovery repair plus existing verified C field config copy; all other prior A09ce+C package bytes unchanged')
 (OUT/'SOURCE.json').write_text(json.dumps(manifest,indent=2)+'\n')
 diff=git('diff','--no-index','--',str(version/'Ae435.py'),str(ours)) if False else subprocess.run(['git','diff','--no-index','--',str(version/'Ae435.py'),str(ours)],capture_output=True).stdout
 (version/'C_on_e435_recover.patch').write_bytes(diff)
 print('Prepared',target,len(manifest['source_sha256']),'modules')
if __name__=='__main__':main()
