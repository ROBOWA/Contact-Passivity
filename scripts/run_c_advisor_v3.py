"""C advisor exploration/final runner on frozen repaired native A+C baseline."""
import argparse,copy,hashlib,json,os,sys,time,gc
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/track-compliance/outputs/force_field_v1/advisor_three_pushes'
EXEC=OUT/'execution';sys.path.insert(0,str(EXEC));sys.path.insert(1,str(ROOT))
from dataclasses import asdict,fields,replace
import mujoco,numpy as np
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.force_field import ForceFieldConfig
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.contact_governor import ContactGovernedCircle
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.paid_recovery import PaidRecovery,RecoveryConfig
from kuka_table_sim.oracle_physics import HumanPort,integration_state,restore_state
from kuka_table_sim.spring_hand import SmoothHandAnchor,QuinticAnchor
from kuka_table_sim.demo_hand_calibration import LinearAnchor
from kuka_table_sim.stage12_planar import table_plane
from kuka_table_sim.continuous_demo import write,state
from scripts.advisor_c_host import make_generator,run_all,finite,clone_context


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def jsonwrite(p,x):Path(p).write_text(json.dumps(finite(x),indent=2,allow_nan=False)+'\n')


def configure(recipe,output):
 old=json.loads((OUT/'inputs/original/config.json').read_text())['config']
 values={k:v for k,v in old.items() if k in {f.name for f in fields(GridConfig)}}
 for k in ['human_local','human_surface_normal_local','lambda_H','brake_durations_s','episode_names']:
  if k in values:values[k]=tuple(values[k])
 names=tuple(x['name'] for x in recipe['pushes'])
 values.update(controller_accounting='gravity_settled',Track_force_low_N=None,tool_speed_m_s=.2,
 native_force_upper_advisory=True,contact_governor=True,task_dissipation_credit=True,task_credit_in_run=True,
 task_credit_period_s=.25,finish_after_rounds=recipe.get('finish_after_rounds',False),maximum_s=recipe.get('maximum_s',15.),
 raw_checkpoint_period_s=recipe.get('raw_checkpoint_period_s',.25),include_yield_followup=False,episode_names=names,
 component_anchor_path=str(OUT/'inputs/original/initial.npz'),input_variant='C-selected-advisor-inputs-e435')
 for x in recipe['pushes']:values[x['name']+'_start_s']=x['start_s']
 values['force_field']=ForceFieldConfig(**recipe.get('field',{'enabled':True}))
 return GridConfig(**values)


def initializer(root):
 def initialize(c):
  entry=HybridSnapshot.load(OUT/'inputs/original/initial.npz');sim=entry.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=entry.previous
  sim.controller=ContactGovernedCircle.from_controller(sim.controller,float(sim.data.time));sim.controller.force_field_config=c.force_field
  hand=CompositeHand((),body=c.human_body,local=c.human_local)
  paid=PaidRecovery(RecoveryConfig(transfer_rate_J_s=c.transfer_rate_J_s,target_B_H_J=c.B_target_J,no_contact_dwell_s=c.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=c.eta_E_J,eta_H_J=c.eta_H_J))
  with np.load(OUT/'inputs/original/initial.npz') as z:bh=float(z['B_H'])
  ob=RuntimeContactLedger(sim,LedgerConfig(float(entry.energy),1.,bh,9.,.008,'gravity_settled',c.gravity_reference_z,native_force_upper_advisory=True,task_dissipation_credit=True,task_credit_in_run=True),paid,hand)
  sim.power_observer=ob;sim.disturbance=ob.human.apply
  root.mkdir(exist_ok=True);mujoco.mj_saveModel(sim.model,str(root/'native_model.mjb'),None)
  sim.initialization_scope='genuine frozen Stage11 captured admission; original controller/plant/previous torque/E/H; no later reset'
  sim.stage9_entry_metadata=dict(source=str(OUT/'inputs/original/initial.npz'),source_sha256=sha(OUT/'inputs/original/initial.npz'))
  return sim,hand
 return initialize


def episode_factory(recipe):
 byname={x['name']:x for x in recipe['pushes']}
 def episode(sim,name,c):
  spec=byname[name];d=mujoco.MjData(sim.model);restore_state(sim.model,d,integration_state(sim.model,sim.data));mujoco.mj_kinematics(sim.model,d);mujoco.mj_comPos(sim.model,d)
  plane=table_plane(sim.model,d);pi=np.asarray(plane['planar_projection_world']);port=HumanPort(sim.model,c.human_body,c.human_local);point,velocity,*_=port.sample(d,np.zeros(3))
  tangent=pi@velocity
  if np.linalg.norm(tangent)<1e-7:raise ValueError('declared tangent direction not identifiable at near-zero onset velocity')
  tangent=tangent/np.linalg.norm(tangent);kind=spec.get('direction','opposing')
  direction=(-tangent if kind=='opposing' else np.cross([0.,0.,1.],tangent) if kind=='sideways' else np.asarray(spec['direction_world'],float));direction=direction/np.linalg.norm(direction)
  K=float(spec.get('K',0));D=float(spec.get('D',0));rank=spec.get('rank','plane');projection=pi if rank=='plane' else np.outer(direction,direction) if rank=='direction' else np.eye(3)
  offset=float(spec.get('offset_m',0));initial=point+offset*direction
  ramp=float(spec.get('ramp_s',.3));hold=float(spec.get('hold_s',.5));duration=2*ramp+hold;start=float(d.time)+sim.timing.control_period
  speed=np.asarray(spec.get('anchor_velocity_world',[0.,0.,0.]),float)
  if spec.get('anchor_follow_nominal'):speed=pi@velocity
  if spec.get('anchor_kind')=='linear':anchor=LinearAnchor(initial,speed,start,duration)
  else:anchor=QuinticAnchor(initial,initial+np.asarray(spec.get('anchor_displacement_world',[0.,0.,0.])),start+float(spec.get('anchor_start_offset_s',0.)),float(spec.get('anchor_duration_s',duration)))
  hand=SmoothHandAnchor(anchor,K*projection,D*projection,start=start,ramp=ramp,hold=hold,body=port.body_name,local=port.local)
  record=dict(name=name,time_s=start,end_s=hand.end,installed_s=float(d.time),pending_install_delay_s=.001,body=port.body_name,local=port.local,point=point,velocity=velocity,K=K*projection,D=D*projection,ramp_s=ramp,hold_s=hold,release_s=ramp,anchor=initial,anchor_final=anchor.final,anchor_kind='linear' if spec.get('anchor_kind')=='linear' else 'quintic',anchor_duration_s=anchor.duration,anchor_transition_start_s=anchor.start,anchor_offset_world_m=initial-point,anchor_offset_direction_world=direction,nominal_tangent_world=tangent,input_spec=spec,input_policy='selected smooth measured-geometry finite hand; fixed exogenous coefficients and anchor after installation',**plane)
  print('C_INPUT',name,'native',start,'v_mm_s',(velocity*1000).tolist(),'direction',direction.tolist(),'K/D',K,D,flush=True)
  return hand,record
 return episode


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--recipe',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--clone-test',action='store_true');a=p.parse_args()
 assert Path.cwd()==ROOT
 import subprocess
 assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='track/compliance'
 recipe=json.loads(a.recipe.read_text());root=a.out.resolve();root.mkdir(parents=True,exist_ok=False);cfg=configure(recipe,root)
 manifest=json.loads((OUT/'SOURCE.json').read_text())
 for n,h in manifest['source_sha256'].items():assert sha(EXEC/n)==h,n
 jsonwrite(root/'RECIPE.json',recipe);jsonwrite(root/'INVOCATION.json',dict(recipe_sha256=sha(a.recipe),argv=sys.argv,source=manifest,host_sha256=sha(ROOT/'scripts/advisor_c_host.py'),runner_sha256=sha(__file__),seed=None,deterministic=True,python=sys.version))
 for filename in ['run_c_advisor_v3.py','advisor_c_host.py']:(root/filename).write_bytes((ROOT/'scripts'/filename).read_bytes())
 run_iter,source=make_generator();(root/'generated_host_engine.py').write_text(source);gc.disable()
 gen=run_iter(root/'run',cfg,initialize_fn=initializer(root),episode_factory=episode_factory(recipe))
 lastgc=-1.;lastprogress=-1.;check=False;saved=set()
 def observe(ctx):
  nonlocal lastgc,lastprogress,check
  now=float(ctx['sim'].data.time)
  if now-lastgc>=.1:gc.collect();lastgc=now
  if now-lastprogress>=.05:
   s=state(ctx['sim']);jsonwrite(root/'PROGRESS.json',dict(time_s=now,mode=ctx['manager'].mode.value,E_available_J=s.balances[0],H_mJ=s.B_H*1000,raw_threshold_mJ=None if ctx['manager'].theta_sw is None else ctx['manager'].theta_sw*1000,actual_native_rows=len(ctx['sim'].power_observer.rows),actual_ticks=len(ctx['rows']),inputs=len(ctx['inputs'])));lastprogress=now
  if a.clone_test and not check and now-ctx['t0']>=.2:
   one=clone_context(ctx);two=clone_context(ctx)
   assert state(one['sim']).B_H==state(two['sim']).B_H
   jsonwrite(root/'CLONE_SOURCE_CHECK.json',dict(status='PASS',time_s=now,scope='model/controller/native/account/source-boundary identity on full context clone; next-batch equivalence tested separately'))
   check=True
  recent=ctx['sim'].power_observer.rows[-40:]
  mode=ctx['manager'].mode.value
  stop=None
  if recent and any(15-float(v['native_Fn_margin_N'])>15.05 for v in recent):stop='native table Fn>15.05N advisor quality criterion'
  if mode=='Track' and len(recent)==40 and all(15-float(v['native_Fn_margin_N'])<1. for v in recent):stop='table Fn<1N continuously10ms during Track'
  guards=[r for r in ctx['rows'] if r.get('guard')]
  if guards and guards[0]['guard']!='human':stop='first actual guard is '+str(guards[0]['guard'])
  # Complete augmented actual-boundary exports are diagnostic only; never resumed by final mission.
  names=[]
  for ep in ctx['inputs']:
   if ep['time_s']<=now<=ep['end_s']+.02 and now>=ep['time_s']+ep['ramp_s']-.01:names.append(ep['name']+'_plateau')
  if mode!='Track':names.append('first_'+mode)
  if stop:names.append('quality_stop')
  for tag in names:
   if tag in saved:continue
   saved.add(tag);snapdir=root/'actual_snapshots';snapdir.mkdir(exist_ok=True);s=state(ctx['sim'])
   HybridSnapshot.capture(ctx['sim'],s.E_c,s.previous,np.zeros(ctx['sim'].model.nv)).save(snapdir/(tag+'.npz'),B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap)
   from kuka_table_sim.dual_fast_step import snapshot_signature
   from kuka_table_sim.demo_runtime import controller_state_hash
   jsonwrite(snapdir/(tag+'.json'),dict(time_s=now,snapshot_sha256=snapshot_signature(s),controller_sha256=controller_state_hash(ctx['sim'].controller),config=asdict(cfg),hand=ctx['sim'].power_observer.known_hand.to_dict(),theta_qp=ctx['manager'].theta_qp,raw_theta=ctx['manager'].theta_sw,mode=mode,last_tick=ctx['rows'][-1] if ctx['rows'] else None,source='actual paused pre-loop native boundary; no oracle/counterfactual state; qfrc_actuator retained in previous',snapshot_file_sha256=sha(snapdir/(tag+'.npz'))))
  return stop
 while True:
  try:q=next(gen)
  except StopIteration as end:result=end.value;break
  reason=observe(q)
  if reason:
   jsonwrite(root/'OBSERVATIONAL_STOP.json',dict(reason=reason,time_s=float(q['sim'].data.time),scope='failed pilot observation ends; no controller mode/command/guard changed'))
   try:gen.throw(RuntimeError('EXPLORATORY_QUALITY_STOP: '+reason))
   except StopIteration as end:result=end.value;break
 jsonwrite(root/'engine_result.json',result)
 for n,h in manifest['source_sha256'].items():assert sha(EXEC/n)==h,n
 print('C_ADVISOR_RESULT',json.dumps(finite({k:result.get(k) for k in ['first_failure','prefix_verified','duration_s','final_mode','recoveries']})),flush=True)
if __name__=='__main__':main()
