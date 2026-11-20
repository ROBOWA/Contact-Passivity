"""C-only resumable exploratory screening; final runs use fresh original entry.

The source prefix is advanced once with the original engine. Each case clones
ALL live state before installation, changes only its uninstalled exogenous input,
and runs original control/physics. Nothing is dispatched from a stopped pilot.
"""
from scripts.run_c_advisor_v3 import *
from scripts.advisor_c_host import streamed_write

def main():
 p=argparse.ArgumentParser();p.add_argument('--recipe',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--commands',type=Path,required=True);p.add_argument('--at',type=float,required=True);a=p.parse_args()
 root=a.out.resolve();root.mkdir(parents=True,exist_ok=False)
 recipe=json.loads(a.recipe.read_text());cfg=configure(recipe,root)
 jsonwrite(root/'SOURCE.json',json.loads((OUT/'SOURCE.json').read_text()))
 for s in ['run_c_advisor_v3.py','advisor_c_host.py','screen_c_advisor_v7.py']: (root/s).write_bytes((ROOT/'scripts'/s).read_bytes())
 jsonwrite(root/'BASE_RECIPE.json',recipe)
 run_iter,source=make_generator();(root/'generated_host_engine.py').write_text(source)
 gc.disable();gen=run_iter(root/'prefix',cfg,initialize_fn=initializer(root),episode_factory=episode_factory(recipe))
 while True:
  ctx=next(gen)
  if ctx['sim'].data.time-ctx['t0']>=a.at-1e-9:break
  if round(float(ctx['sim'].data.time)*1000)%100==0:gc.collect()
 assert ctx['episode_index']==len(recipe['pushes'])-1,'source precedes last input; complete previous history retained'
 source_state=state(ctx['sim']);HybridSnapshot.capture(ctx['sim'],source_state.E_c,source_state.previous,np.zeros(ctx['sim'].model.nv)).save(root/'preinput_snapshot.npz',B_H=source_state.B_H,E_min=source_state.E_min,E_cap=source_state.E_cap,H_cap=source_state.H_cap)
 jsonwrite(root/'preinput_snapshot.json',dict(time_s=float(ctx['sim'].data.time),snapshot_sha256=snapshot_signature(source_state),controller_sha256=controller_state_hash(ctx['sim'].controller),config=asdict(cfg),hand=ctx['sim'].power_observer.known_hand.to_dict(),theta_qp=ctx['manager'].theta_qp,raw_theta=ctx['manager'].theta_sw,mode=ctx['manager'].mode.value,snapshot_file_sha256=sha(root/'preinput_snapshot.npz'),scope='actual pre-loop source physical/controller/accounts export; live full supervisor/ledger/history remains in original paused context; not a standalone durable supervisor checkpoint'))

 np.savez_compressed(root/'prefix_native.npz',**ctx['sim'].power_observer.arrays());streamed_write(root/'prefix_ticks.json',ctx['rows'])
 # Two independent resumed clones must produce the identical next actual batch,
 # including native arrays, ledger, supervisor and controller history.
 first=clone_context(ctx);second=clone_context(ctx)
 g1=run_iter(root/'parity1',cfg,episode_factory=episode_factory(recipe),_resume=first)
 g2=run_iter(root/'parity2',cfg,episode_factory=episode_factory(recipe),_resume=second)
 next(g1);next(g2);one=next(g1);two=next(g2)
 az=one['sim'].power_observer.arrays();bz=two['sim'].power_observer.arrays()
 assert az.keys()==bz.keys()
 differences=[]
 for k in az:
  equal=np.array_equal(az[k],bz[k],equal_nan=True) if az[k].dtype.kind not in 'USO' else np.array_equal(az[k],bz[k])
  if not equal:differences.append(k)
 assert set(differences)<=set(['task_verified_route_sha256']),differences
 ids=[asdict(x['cert'].identity) for x in [one,two]]
 identity_differences=[k for k in ids[0] if ids[0][k]!=ids[1][k]]
 assert set(identity_differences)<=set(['hand_object_id']),identity_differences
 for q in [one,two]:assert q['cert'].check_boundary(q['cursor'],state(q['sim']),q['cert'].identity).valid
 jsonwrite(root/'CLONE_IDENTITY_METADATA.json',dict(differing_native_metadata=differences,certificates=ids,identity_differences=identity_differences,interpretation='fresh readonly hand objects have distinct process object IDs and their identity-derived route hash; runtime checks retain each exact identity; all physical/action/account/controller samples remain bit-identical'))
 assert controller_state_hash(one['sim'].controller)==controller_state_hash(two['sim'].controller)
 assert snapshot_signature(state(one['sim']))==snapshot_signature(state(two['sim']))
 jsonwrite(root/'CLONE_PARITY.json',dict(status='PASS',source_s=float(ctx['sim'].data.time),after_s=float(one['sim'].data.time),native_fields=len(az),scope='independent clones, exact next complete actual batch and all native rows/controller/account state'))
 g1.close();g2.close()
 print('SCREEN_READY',float(ctx['sim'].data.time),flush=True)
 seen=set()
 while True:
  commands=json.loads(a.commands.read_text()) if a.commands.exists() else {'cases':[]}
  for case in commands.get('cases',[]):
   if case['id'] in seen:continue
   seen.add(case['id']);r=copy.deepcopy(recipe);r['pushes']=[*recipe['pushes'][:-1],case['push']];r['maximum_s']=case['maximum_s']
   out=root/case['id'];out.mkdir();jsonwrite(out/'RECIPE.json',r)
   c=configure(r,out);assert asdict(c.force_field)==asdict(cfg.force_field)
   clone=clone_context(ctx);clone['schedule']=[*ctx['schedule'][:ctx['episode_index']],(case['push']['name'],clone['t0']+case['push']['start_s'])]
   jsonwrite(out/'RESUMED_SOURCE.json',dict(source_time_s=float(ctx['sim'].data.time),source_snapshot_sha256=snapshot_signature(state(ctx['sim'])),source_controller_sha256=controller_state_hash(ctx['sim'].controller),source_scope='complete original actual prefix; only uninstalled human input differs'))
   sim=clone['sim'];mujoco.mj_saveModel(sim.model,str(out/'native_model.mjb'),None)
   last=-1.;lastgc=-1.
   g=run_iter(out/'run',c,episode_factory=episode_factory(r),_resume=clone)
   try:
    while True:
     q=next(g);now=float(q['sim'].data.time)
     if now-lastgc>=.1:gc.collect();lastgc=now
     if now-last>=.1:
      s=state(q['sim']);jsonwrite(root/'PROGRESS.json',dict(case=case['id'],time_s=now,mode=q['manager'].mode.value,H_mJ=s.B_H*1000,native_rows=len(q['sim'].power_observer.rows)));last=now
     recent=q['sim'].power_observer.rows[-40:]
     cancellation=json.loads(a.commands.read_text()).get('stop_active')==case['id']
     lost=q['manager'].mode.value=='Track' and now>ctx['t0']+case['push']['start_s']+.05 and len(recent)==40 and all(15-float(v['native_Fn_margin_N'])<1 for v in recent)
     # Stops are pilot quality observations, never controller edits/transitions.
     if cancellation or lost or (recent and any(15-float(v['native_Fn_margin_N'])>15.05 for v in recent)):
      try:next_result=g.throw(RuntimeError('EXPLORATORY_STOP: '+('explicit pilot stop' if cancellation else 'actual Fn<1N for10ms' if lost else 'actual Fn>15.05N')+'; diagnostic only'))
      except StopIteration as done:result=done.value;break
   except StopIteration as done:result=done.value
   jsonwrite(out/'engine_result.json',result)
   print('CASE_DONE',case['id'],result.get('first_failure'),flush=True)
  if commands.get('close'):break
  time.sleep(1)
 gen.close()
if __name__=='__main__':
 from kuka_table_sim.demo_runtime import controller_state_hash
 from kuka_table_sim.dual_fast_step import snapshot_signature
 main()
