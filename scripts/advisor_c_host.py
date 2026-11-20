"""Host-only generator/checkpoint adapter to the unmodified frozen Stage9 engine.

One yield at each pre-loop boundary; all controller/supervisor decisions and
native commits retain their original statements. Complete final runs start at
the original admission; in-process clones are exploratory and separately logged.
"""
import ast,copy,inspect,json,gc
from pathlib import Path
import numpy as np
import mujoco
from kuka_table_sim import stage9_study as engine
from kuka_table_sim.demo_supervision import clone_supervisor
from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.continuous_demo import state
from kuka_table_sim.demo_runtime import controller_state_hash

# All live locals needed at the start of a resumed while-loop. Past temporary
# proposal objects are deliberately not authoritative state.
STATE_NAMES=('sim base t0 initial initial_phase manager cache built cert cursor R ref rows blocks inputs attempts episode_index last recoveries paid_jumps failure last_checkpoint round_records track_refills track_payer armed_round round_wait_events nominal_queue recovery funding_audits last_rec_row short_contact_programs yield_entries task_credit_events task_credit_due schedule').split()


def finite(x):
 if isinstance(x,np.ndarray):return finite(x.tolist())
 if isinstance(x,np.generic):return finite(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 if isinstance(x,dict):return {k:finite(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [finite(v) for v in x]
 return x


def streamed_write(path,value):
 if not isinstance(value,(list,tuple)):return engine.write(path,value)
 with Path(path).open('w') as out:
  if not value:out.write('[]\n');return
  out.write('[\n')
  for i,item in enumerate(value):
   if i:out.write(',\n')
   out.write('\n'.join('  '+line for line in json.dumps(finite(item),indent=2,allow_nan=False).splitlines()))
  out.write('\n]\n')


def make_generator():
 source=inspect.getsource(engine.run);tree=ast.parse(source);fn=tree.body[0];fn.name='run_iter'
 fn.args.kwonlyargs.append(ast.arg(arg='_resume'));fn.args.kw_defaults.append(ast.Constant(None))
 tr=next(n for n in fn.body if isinstance(n,ast.Try));index=fn.body.index(tr)
 original_initial=fn.body[1:index]
 # Keep the original local imports in both fresh and resumed invocations.
 restore=ast.parse('\n'.join(f'{n}=_resume[{n!r}]' for n in STATE_NAMES)).body
 restore+=ast.parse("out=Path(out);out.mkdir(parents=True,exist_ok=True)\nstarted=perf_counter()\nmake_input=make_episode if episode_factory is None else episode_factory").body
 fn.body=[fn.body[0],ast.If(test=ast.Compare(ast.Name('_resume',ast.Load()),[ast.Is()],[ast.Constant(None)]),body=original_initial,orelse=restore),*fn.body[index:]]
 loop=tr.body[0];assert isinstance(loop,ast.While)
 payload='{'+','.join(repr(n)+':'+n for n in STATE_NAMES)+'}'
 loop.body=ast.parse('yield '+payload).body+loop.body
 ast.fix_missing_locations(tree)
 namespace=dict(vars(engine));namespace['write']=streamed_write
 exec(compile(tree,str(Path(__file__))+'::<Stage9-generator>','exec'),namespace)
 return namespace['run_iter'],ast.unparse(tree)


def clone_context(ctx):
 # Certificates, fixed hand programs and models are readonly proof roots.
 # Preserve their object identities exactly as clone_supervisor does; copy all
 # mutable simulator/controller/ledger/contact/queue/history state.
 memo={id(ctx['sim'].model):ctx['sim'].model}
 for entry in ctx['cache'].values.values():
  if isinstance(entry,tuple):entry=entry[0]
  if isinstance(entry,dict):
   for key in ['cert','program']:
    if entry.get(key) is not None:memo[id(entry[key])]=entry[key]
 for x in [ctx['cert'],ctx['base'],ctx['sim'].power_observer.known_hand]:memo[id(x)]=x
 cache=copy.copy(ctx['cache']);cache.values=dict(ctx['cache'].values);cache.history=list(ctx['cache'].history);memo[id(ctx['cache'])]=cache
 result=copy.deepcopy(ctx,memo)
 result['manager']=clone_supervisor(ctx['manager'])
 # Native copyData carries derived actuator/contact state in addition to the
 # integration state; retain the exact model alias required by runtime guards.
 model=ctx['sim'].model;d=mujoco.MjData(model);mujoco.mj_copyData(d,model,ctx['sim'].data);result['sim'].data=d
 result['sim'].model=model
 assert result['sim'].controller.model is model
 assert snapshot_signature(state(result['sim']))==snapshot_signature(state(ctx['sim']))
 assert controller_state_hash(result['sim'].controller)==controller_state_hash(ctx['sim'].controller)
 check=ctx['cert'].check_boundary(ctx['cursor'],state(result['sim']),ctx['cert'].identity)
 assert check.valid,check
 return result


def run_all(generator,callback=None):
 while True:
  try:ctx=next(generator)
  except StopIteration as end:return end.value
  if callback:callback(ctx)
