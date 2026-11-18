"""Additional declared applied rows; failed original cases are retained unchanged."""
from pathlib import Path
from dataclasses import replace
import argparse,json,hashlib
import numpy as np
from .stage3_supervised_study import prepare_entry
from .dual_ledger import DualLedgerObserver,LedgerConfig
from .energy_state import HybridSnapshot
from .oracle_physics import HumanPort
from .stage5_applied import AppliedCase,run_case
from .continuous_demo import write


def main(argv=None):
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
 a.out.mkdir(parents=True,exist_ok=False);source,entry,_=prepare_entry()
 phase=entry.fork(source);phase.data.qfrc_actuator[:]=entry.previous
 phase.power_observer=DualLedgerObserver(phase,LedgerConfig(20.,1.,.05,20.,.1));phase.advance(phase.steps_for(3.))
 later=HybridSnapshot.capture(phase,phase.power_observer.ledger.state.E_c,phase.data.qfrc_actuator,np.zeros(7))
 entry.save(a.out/'source_t12.npz');later.save(a.out/'source_t15.npz')
 point,v,*_=HumanPort(source.model).sample(source.data,np.zeros(3));transverse=np.cross([0.,0.,1.],v);transverse/=np.linalg.norm(transverse)
 cases=[(source,entry,AppliedCase('weak_intermediate_minusY',body='link3',local_m=(0.,.045,.2155),direction_world=(0.,-1.,0.),magnitude_N=.02)),
        (source,entry,AppliedCase('weak_intermediate_plusX',body='link3',local_m=(0.,.045,.2155),direction_world=(1.,0.,0.),magnitude_N=.02)),
        (source,entry,AppliedCase('exact_initial_transverse',direction_world=tuple(transverse))),
        (phase,later,AppliedCase('halfturn_same_world_forearm_plusY',phase_offset_s=3.)),
        (phase,later,AppliedCase('halfturn_forearm_minusY',phase_offset_s=3.,direction_world=(0.,-1.,0.))),
        (phase,later,AppliedCase('halfturn_tool_plusY',body='sphere_tool',local_m=(0.,0.,.137),phase_offset_s=3.,magnitude_N=.02))]
 reports=[]
 for src,snap,c in cases:
  print('CASE',c.case_id,flush=True);r=run_case(src,snap,a.out/c.case_id,c);reports.append(r)
  print(json.dumps({'case_id':c.case_id,'outcome':r['outcome'],'first_failure':r['first_failure']}),flush=True)
  (a.out/'applied_grid.jsonl').write_text(''.join(json.dumps(json.loads((a.out/case.case_id/'summary.json').read_text()))+'\n' for _,_,case in cases if (a.out/case.case_id/'summary.json').exists()))
 write(a.out/'summary.json',dict(evidence_kind='applied_supervisor',source_base='e2cce534871ed9eff351373757255886e32cd224',cases=len(reports),passing=sum(r['outcome']=='pass' for r in reports),halting=sum(r['outcome']!='pass' for r in reports),declared_transverse_world=transverse,initial_velocity_world=v,transverse_dot_velocity=float(transverse@v),scope='new independently initialized rows, not replacement of failed directions/magnitudes'))
 return 0
if __name__=='__main__':raise SystemExit(main())
