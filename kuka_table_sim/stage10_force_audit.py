"""Independent saved-log settlement/point-power audit; no dynamics are run."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .dual_ledger import DualLedger,LedgerConfig
from .stage10_stress_core import write
from .stage10_stress_inputs import SITES


def run(root,out):
    root=Path(root);began=perf_counter();cases=[]
    reports=json.loads((root/'grid_v1/applied_grid.json').read_text())
    reports+=json.loads((root/'applied_5_8N/cases.json').read_text())
    supplement=root/'direction_supplement/cases.json'
    if supplement.exists():reports+=json.loads(supplement.read_text())
    for report in reports:
        folder=Path(report['artifact_dir']);metadata=report['source_record']
        with np.load(folder/'physical_log.npz') as z:a={k:z[k].copy() for k in z.files}
        rows=json.loads((folder/'ticks.json').read_text());n=len(a.get('t',[]));modes=np.repeat([r['mode'] for r in rows],4)
        ledger=DualLedger(LedgerConfig(**report['ledger_initial']));settlement_error=0.;point_error=0.;velocity_error=0.;power_error=0.
        model=mujoco.MjModel.from_binary_path(metadata['model_path']);data=mujoco.MjData(model)
        body=model.body(report['body']).id;local=np.asarray(report['local_m']);jac=np.zeros((3,model.nv))
        for j in range(n):
            ledger.settle(model.opt.timestep,P_a=float(a['P_a'][j]),p_H=float(a['p_H'][j]))
            settlement_error=max(settlement_error,abs(ledger.state.E_c-a['E_c'][j]),abs(ledger.state.B_H-a['B_H'][j]))
            data.qpos[:]=a['q'][j];data.qvel[:]=a['qvel'][j]
            mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
            point=data.xpos[body]+data.xmat[body].reshape(3,3)@local
            mujoco.mj_jac(model,data,jac,None,point,body)
            velocity=jac@data.qvel;ph=-float(a['human_force'][j]@velocity)
            point_error=max(point_error,float(abs(point-a['human_point'][j]).max()))
            velocity_error=max(velocity_error,float(abs(velocity-a['human_velocity'][j]).max()))
            power_error=max(power_error,abs(ph-a['p_H'][j]),abs(-ph-a['human_generalized_power'][j]))
        track=modes=='Track';yielding=np.isin(modes,['Yield','TerminalYield'])
        checks=dict(tick_native_alignment=n==4*len(rows),
            direct_native_settlement_exact=settlement_error==0.,
            material_point_reconstruction=point_error<=1e-12,point_velocity_reconstruction=velocity_error<=1e-12,
            independent_point_and_generalized_power=power_error<=1e-10,
            physical_zero_floors=not n or min(float(a['b_E'].min()),float(a['B_H'].min()))>=0.,
            explicit_human_cap=not n or float(a['B_H'].max())<=.008,
            explicit_controller_cap=not n or float(a['b_E'].max())<=8.,
            actual_force_cap=not n or float(a['task_force'][:,2].max())<=15.+1e-7,
            actual_endpoint_force_cap=not n or float(a['verified_endpoint_Fn_N'].max())<=15.+1e-7,
            actual_Track_force_floor=not track.any() or float(a['task_force'][track,2].min())>=6.-1e-7,
            actual_Track_endpoint_force_floor=not track.any() or float(a['verified_endpoint_Fn_N'][track].min())>=6.-1e-7,
            sampled_Yield_power=not yielding.any() or float(a['p_H'][yielding].max())<=1e-7,
            no_unverified_credit=not n or not np.any(a['c_T']) and not np.any(a['c_R']))
        cases.append(dict(case_id=report['case_id'],regime=report['regime'],native_rows=n,
            checks=checks,passed=all(checks.values()),settlement_error_J=settlement_error,
            material_point_error_m=point_error,point_velocity_error_m_s=velocity_error,
            independent_power_error_W=power_error,ledger_closure_J=ledger.closure(),
            human_signed_work_J=ledger.work_h,controller_signed_work_J=ledger.work_a,
            human_spill_J=ledger.spill_H,controller_spill_J=ledger.spill_E,
            positive_Yield_work_J=float(np.maximum(a['p_H'][yielding],0).sum()*model.opt.timestep) if n else 0.))
        print('AUDITED',report['case_id'],n,all(checks.values()),flush=True)
    result=dict(passed=all(c['passed'] for c in cases),cases=cases,native_rows=sum(c['native_rows'] for c in cases),
        case_count=len(cases),wall_seconds=perf_counter()-began,
        scope='read-only independent settlement and kinematic point-power audit of actual saved native samples; no simulation, numerical integration, prediction or controller decision rerun')
    write(out,result);return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv);r=run(a.root,a.out)
    print(json.dumps({k:r[k] for k in ('passed','case_count','native_rows','wall_seconds')}),flush=True)


if __name__=='__main__':main()
