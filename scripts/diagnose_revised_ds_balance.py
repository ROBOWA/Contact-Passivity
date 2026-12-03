"""Static algebra at closed matched-run q/v; no native stepping or controller."""
from pathlib import Path
import argparse,json,hashlib
import numpy as np
import mujoco
from kuka_table_sim.holding import full_mass_matrix
from scripts.analyze_revised_ds import arrays,write

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    root=Path(__file__).resolve().parents[1];c=json.loads((a.run.parent/'CONFIG.json').read_text());z=arrays(a.run)
    m=mujoco.MjModel.from_xml_path(str(root/'assets/revised_ds_scene.xml'));tip=m.geom('tool_tip').id;m.geom_contype[tip]=0;m.geom_conaffinity[tip]=0;m.opt.timestep=c['native_dt_s']
    image=np.empty(mujoco.mj_sizeModel(m),dtype=np.uint8);mujoco.mj_saveModel(m,None,image)
    d=mujoco.MjData(m);tcp=m.site('tcp').id;rows=[]
    for tick in range(80000,96000,2000):
        d.qpos[:]=z['q'][tick];d.qvel[:]=z['v'][tick];mujoco.mj_forward(m,d)
        Jp=np.zeros((3,7));Jw=np.zeros((3,7));mujoco.mj_jacSite(m,d,Jp,Jw,tcp);J=np.vstack([Jp,Jw]);M=full_mass_matrix(m,d);Mi=np.linalg.solve(M,np.eye(7));A=J@Mi@J.T
        G=np.linalg.solve(A,J@Mi);qacc=(z['v_end'][tick]-z['v'][tick])/c['native_dt_s']
        post=float((G@z['tau_post'][tick])[2]);ori=float((G@z['tau_ori'][tick])[2]);passive=float((G@d.qfrc_passive)[2]);inertia=float((G@M@qacc)[2])
        observed=float(z['Fn_inward'][tick]-z['Fn_true'][tick]);predicted=post+ori+passive-inertia
        rows.append(dict(tick=tick,time_s=tick*c['native_dt_s'],Fn_inward_N=float(z['Fn_inward'][tick]),Fn_true_N=float(z['Fn_true'][tick]),
            normal_command_minus_actual_N=observed,posture_upward_equivalent_N=post,orientation_upward_equivalent_N=ori,
            passive_upward_equivalent_N=passive,inertia_upward_equivalent_N=inertia,balance_prediction_N=predicted,balance_error_N=observed-predicted,task_inertia_condition=float(np.linalg.cond(A))))
    write(a.out,dict(scope='8static STARTstates in fixed20..24s; exact6D wrench decomposition for diagnosis only; no feedback change/native simulation',
        compiled_model_sha256=hashlib.sha256(image.tobytes()).hexdigest(),rows=rows,
        interpretation='Existing regularized dynamic nullspace is not an exact force-null projector. Its upward task wrench explains most nominal-normal-command versus trueFn gap; retained unchanged for all comparisons.',
        maximum_balance_error_N=max(abs(r['balance_error_N']) for r in rows)))
    print(json.dumps(dict(samples=len(rows),maximum_balance_error_N=max(abs(r['balance_error_N']) for r in rows),mean_posture_upward_N=float(np.mean([r['posture_upward_equivalent_N'] for r in rows])),mean_inertia_N=float(np.mean([r['inertia_upward_equivalent_N'] for r in rows])))))
if __name__=='__main__':main()
