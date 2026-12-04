from pathlib import Path
import json,copy,hashlib
import numpy as np
import mujoco
from frozen_c import HERE,PIN,CONFIG,sw,clock,sha
P=Path(PIN['C_run']);p=sorted((P/'native').glob('chunk_*.npz'))[0];z=np.load(p)
assert z['tick'][3500]==3500
ctl=clock.ControlClockDS(CONFIG);maximum=0.
for k in range(3501):
    if k%2==0 and k:
        g=dict(tick=ctl.state['tick'],normal=z['normal'][k-1],measured_force=z['measured_force'][k-1],valid=True,delta=-z['gap'][k-1],delta_dot=z['delta_dot'][k-1],slip=z['material_slip'][k-1])
        ctl.n=g['normal'].copy();ctl.commit(g,{'Fn_hat':z['Fn_hat'][k-1],'psi':z['psi'][k-1]},intervened=bool(z['amplitude'][k-1] or z['slew'][k-1]))
    if k%2==0:
        for key,col in [('tick','state_tick'),('beta','beta'),('mu','mu'),('delta_c','delta_c'),('rho','rho'),('contact','contact'),('ramp_age','ramp_age'),('entry','entry_count'),('exit','exit_count'),('blend_age','blend_age')]:maximum=max(maximum,abs(float(ctl.state[key])-float(z[col][k])))
assert maximum<1e-12,maximum
m,d,arm,home=sw.fresh_robot(CONFIG,z['q'][3500]);d.qvel[:]=z['v'][3500];mujoco.mj_forward(m,d);plant=sw.SpherePlant(m,CONFIG);g=plant.geometry(d);g.update(tick=ctl.state['tick'],measured_force=z['measured_force'][3499],valid=True);f=ctl.query(g)
field_error=max(float(np.max(abs(np.asarray(f[key])-z[key][3500]))) for key in ['v_wipe','Fparallel','Fn_inward','Fref','delta_c','beta','mu','rho'])
o=sw.orientation_reference(g['rotation'],g['normal'],g['gap'],CONFIG);tau,parts=sw.torque(m,d,g,f['Fparallel'],f['Fn_inward'],o['qd'],CONFIG,home)
torque_error=float(np.max(abs(tau-z['raw_tau'][3500])));assert max(field_error,torque_error)<1e-10
value=dict(schema='A-C-actual-sphere-loaded-checkpoint-v1',source_run=str(P),source_chunk=str(p),source_chunk_sha256=sha(p),source_time_s=3.5,source_native_prefix=3500,source_estimator_commits=1750,q=z['q'][3500],v=z['v'][3500],previous_actual=z['actual_tau'][3499],core=copy.deepcopy(ctl.state),last_measured_force=z['measured_force'][3499],measurement_time_s=-.001,availability_time_s=0.,noise_next_source_index=3500,source_Fn_N=z['Fn_true'][3500],home=home,maximum_tracker_reconstruction_error=maximum,query_reconstruction_error=field_error,raw_torque_reconstruction_error_Nm=torque_error,geometry=g,expected_field=f,expected_raw_nominal=tau,initial_account_policy='new A mission accounts assigned once; no inherited human work or inter-run resets')
sw.rt.write(HERE/'SPHERE_INITIAL.json',value)
print('SPHERE_CHECKPOINT',json.dumps({k:v for k,v in sw.rt.safe(value).items() if k not in ['geometry','expected_field','expected_raw_nominal']},separators=(',',':')))
