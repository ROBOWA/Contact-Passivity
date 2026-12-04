"""Frozen C OURS spherical DS -> A weighted dual-tank QP -> native sphere plant."""
from pathlib import Path
import sys,json,copy,hashlib
import numpy as np
import mujoco
from frozen_c import HERE,ROOT,PIN,CONFIG,sw,clock,sha
import sphere_runtime as rt
from sphere_prediction import Predictor
import sphere_qp as qp
from stream_logs import StreamList
from kuka_table_sim.unified_contact_robot import MeasurementAdapter
rt.ROOT=ROOT;rt.build_rows=qp.build_rows;rt.solve_rows=qp.solve_rows
CP=json.loads((HERE/'SPHERE_INITIAL.json').read_text());LIVE=[];SPEED=10.
base_save=rt.save
def stream_save(path,value):
    if isinstance(value,StreamList):
        value.flush();base_save(path.with_suffix('.stream.json'),dict(schema='lossless-gzip-jsonl-v1',path=value.path.name,records=len(value)))
    else:base_save(path,value)
rt.save=stream_save

class Table:
    def __init__(self,m,c):
        self.plant=sw.SpherePlant(m,c);self.tip=self.plant.tip;self.body=self.plant.body;self.radius=self.plant.ball
        self.k=c['km_N_m'];self.c=c['cm_Ns_m'];self.speed_eps=c['slip_regularization_m_s'];self.normal=np.array([0.,0.,1.]);self.plane_z=0.
        self.sphere_centre=sw.sphere_center(c);self.sphere_radius=c['sphere_radius_m']
    def sample(self,d):
        g=self.plant.geometry(d);N,F=self.plant.sample(g)
        return dict(Fn=N,force=F,Ft=F-N*g['normal'],point=g['point'],normal=g['normal'],geometry=g)
    def apply(self,d):
        g=self.plant.geometry(d);N,F=self.plant.sample(g);self.plant.apply(d,g,F)

class Geometry:
    def __init__(self,m,table):self.model=m;self.table=table;self.tcp=m.site('tcp').id
    def read(self,d,tick):
        g=self.table.plant.geometry(d);local=d.xmat[self.table.body].reshape(3,3).T@(g['point']-d.xpos[self.table.body])
        return {**g,'tick':int(tick),'raw_time_s':float(d.time),'q':d.qpos.copy(),'qvel':d.qvel.copy(),'task_J':g['J'],'rotation_J':g['W'],'contact_J':g['Jc'],'task_rotation':g['rotation'],'local_point':local,'s':g['gap']}

class Adapter(MeasurementAdapter):
    def completed_packet(self,data,cache,**kwargs):
        packet,audit=super().completed_packet(data,cache,**kwargs)
        packet['normal']=cache['normal'].copy();return packet,audit

class Noise:
    def __init__(self,c):
        full=np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(60000,3))*c['noise_sigma_N']
        self.values=full[CP['noise_next_source_index']:];self.sha256=hashlib.sha256(self.values.astype('<f8').tobytes()).hexdigest()
    def sample(self,k):return self.values[k].copy()

class Core:
    def __init__(self,owner,c):
        self.owner=owner;self.ds=clock.ControlClockDS(c);self.ds.state=copy.deepcopy(CP['core']);self.measured=np.array(CP['last_measured_force']);self.measurement_time=-.001;self.availability=0.;self.pending=None;self.held=None;self.queries=[];self.updates=[];self.native_packets=0
    def snapshot(self):return {'state':{**self.ds.state,'available_tick':self.owner.tick}}
    def nominal(self,g):
        update=None
        if self.pending is not None:
            p=self.pending;assert p['tick']==self.owner.tick-1
            self.ds.n=np.array(p['normal']);obs=dict(tick=self.ds.state['tick'],normal=p['normal'],measured_force=p['force_world'],valid=p['trusted'] and p['aligned'],delta=p['delta'],delta_dot=p['delta_dot'],slip=p['slip'])
            before=copy.deepcopy(self.ds.state);update=self.ds.commit(obs,self.held,intervened=p['intervened']);self.updates.append(dict(control_t_s=g['raw_time_s'],packet_tick=p['tick'],measurement_time_s=p['measurement_time_s'],availability_time_s=p['availability_time_s'],pre=before,post=copy.deepcopy(self.ds.state),observation=obs,event=update));self.pending=None
        z=dict(g,tick=self.ds.state['tick'],measured_force=self.measured.copy(),valid=True);before=copy.deepcopy(self.ds.state);f=self.ds.query(z);assert before==self.ds.state
        f.update(F_nom=f['Fparallel']-g['normal']*f['Fn_inward'],Fhat=f['Fn_hat'])
        age=g['raw_time_s']-self.measurement_time;assert abs(age-.001)<1e-9 and self.availability<=g['raw_time_s']+1e-9
        self.queries.append(dict(elapsed_s=g['raw_time_s'],tick=g['tick'],q=g['q'],v=g['qvel'],state=before,field=f,geometry={k:g[k] for k in ['normal','gap','point','projection','r_contact','contact_velocity','slip']},measured_force=self.measured.copy(),measurement_age_s=age,measurement_time_s=self.measurement_time,availability_time_s=self.availability))
        self.held=f;self.geometry=g;return f
    def commit(self,p):
        self.pending=copy.deepcopy(p);self.measured=np.array(p['force_world']);self.measurement_time=p['measurement_time_s'];self.availability=p['availability_time_s'];self.native_packets+=1
        return {'queued':True,'estimator_updates_only_at_control':True}

class Mapping:
    def __init__(self,owner,c):self.o=owner;self.c=c;self.home=np.array(CP['home'])
    def propose(self,d,g,F_nom,confirmed):
        f=self.o.core.held;o=sw.orientation_reference(g['rotation'],g['normal'],g['gap'],self.c)
        raw,parts=sw.torque(self.o.model,d,g,f['Fparallel'],f['Fn_inward'],o['qd'],self.c,self.home)
        self.o.core.queries[-1].update(raw_nominal=raw.copy(),orientation=o,mapping_parts=parts)
        return dict(raw=raw,parts=parts,orientation=o)
    def accept(self,p,intervened):pass

class SphereRun(rt.Run):
    def __init__(self,settings,preset,scenario='normal'):
        super().__init__(settings,preset,scenario);assert scenario=='normal' and self.qs.account_alphas==(.05,.005) and self.qs.human_cbf_r2==0
        self.cfg=copy.deepcopy(CONFIG);self.cfg['speed_m_s']=SPEED/1000
        self.model,self.data,self.arm,home=sw.fresh_robot(self.cfg,np.array(CP['q']));self.data.qvel[:]=CP['v'];self.data.time=0.;self.previous=np.array(CP['previous_actual']);self.data.ctrl[:]=self.previous;mujoco.mj_forward(self.model,self.data)
        self.col=copy.copy(self.model);self.cd=mujoco.MjData(self.col)
        self.table=Table(self.model,self.cfg);self.geom=Geometry(self.model,self.table);self.core=Core(self,self.cfg);self.mapping=Mapping(self,self.cfg)
        self.tick=0;self.start_tick=0;self.epoch=0.;self.contact_age_s=.02
        self.noise=Noise(self.cfg);self.adapter=Adapter(self.model,self.base,self.noise);self.adapter.geometry=self.geom;self.adapter.h=.001
        self.predictor=Predictor(self.model,self.table,self.body,self.local,self.pc)
        self.prediction_builds=0;original=self.predictor.build
        def counted(*a,**k):self.prediction_builds+=1;return original(*a,**k)
        self.predictor.build=counted
        out=Path(sys.argv[sys.argv.index('--out')+1])
        self.records=StreamList(out/'NATIVE.jsonl.gz',rt.safe);self.controls=StreamList(out/'CONTROLS.jsonl.gz',rt.safe)
        self.core.queries=StreamList(out/'C_QUERIES.jsonl.gz',rt.safe);self.core.updates=StreamList(out/'C_UPDATES.jsonl.gz',rt.safe)
        tip=self.model.geom('tool_tip').id;tcp=self.model.site('tcp').id
        assert np.allclose(self.model.geom_pos[tip],self.model.site_pos[tcp],atol=1e-14) and self.model.geom_bodyid[tip]==self.model.site_bodyid[tcp]
        protocol=[dict(stage=k,kind='outward' if k==1 else 'opposed_circle_tangent',**preset[f'push{k}']) for k in (1,2)]
        self.script=rt.KnownScript.from_config(dict(schema='demo2-known-first-two-v1',epoch_s=0.,centre_xy_m=self.cfg['centre_xy_m'],body='link4',local_m=self.local.tolist(),protocol=protocol))
        self.inputs=copy.deepcopy(self.inputs);self.inputs['manifest']=dict(schema='A-C-sphere-integration-v1',C_source=PIN['validated_source']['commit'],C_HEAD_at_freeze=PIN['C_HEAD'],C_files={k:v['sha256'] for k,v in PIN['C_files'].items()},C_resolved_config=self.cfg,initialization=CP,nominal_noise_sha256=self.noise.sha256,own_source_hashes={name:sha(HERE/name) for name in ['run_sphere.py','sphere_prediction.py','sphere_qp.py','sphere_runtime.py']},canonical_hashes=PIN['canonical_hashes'],geometry_differences='C sphere k38000 c40 mu.15, C upper hemisphere/r_contact domain replaces planar map; all A nongeometry guards unchanged, actual Fn15N remains hard; exact C shortest SLERP no integral; control-clock tracker2ms')
        LIVE.append(self)
    def physics(self,d,tau,force):
        tab=self.table.sample(d);point=tab['point'];local=d.xmat[self.table.body].reshape(3,3).T@(point-d.xpos[self.table.body]);normal=tab['normal']
        row,end=super().physics(d,tau,force);g1=self.table.plant.geometry(end);material_end=end.xpos[self.table.body]+end.xmat[self.table.body].reshape(3,3)@local
        measured=self.adapter.sensor.sample(d,row['time_s']).corrected;error=float(np.max(abs(measured-tab['force'])));assert error<1e-6,error
        row.update(sphere_normal=normal,sphere_normal_end=g1['normal'],sphere_contact_point=point,sphere_contact_point_end=g1['point'],sphere_projection_end=g1['projection'],sphere_gap_end=g1['gap'],sphere_contact_velocity_end=g1['contact_velocity'],sphere_material_slip_end=g1['slip'],sphere_azimuth_end=g1['azimuth'],sphere_signed_contact_speed_end=float(g1['azimuth']@g1['contact_velocity']),table_material_point_end=material_end,C_FT_truth_error_N=error,C_table_force_evaluation_only=tab['force'])
        return row,end

if __name__=='__main__':
    i=sys.argv.index('--speed-mm-s');SPEED=float(sys.argv[i+1]);del sys.argv[i:i+2];assert SPEED in (10,15,20)
    rt.Run=SphereRun;code=rt.main();out=Path(sys.argv[sys.argv.index('--out')+1])
    if LIVE:
        x=LIVE[-1];rt.save(out/'C_QUERIES.json',x.core.queries);rt.save(out/'C_UPDATES.json',x.core.updates);rt.save(out/'C_FINAL.json',dict(state=x.core.ds.state,control_queries=len(x.core.queries),estimator_commits=len(x.core.updates),native_packets=x.core.native_packets,prediction_builds=x.prediction_builds,resolved_config=x.cfg))
    raise SystemExit(code)
