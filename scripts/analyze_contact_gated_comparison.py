"""Closed-log correction analysis only; no MuJoCo or controller calls."""
from __future__ import annotations
import argparse,csv,gzip,hashlib,json,math
from pathlib import Path
import traceback
import numpy as np
from scripts.analyze_rss_stage1_comparison import stats, velocity_scores, first_hold, mask_ticks

ROOT=Path(__file__).resolve().parents[1]
DOC=ROOT/'docs/contact_gated_open_loop_20261203'
H=.00025


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')


def load(path):
    f=path/'native/manifest.json'
    if not f.exists():return {}
    man=json.loads(f.read_text());parts=[];seen=0
    for ch in man['chunks']:
        p=path/ch['path'];assert p.stat().st_size==ch['bytes'] and sha(p)==ch['sha256']
        with np.load(p,allow_pickle=False) as z:
            assert np.array_equal(z['tick'],np.arange(seen,seen+ch['rows']))
            parts.append({k:z[k] for k in z.files})
        seen+=ch['rows']
    assert seen==man['rows']
    return {k:np.concatenate([p[k] for p in parts]) for k in parts[0]} if parts else {}


def longest(mask):
    run=best=0
    for b in mask:
        run=run+1 if b else 0;best=max(best,run)
    return best


def window(z,lo,hi,signed,desired,verror):
    m=mask_ticks(z['tick'],lo,hi);geo=z['gap']<=0.;loaded=(z['gap']<0.)&(z['Fn_true']>0.)
    count=int(m.sum());lm=m&loaded;am=m&~geo
    # Keep the common unblended wiping-task error AND the corresponding
    # geometric command reference in air. No compensation-dependent target.
    geom_desired=np.cos(np.pi/2*np.tanh(np.maximum(z['gap'],0.)/.004))*desired
    return dict(bounds_s=[lo,hi],expected_n=round((hi-lo)/H),observed_n=count,
        complete=count==round((hi-lo)/H),duration_s=count*H,
        geometry_contact_n=int(np.sum(m&geo)),loaded_n=int(lm.sum()),air_n=int(am.sum()),
        loaded_fraction=None if not count else float(lm.sum()/count),
        Fn_all_N=stats(z['Fn_true'][m]),force_error_all10_N=stats(z['Fn_true'][m]-10.),
        Fn_loaded_N=stats(z['Fn_true'][lm]),force_error_loaded10_N=stats(z['Fn_true'][lm]-10.),
        speed_all_mm_s=stats(1000*signed[m]),desired_all_mm_s=stats(1000*desired[m]),
        speed_error_all_mm_s=stats(1000*(signed-desired)[m]),vector_error_all_mm_s=stats(1000*verror[m]),
        geometric_desired_all_mm_s=stats(1000*geom_desired[m]),
        geometric_speed_error_all_mm_s=stats(1000*(signed-geom_desired)[m]),
        speed_loaded_mm_s=stats(1000*signed[lm]),speed_error_loaded_mm_s=stats(1000*(signed-desired)[lm]),
        speed_air_mm_s=stats(1000*signed[am]),speed_error_air_mm_s=stats(1000*(signed-desired)[am]),
        geometric_desired_air_mm_s=stats(1000*geom_desired[am]),
        geometric_speed_error_air_mm_s=stats(1000*(signed-geom_desired)[am]))


def analyze(cell,c,spec,plan,initials):
    p=Path(cell['path']);z=load(p);cohort=cell['cohort'];baseline=cell['mode']=='contact_gated_open'
    if not z:return dict(id=cell['id'],cohort=cohort,status=cell['status'],path=str(p),data_status='NO_DATA'),None,None
    n=len(z['tick']);assert all(np.isfinite(v).all() for v in z.values())
    assert np.array_equal(z['time'],z['tick']*H) and np.array_equal(z['available_time'],(z['tick']+1)*H)
    assert np.max(abs(z['raw_end_time']-z['available_time']))<1e-8
    assert np.array_equal(z['q'][1:],z['q_end'][:-1]) and np.array_equal(z['v'][1:],z['v_end'][:-1])
    assert np.array_equal(z['previous_tau'][1:],z['actual_tau'][:-1])
    assert np.array_equal(z['command_tau'],z['actual_tau'])
    rates=np.asarray(c['slew_Nm_s']);limits=np.array([320,320,176,176,110,40,40])
    limited=np.clip(z['raw_tau'],-limits,limits)
    command=np.clip(limited,z['previous_tau']-rates*H,z['previous_tau']+rates*H)
    assert np.array_equal(limited,z['limited_tau']) and np.array_equal(command,z['command_tau'])
    assert np.max(abs(z['actual_tau']-z['previous_tau'])-rates*H)<1e-8
    assert np.array_equal(z['amplitude'],np.any(abs(z['raw_tau'])>=limits,axis=1))
    assert np.array_equal(z['slew'],np.any(abs(command-limited)>1e-10,axis=1))
    for k in ['force_margin','joint_margin','speed_margin','workspace_margin']:assert z[k].min()>=-1e-10
    factor={'minus30':.7,'matched':1.,'plus30':1.3}[cell['plant']]
    delta=-z['gap'];dd=z['delta_dot']
    fn=np.where(delta>0.,np.maximum(0.,38000.*factor*delta+40.*dd),0.)
    assert np.max(abs(fn-z['Fn_true']))<1e-10
    assert np.max(abs(z['corrected_ft']-z['plant_force']))<1e-10
    assert np.array_equal(z['measured_force'],z['corrected_ft']+z['noise'])
    ini=json.loads((p/'INITIAL.json').read_text());cold={k:ini[k] for k in ['q','qvel','home','quat','target','initial_gap']}
    if cohort not in initials:initials[cohort]=cold
    assert cold==initials[cohort],'shared physical initial mismatch'
    assert hashlib.sha256(z['noise'].astype('<f8').tobytes()).hexdigest()==ini['noise_sha256'] if n==96000 else True
    radial=z['tcp'][:,:2]-c['centre_xy_m'];radius=np.linalg.norm(radial,axis=1)
    er=np.c_[radial/radius[:,None],np.zeros(n)];et=np.cross([0.,0.,1.],er)
    wipe=.010*et-6.*(radius-.080)[:,None]*er
    assert np.max(abs(wipe-z['v_wipe']))<1e-14
    signed,desired,error,verror,ell=velocity_scores(z['task_velocity'],wipe)
    geometry=z['gap']<=0.;loaded=(z['gap']<0.)&(z['Fn_true']>0.)
    geom_ix=np.flatnonzero(geometry);physical_ix=np.flatnonzero(loaded)
    gi=None if not len(geom_ix) else int(geom_ix[0]);pi=None if not len(physical_ix) else int(physical_ix[0])
    control_errors={}
    if baseline:
        a=np.pi/2*np.tanh(np.maximum(z['gap'],0.)/.004);psi=np.cos(a)
        geo=.003*np.sin(a);geo=np.clip(geo,-.006,.006)
        bias=.025*geometry.astype(float)
        vcmd=psi[:,None]*wipe-(geo+bias)[:,None]*np.array([0.,0.,1.])
        assert np.array_equal(z['a_c'],geometry.astype(float))
        assert np.max(abs(z['normal_bias_in_m_s']-bias))<1e-17
        assert np.max(abs(z['v_delta']-(geo+bias)))<1e-17
        assert np.max(abs(z['v_cmd']-vcmd))<1e-14
        assert np.all(z['normal_geo_in_m_s'][geometry]==0.)
        assert np.all(z['normal_bias_in_m_s'][~geometry]==0.)
        control_errors['normal_N']=float(np.max(abs(z['Fn_inward']-400.*(geo+bias-dd))))
        expected_cart=400.*(vcmd-z['task_velocity'])
        actual_cart=z['Fparallel']-z['Fn_inward'][:,None]*np.array([0.,0.,1.])
        control_errors['cartesian_N']=float(np.max(abs(expected_cart-actual_cart)))
        assert max(control_errors.values())<1e-10
        # Match the specified velocity-map operation exactly; expanding the
        # product as 10-400*dd changes binary64 rounding by a few ulps.
        assert np.array_equal(z['Fn_inward'][geometry],400.*(.025-dd[geometry]))
        expanded_error=abs(z['Fn_inward'][geometry]-(10.-400.*dd[geometry]))
        control_errors['expanded_identity_float_error_N']=float(np.max(expanded_error)) if len(expanded_error) else 0.
        assert np.all(expanded_error<=8*np.finfo(float).eps*np.maximum(10.,abs(400.*dd[geometry])))
        assert all(np.max(abs(z[k]))==0. for k in ['model_ff','preload_ff','Fff','beta','beta_post','Fn_hat','L','delta_c','delta_star'])
        assert not z['u_beta'].any() and not z['u_mu'].any()
    # Reused new-method output is immutable; compare requested scores below to prior audited data.
    windows={name:window(z,*bounds,signed,desired,verror) for name,bounds in plan['windows_s'].items()}
    aligned=None
    if gi is not None:aligned=window(z,gi*H,gi*H+2.,signed,desired,verror)
    steady=windows['steady'];validsteady=steady['complete'] and steady['loaded_n']>0
    band=first_hold(abs(z['Fn_true']-10.)<=.5)
    peak=int(np.argmax(z['Fn_true']));postpeak=None if gi is None else gi+int(np.argmax(z['Fn_true'][gi:]))
    slewnear=0 if gi is None else int(np.sum(z['slew'][gi:min(gi+200,n)]))
    row=dict(id=cell['id'],cohort=cohort,plant=cell['plant'],mode=cell['mode'],path=str(p),
        reused=cell['reused'],status=cell['status'],native_n=n,independent_repeats=1,
        data_status=('COMPLETE' if n==96000 else 'INCOMPLETE'),
        contact_steady_status=('NO_CONTACT_IN_WINDOW' if steady['loaded_n']==0 else
            'ALL_NATIVE_LOADED' if steady['loaded_n']==steady['observed_n'] and steady['complete'] else 'INTERMITTENT_OR_PARTIAL'),
        plant_k_N_m=38000.*factor,plant_c_Ns_m=40.,
        first_geometry_contact_s=None if gi is None else gi*H,
        first_physical_loaded_s=None if pi is None else pi*H,
        first_force_band_entry_s=None if band is None else band['entry_s'],
        first_force_band_confirmation_END_s=None if band is None else band['confirmation_END_s'],
        geometry_switch_count=int(np.sum(geometry[1:]!=geometry[:-1])),initial_geometry_contact=bool(geometry[0]),
        geometry_entry_count=int(np.sum(~geometry[:-1]&geometry[1:])),
        geometry_exit_count=int(np.sum(geometry[:-1]&~geometry[1:])),
        equal_zero_gap_n=int(np.sum(z['gap']==0.)),physical_loaded_fraction=float(np.mean(loaded)),
        longest_loaded_s=longest(loaded)*H,last_gap_m=float(z['gap'][-1]),minimum_gap_m=float(z['gap'].min()),
        maximum_gap_m=float(z['gap'].max()),cold_peak_true_N=float(z['Fn_true'][peak]),cold_peak_s=peak*H,
        posttouch_peak_true_N=None if postpeak is None else float(z['Fn_true'][postpeak]),
        posttouch_peak_s=None if postpeak is None else postpeak*H,
        first2s_after_touch=aligned,windows=windows,
        Fn_steady_all_mean_N=None if steady['Fn_all_N'] is None else steady['Fn_all_N']['mean'],
        Fn_steady_contact_mean_N=None if not validsteady else steady['Fn_loaded_N']['mean'],
        Fn_steady_contact_RMSE_N=None if not validsteady else steady['force_error_loaded10_N']['RMSE'],
        speed_steady_all_mean_mm_s=None if steady['speed_all_mm_s'] is None else steady['speed_all_mm_s']['mean'],
        speed_steady_contact_mean_mm_s=None if not validsteady else steady['speed_loaded_mm_s']['mean'],
        desired_steady_mean_mm_s=None if steady['desired_all_mm_s'] is None else steady['desired_all_mm_s']['mean'],
        speed_steady_contact_RMSE_mm_s=None if not validsteady else steady['speed_error_loaded_mm_s']['RMSE'],
        steady_native_n=steady['observed_n'],steady_loaded_n=steady['loaded_n'],
        steady_loaded_fraction=steady['loaded_fraction'],
        amplitude_limited_n=int(z['amplitude'].sum()),slew_limited_n=int(z['slew'].sum()),
        first_50ms_posttouch_slew_n=slewnear,actual_max_tau_Nm=float(abs(z['actual_tau']).max()),
        actual_max_velocity_rad_s=float(max(abs(z['v']).max(),abs(z['v_end']).max())),
        raw_normal_command_jump_peak_N=float(np.max(abs(np.diff(z['Fn_inward'])))),
        baseline_all_step_control_errors=control_errors,baseline_model_and_preload_absent=baseline,
        all_current_checks_pass=True,native_manifest_sha256=sha(p/'native/manifest.json'))
    witness=None
    if baseline and gi is not None:
        ix=range(max(0,gi-4),min(n,gi+3))
        keys=['tick','time','gap','gap_end','Fn_true','Fn_true_end','delta_dot','normal_geo_in_m_s','normal_bias_in_m_s','Fn_inward','a_c','v_delta','slew']
        witness=[{k:np.asarray(z[k][i]).tolist() for k in keys} for i in ix]
    sl=slice(None,None,40)
    curve=dict(time=z['time'][sl],Fn=z['Fn_true'][sl],gap_mm=1000*z['gap'][sl],
               speed=1000*signed[sl],desired=1000*desired[sl],geo=geometry[sl].astype(int),
               bias_mm_s=(1000*z['normal_bias_in_m_s'][sl]) if baseline else np.zeros(len(z['time'][sl])))
    return row,curve,witness


def figures(rows,curves,report):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':10,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
    for cohort in sorted(set(r['cohort'] for r in rows)):
        lookup={(r['plant'],r['mode']):r for r in rows if r['cohort']==cohort};plants=['minus30','matched','plus30'];factors=[.7,1.,1.3]
        fig,ax=plt.subplots(1,2,figsize=(10.5,3.9),layout='constrained')
        for mode,label,color,marker in [('contact_gated_open','Contact-gated open-loop DS','#52525b','s'),('new_50','New DS, 50% measured-drag FF','#0072b2','o')]:
            y=[lookup[p,mode].get('Fn_steady_contact_mean_N') for p in plants]
            ax[0].plot(factors,[np.nan if q is None else q for q in y],'-'+marker,label=label,color=color,ms=6)
        ax[0].axhline(10.,ls=':',color='black',lw=1,label='10 N target')
        ax[0].set(xlabel='Plant stiffness / nominal stiffness',ylabel='Mean true normal force [N]',xticks=factors,title='(a) Normal-force accuracy')
        ax[0].ticklabel_format(axis='y',style='plain',useOffset=False)
        ax[0].legend(fontsize=8,loc='best');ax[0].grid(alpha=.2)
        modes=['contact_gated_open','new_0','new_50','new_100']
        for j,(p,color,marker,label) in enumerate(zip(plants,['#d55e00','#0072b2','#009e73'],['v','o','^'],['Stiffness -30%','Matched','Stiffness +30%'])):
            y=[lookup[p,m].get('speed_steady_contact_mean_mm_s') for m in modes]
            ax[1].plot(np.arange(4)+(j-1)*.045,[np.nan if q is None else q for q in y],'-'+marker,color=color,label=label,ms=6,lw=1.2)
        ax[1].axhline(10.,ls=':',color='black',lw=1,label='Nominal desired speed')
        ax[1].set(xticks=np.arange(4),xticklabels=['Contact-gated\nopen-loop DS','New\n0% FF','New\n50% FF','New\n100% FF'],ylabel='Mean signed wiping speed [mm/s]',title='(b) Tangential tracking')
        ax[1].legend(fontsize=8,loc='best');ax[1].grid(alpha=.2)
        title='Common cold start (initial gap 8 mm)' if cohort=='cold' else 'Separate common in-contact initial condition'
        fig.suptitle(title+'; R = 80 mm; 10 N; 10 mm/s',fontsize=11)
        fig.get_layout_engine().set(rect=(0.,.08,1.,.92))
        fig.text(.5,.015,'Fixed 20-24 s window; n=1 trajectory/cell; contact-only means with counts in CSV/JSON. No replicate error bars.',ha='center',fontsize=8)
        stem='RSS_STAGE1_CONTACT_GATED_'+cohort.upper()
        for ext in ['png','pdf']:fig.savefig(report/(stem+'.'+ext),dpi=240)
        plt.close(fig)
    fig,ax=plt.subplots(3,3,figsize=(12.5,8),sharex=True,layout='constrained')
    for i,p in enumerate(['minus30','matched','plus30']):
        for mode,label,color in [('contact_gated_open','Contact-gated open-loop DS','#52525b'),('new_50','New 50% FF','#0072b2')]:
            z=curves.get(('cold',p,mode))
            if z is None:continue
            ax[i,0].plot(z['time'],z['Fn'],color=color,label=label)
            ax[i,1].plot(z['time'],z['gap_mm'],color=color)
            ax[i,2].plot(z['time'],z['speed'],color=color)
        ax[i,0].axhline(10,ls=':',color='black',lw=.7);ax[i,1].axhline(0,ls=':',color='black',lw=.7);ax[i,2].axhline(10,ls=':',color='black',lw=.7)
        ax[i,0].set_ylabel(p+'\nTrue force [N]');ax[i,1].set_ylabel('Signed gap [mm]');ax[i,2].set_ylabel('Signed speed [mm/s]')
        for a in ax[i]:a.grid(alpha=.2);a.set_xlim(0,24)
    ax[0,0].legend(fontsize=7)
    for a in ax[-1]:a.set_xlabel('Native simulation time [s]')
    fig.suptitle('Complete cold traces; no shifted contact clocks or hidden acquisition correction',fontsize=11)
    fig.savefig(report/'COLD_FORCE_GAP_SPEED.png',dpi=170);plt.close(fig)


def window_csv(rows):
    import io
    flat=[]
    for r in rows:
        ww=dict(r['windows'])
        if r['first2s_after_touch'] is not None:ww['contact_aligned_2s']=r['first2s_after_touch']
        for name,w in ww.items():
            f={'cohort':r['cohort'],'plant':r['plant'],'mode':r['mode'],'window':name,'start_s':w['bounds_s'][0],'end_s':w['bounds_s'][1],'n':w['observed_n'],'loaded_n':w['loaded_n'],'air_n':w['air_n'],'loaded_fraction':w['loaded_fraction']}
            for label,key in [('Fn_all','Fn_all_N'),('Fn_loaded','Fn_loaded_N'),('force_error_all','force_error_all10_N'),('force_error_loaded','force_error_loaded10_N'),('signed_speed_all','speed_all_mm_s'),('signed_speed_loaded','speed_loaded_mm_s'),('task_speed_error_all','speed_error_all_mm_s'),('task_speed_error_loaded','speed_error_loaded_mm_s'),('geometric_reference','geometric_desired_all_mm_s'),('geometric_speed_error_all','geometric_speed_error_all_mm_s'),('geometric_speed_error_air','geometric_speed_error_air_mm_s')]:
                unit='N' if label.startswith(('Fn','force')) else 'mm_s';s=w[key]
                f[label+'_mean_'+unit]=None if s is None else s['mean'];f[label+'_RMSE_'+unit]=None if s is None else s['RMSE']
            flat.append(f)
    buf=io.StringIO(newline='');w=csv.DictWriter(buf,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    return buf.getvalue()


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--report-dir',type=Path,default=DOC);a=ap.parse_args()
    report=a.report_dir.resolve();report.mkdir(parents=True,exist_ok=True)
    assert not (report/'NUMBERS_12.json').exists(),'Use a fresh report directory; preserve prior report'
    out=a.out.resolve();state=json.loads((out/'STATUS.json').read_text());assert state['state']=='CLOSED'
    src=json.loads((out/'SOURCE.json').read_text())
    for p,h in src['source_files'].items():assert sha(ROOT/p)==h,p
    c=json.loads((out/'CONFIG.json').read_text());spec=json.loads((out/'BASELINE_SPEC.json').read_text());plan=json.loads((out/'PLAN.json').read_text())
    prior=json.loads((ROOT/'docs/rss_stage1_ds_comparison_20261203/PLOT_DATA.json').read_text());prior={r['plant']+'__'+r['mode']:r for r in prior['rows']}
    rows=[];curves={};witness={};initials={}
    for cell in state['cells']:
        row,curve,wit=analyze(cell,c,spec,plan,initials)
        if curve is not None:curves[row['cohort'],row['plant'],row['mode']]=curve
        if wit is not None:witness[row['id']]=wit
        if cell.get('reused'):
            old=prior[cell['id']]
            for key,oldkey in [('Fn_steady_contact_mean_N','Fn_mean_N'),('Fn_steady_contact_RMSE_N','Fn_RMSE_N'),('speed_steady_contact_mean_mm_s','speed_mean_mm_s'),('speed_steady_contact_RMSE_mm_s','speed_RMSE_mm_s')]:assert abs(row[key]-old[oldkey])<1e-12
        rows.append(row)
        print(json.dumps({k:row.get(k) for k in ['cohort','plant','mode','status','data_status','contact_steady_status','native_n','steady_native_n','steady_loaded_n','Fn_steady_contact_mean_N','Fn_steady_contact_RMSE_N','speed_steady_contact_mean_mm_s','desired_steady_mean_mm_s','speed_steady_contact_RMSE_mm_s','first_geometry_contact_s','first_physical_loaded_s','cold_peak_true_N','cold_peak_s','first_force_band_entry_s','first_force_band_confirmation_END_s','geometry_switch_count','physical_loaded_fraction','slew_limited_n']},allow_nan=False),flush=True)
    flatkeys=['cohort','plant','mode','status','contact_steady_status','independent_repeats','native_n','steady_native_n','steady_loaded_n','Fn_steady_all_mean_N','Fn_steady_contact_mean_N','Fn_steady_contact_RMSE_N','speed_steady_all_mean_mm_s','speed_steady_contact_mean_mm_s','desired_steady_mean_mm_s','speed_steady_contact_RMSE_mm_s','first_geometry_contact_s','first_physical_loaded_s','first_force_band_entry_s','first_force_band_confirmation_END_s','cold_peak_true_N','cold_peak_s','posttouch_peak_true_N','posttouch_peak_s','geometry_switch_count','physical_loaded_fraction','longest_loaded_s','amplitude_limited_n','slew_limited_n']
    primary=[{k:r.get(k) for k in flatkeys} for r in rows if r['cohort']=='cold'];aux=[{k:r.get(k) for k in flatkeys} for r in rows if r['cohort']!='cold']
    assert len(primary)==12
    numbers=dict(label='Contact-gated open-loop DS',source_commit=src['source_commit'],base_config_sha256=sha(ROOT/plan['base_config_path']),baseline_spec_sha256=sha(ROOT/plan['baseline_spec_path']),native_dt_s=H,steady_window_s=[20,24],aligned_window_s=[0,2],units={'force':'N','speed':'mm/s','time':'s'},null_means='No contact samples, missing data or incomplete scoring window; never zero-filled',independent_repeats_per_cell=1,primary_rows=primary,auxiliary_rows=aux,auxiliary_executed=state['auxiliary_triggered'])
    write(report/'NUMBERS_12.json',numbers);write(report/'ALL_METRICS.json',dict(cases=rows,initial_physical_by_cohort=initials,all_checks=True))
    write(report/'CONTACT_BOUNDARY_WITNESSES.json',witness)
    (report/'WINDOW_METRICS.csv').write_bytes(window_csv(rows).encode())
    for name,rr in [('SUMMARY_12.csv',primary),('AUXILIARY.csv',aux)]:
        if not rr:continue
        with (report/name).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=flatkeys);w.writeheader();w.writerows(rr)
    with gzip.open(report/'CURVES_100HZ.csv.gz','wt',newline='') as f:
        w=csv.writer(f);w.writerow(['cohort','plant','mode','time_s','Fn_true_N','gap_mm','signed_speed_mm_s','desired_mm_s','geometry_contact','bias_mm_s'])
        for (cohort,p,mode),z in curves.items():
            for vals in zip(z['time'],z['Fn'],z['gap_mm'],z['speed'],z['desired'],z['geo'],z['bias_mm_s']):w.writerow([cohort,p,mode,*vals])
    figures(rows,curves,report)
    print('CLOSED_CONTACT_GATED_ANALYSIS_COMPLETE',flush=True)


if __name__=='__main__':
    try:main()
    except Exception as e:
        p=DOC/'FIRST_ANALYSIS_FAILURE.json'
        if not p.exists():write(p,dict(reason=str(e),traceback=traceback.format_exc()))
        raise
