"""Close the completed revised-DS evidence; pure saved-array/report processing."""
from pathlib import Path
import json,hashlib,os
import numpy as np
from scripts.analyze_revised_ds import arrays,stretches,stats

ROOT=Path(__file__).resolve().parents[1];D=ROOT/'docs/revised_ds_20261203';B=ROOT/'results/track-compliance/outputs/revised_rss_ds_20261203'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')

def main():
    primary=json.loads((D/'FINAL_CLOSED_AUDIT_ENRICHED.json').read_text());rev=json.loads((D/'REVERSAL_CLOSED_AUDIT.json').read_text())
    cases=primary['cases']+rev['cases'];supp=[]
    ref=arrays(B/'matrix_attempt03/matched_beta_on')
    for case in rev['cases']:
        r=B/'reversal_pair_attempt01'/case['case'];z=arrays(r);initial=json.loads((r/'INITIAL.json').read_text());n=44000
        reference=(ref if case['case']=='reverse8N_matched' else arrays(B/'matrix_attempt03/stiffness_minus30_beta_on'))
        columns=set(z)&set(reference);assert len(columns)==len(z)==len(reference)
        for k in columns:assert np.array_equal(z[k][:n],reference[k][:n]),k
        ell=z['v_wipe']/np.linalg.norm(z['v_wipe'],axis=1)[:,None];reverse=np.einsum('ij,ij->i',z['task_velocity'],ell)<0
        after=z['time']>=12.6;wipe=after&(z['Fn_true']>=8)&(z['Fn_true']<=12)&(z['gap']<0)&(z['tangent_speed']>0)
        longest=max((b-a for a,b in stretches(wipe)),default=0)
        supp.append(dict(case=case['case'],prefix_0_to_11s_all_columns_exact=True,prefix_columns=len(columns),
            reverse_native=int(reverse.sum()),reverse_duration_s=float(reverse.sum()*.00025),valid_mu_while_reverse=int((reverse&z['u_mu']).sum()),
            reverse_FF_peak_N=float(np.linalg.norm(z['Fff'][reverse],axis=1).max()),minimum_signed_speed_m_s=float(z['tangent_speed'].min()),
            post_release_continuous_forward_loaded_s=longest*.00025,
            post_release_signed_arc_m=float(z['tangent_speed'][after].sum()*.00025),post_release_mean_speed_m_s=float(z['tangent_speed'][after].mean()),
            total_torque_limit_interventions=int(z['intervened'].sum())))
    allocated={};native_counts={}
    for folder in B.iterdir():
        if not folder.is_dir():continue
        seen=set();total=0
        for p in folder.rglob('*'):
            if not p.is_file():continue
            s=p.stat();key=(s.st_dev,s.st_ino)
            if key not in seen:total+=s.st_blocks*512;seen.add(key)
        allocated[folder.name]=total
        for p in folder.glob('*/native/manifest.json'):native_counts[str(p.parent.parent.relative_to(B))]=json.loads(p.read_text())['rows']
    decisive=dict(final_cases=cases,reversal_supplement=supp,final_complete_cases=len(cases),final_native_intervals=sum(x['logged_native'] for x in cases),
        all_case_duration_s=24.,controller_dt_s=.00025,DAQ_dt_s=.00025,CSV_dt_s=.001,
        all_final_initial_q_equal=all(x['initial_q']==cases[0]['initial_q'] for x in cases),all_final_noise_equal=len(set(x['noise_sha256'] for x in cases))==1,
        prior_source_and_measurement_failures_retained=True,storage_allocated_bytes=allocated,all_logged_native_by_attempt=native_counts,
        standalone_nominal=True,QP_Brake_tank_calls=0,source_scope='Run launched on d9235cc plus explicit new-file SHA pins; final source commit records identical bytes, not a claim it existed at launch')
    save(D/'DECISIVE_METRICS.json',decisive)
    # Separate readable diagnostic panels; all10maincases remain in original full plot.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folders=[B/'matrix_attempt03/lift_release_matched',B/'matrix_attempt03/lift_release_stiffness_minus30',B/'reversal_pair_attempt01/reverse8N_matched',B/'reversal_pair_attempt01/reverse8N_stiffness_minus30']
    fig,axs=plt.subplots(4,3,figsize=(15,12))
    for rr,path in enumerate(folders):
        z=arrays(path);sl=slice(None,None,8);t=z['time'][sl];F=z['Fn_true'][sl]
        axs[rr,0].plot(t,F,label='True Fn');axs[rr,0].plot(t,z['Fref'][sl],'--',label='Applied Fref');axs[rr,0].plot(t,z['Fn_measured'][sl],alpha=.3,label='Wrist FT');axs[rr,0].set_ylabel(path.name+'\nForce [N]')
        axs[rr,1].plot(t,1000*z['gap'][sl],label='Signed gap [mm]');axs[rr,1].plot(t,1000*z['tangent_speed'][sl],label='Signed wipe speed [mm/s]')
        axs[rr,2].plot(t,np.linalg.norm(z['human_force'][sl],axis=1),label='Actual human |F| [N]');axs[rr,2].plot(t,np.linalg.norm(z['Fff'][sl],axis=1),label='Tangential FF [N]');axs[rr,2].plot(t,z['model_ff'][sl],label='Normal model FF [N]')
        for ax in axs[rr]:ax.grid(alpha=.25);ax.set_xlim(7,20);ax.set_xlabel('Actual simulation time [s]');ax.legend(fontsize=7)
    fig.tight_layout();fig.savefig(D/'DISTURBANCE_DIAGNOSTICS.png',dpi=130);plt.close(fig)
    print(json.dumps(dict(final_complete_cases=len(cases),final_native_intervals=decisive['final_native_intervals'],reversal_supplement=supp,allocated_bytes=sum(allocated.values())),indent=2))
if __name__=='__main__':main()
