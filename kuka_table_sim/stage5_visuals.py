"""Read-only Stage5 screening/applied plots and one independently initialized replay."""
from __future__ import annotations
import argparse,csv,hashlib,json
from collections import Counter
from pathlib import Path
from unittest.mock import patch
import numpy as np

def read(path,default=None):
    return json.loads(Path(path).read_text()) if Path(path).is_file() else default

def number(value):
    try:return float(value) if value not in (None,'','null','None') else None
    except (ValueError,TypeError):return None

def boolean(value):return value is True or str(value).lower()=='true'

def failure_category(value):
    text=json.dumps(value).lower()
    if value is None:return 'none'
    if 'yield' in text and ('power' in text or 'positive' in text):return 'Yield power'
    if any(k in text for k in ['floor','energy','budget','balance']):return 'budget'
    if any(k in text for k in ['handoff','not_stopped','membership','continuation']):return 'Brake membership'
    if any(k in text for k in ['force','joint','workspace','physical','contact']):return 'physical'
    if any(k in text for k in ['qp','solver','timeout','reject','infeasible']):return 'QP/status'
    return 'other/status'

def normalize_applied(summary,folder):
    """Mask unexecuted/never-Yield metrics using actual saved tick modes."""
    folder=Path(folder);ticks=read(folder/'ticks.json',[])
    modes=[r.get('mode') for r in ticks]
    native_rows=int(summary.get('metrics',{}).get('native_rows',0) or 0)
    if native_rows==0 and (folder/'physical_log.npz').is_file():
        with np.load(folder/'physical_log.npz',allow_pickle=False) as a:native_rows=len(a['t'])if't'in a.files else 0
    executed=native_rows>0 and bool(ticks)
    yielded=executed and any(m in ('Yield','TerminalYield') for m in modes)
    metrics=dict(summary.get('metrics',{}))
    if not executed:metrics={k:None for k in metrics}
    if not yielded:
        for k in list(metrics):
            if 'yield' in k.lower():metrics[k]=None
    return dict(case_id=summary.get('case_id',folder.name),evidence_kind='applied_supervisor',
        outcome=summary.get('outcome','unknown'),body=summary.get('body'),local_m=summary.get('local_m'),
        direction_world=summary.get('direction_world'),phase_rad=summary.get('phase_rad'),
        magnitude_N=summary.get('magnitude_N'),input_kind=summary.get('input_kind'),
        applied_native_rows=native_rows,actual_Yield_entered=yielded,metrics=metrics,
        first_failure=summary.get('first_failure'),failure_category=failure_category(summary.get('first_failure')),
        artifact_dir=str(folder.resolve()),source_sha=summary.get('source_sha'),
        initial_reserves_J=summary.get('initial_reserves_J'),
        reserve_error_E_J=metrics.get('reserve_error_E_J'),reserve_error_H_J=metrics.get('reserve_error_H_J'))

def load(screen_root,applied_root):
    screen_root,applied_root=Path(screen_root),Path(applied_root)
    with (screen_root/'screen.csv').open() as f:screen=list(csv.DictReader(f))
    for r in screen:
        r['open_complete']=boolean(r['open_complete']);r['backup_feasible']=boolean(r['backup_feasible'])
        r['magnitude_N']=float(r['magnitude_N']);r['first_violation']=json.loads(r['first_violation'])
    applied=[]
    for group in ['applied','applied_supplemental']:
        for p in sorted((applied_root/group).glob('*/summary.json')):
            applied.append(normalize_applied(read(p,{}),p.parent))
    return screen,applied

def plots(screen,applied,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap,BoundaryNorm
    from matplotlib.patches import Patch
    groups=sorted(set((r['phase_index'],r['site'],r['frame'],r['direction_name']) for r in screen))
    amplitudes=sorted(set(r['magnitude_N'] for r in screen));panels=[]
    for key in ['open_complete','backup_feasible']:
        matrix=np.full((len(groups),len(amplitudes)),np.nan)
        for r in screen:
            i=groups.index((r['phase_index'],r['site'],r['frame'],r['direction_name']));j=amplitudes.index(r['magnitude_N'])
            matrix[i,j]=1. if r[key] else 0.
        panels.append(matrix)
    fig,axes=plt.subplots(1,2,figsize=(14,11),sharey=True)
    cmap=ListedColormap(['#c76a67','#57977b']);cmap.set_bad('#e8ebee')
    for ax,m,title in zip(axes,panels,['SCREEN: original open prefix completion','SCREEN: hypothetical common-backup feasibility']):
        ax.imshow(np.ma.masked_invalid(m),aspect='auto',cmap=cmap,vmin=0,vmax=1)
        ax.set_xticks(range(len(amplitudes)),[f'{a:g}' for a in amplitudes]);ax.set_xlabel('Declared input amplitude (N), not necessarily achieved')
        ax.set_title(title,fontsize=11)
        for i,j in zip(*np.where(np.isfinite(m))):ax.text(j,i,'Y'if m[i,j] else'N',ha='center',va='center',fontsize=8)
    axes[0].set_yticks(range(len(groups)),['p'+p+' / '+s+' / '+f+' / '+d for p,s,f,d in groups],fontsize=7)
    fig.legend(handles=[Patch(color='#57977b',label='finite screen check passed'),Patch(color='#c76a67',label='screen check failed/not feasible'),Patch(color='#e8ebee',label='untested')],loc='lower center',ncol=3,fontsize=9)
    fig.suptitle('62 SCREEN rows — open trajectory and hypothetical backup are distinct; no applied-envelope claim')
    fig.tight_layout(rect=(0,.04,1,.96));fig.savefig(out/'screening_grid.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(17,13),sharey=True);y=np.arange(len(applied));names=[r['case_id']for r in applied]
    categories=['pass','physical','budget','Brake membership','Yield power','QP/status','other/status'];colors=['#57977b','#cd765b','#aa6b9b','#bc9856','#a84d5d','#6d81b3','#999999']
    for i,r in enumerate(applied):
        category='pass'if r['outcome']=='pass'else r['failure_category'];category=category if category in categories else'other/status'
        axes[0,0].barh(i,1,color=colors[categories.index(category)])
        axes[0,0].text(.02,i,f"{r['outcome']} | native {r['applied_native_rows']} | Y "+('yes'if r['actual_Yield_entered']else'N/A'),va='center',fontsize=7)
    axes[0,0].set_xlim(0,1.05);axes[0,0].set_xticks([]);axes[0,0].set_title('APPLIED supervisor outcomes / actual evidence coverage')
    axes[0,0].set_yticks(y,names,fontsize=7)
    get=lambda k:np.array([number(r['metrics'].get(k)) if number(r['metrics'].get(k)) is not None else np.nan for r in applied])
    axes[0,1].plot(get('min_bE_J'),y,'o',label='min bE (J)');right=axes[0,1].twiny();right.plot(get('min_BH_J')*1e3,y,'x',color='#91509a',label='min BH (mJ)');right.set_xlabel('min BH (mJ)',color='#91509a');axes[0,1].set_xlabel('min bE (J)');axes[0,1].set_title('Observed ledger minima; initial-halt metrics N/A',pad=38)
    axes[1,0].plot(get('max_positive_Yield_pH_W')*1e3,y,'o',color='#a54169')
    for i,r in enumerate(applied):
        if not r['actual_Yield_entered']:axes[1,0].text(0,i,'N/A: no applied Yield',va='center',fontsize=7,color='#777777')
    axes[1,0].set_xlabel('max positive actual Yield pH (mW)');axes[1,0].set_title('Yield only where actual ticks enter fixed Yield')
    for key,label,marker in [('ledger_error_J','ledger closure','o'),('original_verifier_vs_actual_debit_error_J','original verifier vs actual','x'),('model_prefix_debit_error_max_J','mismatched model vs original prefix','+')]:axes[1,1].plot(get(key),y,marker,label=label,ms=5)
    axes[1,1].set_xscale('symlog',linthresh=1e-15);axes[1,1].set_xlabel('Energy error (J); symlog, true zero retained');axes[1,1].set_title('Distinct energy checks; reserve-error fields remain N/A if absent');axes[1,1].legend(fontsize=7)
    for ax in axes.flat:ax.grid(True,alpha=.15)
    axes[0,0].invert_yaxis()
    fig.legend(handles=[Patch(color=c,label=k)for k,c in zip(categories,colors)],loc='lower center',ncol=7,fontsize=8)
    fig.suptitle(f'{len(applied)} independent APPLIED cases — tested grid only; not a uniform envelope',fontsize=14)
    fig.tight_layout(rect=(0,.04,1,.96));fig.savefig(out/'applied_results.png',dpi=170);plt.close(fig)

def render_case(folder,out):
    from PIL import ImageDraw
    from . import continuous_demo_visuals as base
    summary=read(Path(folder)/'summary.json',{});case=summary.get('case_id',Path(folder).name)
    class CaseRun(base.RecordedDemo):
        def __init__(self,root):super().__init__(root);self.completed=self.summary.get('outcome')=='pass'
    class CaseLayout(base.Layout):
        def compose(self,*a,**kw):
            image=super().compose(*a,**kw);from PIL import Image
            im=Image.fromarray(image);d=ImageDraw.Draw(im);d.rectangle((0,0,1279,39),fill='#f3f6fa')
            d.text((14,8),f'Stage5 | {case} | independently initialized DIRECT-WRENCH replay',font=base._font(19,True),fill='#233244')
            return np.asarray(im)
    with patch.object(base,'RecordedDemo',CaseRun),patch.object(base,'Layout',CaseLayout):result=base.render_video(folder,out,backend='native')
    result.update(case_id=case,evidence_kind='applied_supervisor',input_kind='direct_smooth',independently_initialized=True,
        source_outcome=summary.get('outcome'),source_body=summary.get('body'),source_local_m=summary.get('local_m'),
        stage5_wrapper_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        native_renderer_source_sha256=hashlib.sha256(Path(base.__file__).read_bytes()).hexdigest())
    Path(out).with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n');return result

def process(screen_root,applied_root,out,video_case=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);screen,applied=load(screen_root,applied_root);plots(screen,applied,out)
    fields=['case_id','evidence_kind','outcome','body','local_m','direction_world','phase_rad','magnitude_N','applied_native_rows','actual_Yield_entered','failure_category','first_failure','reserve_error_E_J','reserve_error_H_J','artifact_dir']
    with (out/'applied_coverage.csv').open('w')as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        for row in applied:writer.writerow({k:json.dumps(row[k])if isinstance(row.get(k),(dict,list))else row.get(k)for k in fields})
    report=dict(scope='tested deterministic grid only; screening open prefixes, hypothetical backups and applied supervisor evidence remain separate',
        screen=dict(rows=len(screen),open_complete=sum(r['open_complete']for r in screen),hypothetical_backup_feasible=sum(r['backup_feasible']for r in screen),
            first_violations=[dict(case_id=r['case_id'],declared_magnitude_N=r['magnitude_N'],native_prefix_s=number(r['actual_native_prefix_s']),first_violation=r['first_violation'])for r in screen if not r['open_complete']]),
        applied=dict(rows=len(applied),outcomes=dict(Counter(r['outcome']for r in applied)),actual_Yield_cases=sum(r['actual_Yield_entered']for r in applied),cases=applied),
        normalization='Track-only raw Yield zeros masked N/A using actual tick modes; zero-native initial halts have all physical metrics N/A',
        source_screen_csv_sha256=hashlib.sha256((Path(screen_root)/'screen.csv').read_bytes()).hexdigest())
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    if video_case:
        result=render_case(video_case,out/'representative_direct_wrench.mp4');report['representative_video']=dict(path=result['video'],bytes=result['bytes'],sha256=result['sha256'],decoded_frames=result['qa']['decoded_frames'])
        (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return dict(out=str(out),screen=report['screen']['rows'],applied=report['applied']['outcomes'],video=report.get('representative_video'))

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--screen-root',type=Path,required=True);p.add_argument('--applied-root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--video-case',type=Path);a=p.parse_args(argv)
    print(json.dumps(process(a.screen_root,a.applied_root,a.out,a.video_case),sort_keys=True));return 0

if __name__=='__main__':raise SystemExit(main())
