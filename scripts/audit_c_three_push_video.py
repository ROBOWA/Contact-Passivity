"""Independent readback of finished three-push movie against actual native data."""
import csv
import json
from pathlib import Path
import numpy as np
import mujoco
from scripts.audit_c_three_push import OUT,load,push,read,write,sha
from scripts.render_c_force_field_videos import mp4_encoding


def main():
    target=OUT/'videos';video=target/'C_A_three_pushes_ON_OFF.mp4'
    frames=read(video.with_suffix('.frames.json'));qa=read(target/'VIDEO.json')
    runs={a:load(a) for a in ['OFF','ON']};counts={};events={};native_references=0
    pushes={(arm,name):push(r,name) for arm,r in runs.items() for name in ['weak','medium','strong']}
    native={arm:(mujoco.MjModel.from_binary_path(str(r['path']/'native_model.mjb'))) for arm,r in runs.items()}
    data={arm:mujoco.MjData(m) for arm,m in native.items()};point_FK_error=0.
    expected_fields={'human_force_world_N':'human_force','point_world_m':'human_point','point_velocity_world_m_s':'human_velocity'}
    for number,frame in enumerate(frames):
        assert frame['frame']==number and frame['video_time_s']==number/30
        for s in frame['actual_rows']:
            r=runs[s['run']];a=r['a'];i=s['native_index'];native_references+=1
            assert s['native_time_s']==a['t'][i]
            assert s['mode']==r['modes'][i]
            assert s['table_Fn_N']==a['task_force'][i,2]
            assert s['human_force_norm_N']==r['norm'][i]
            assert s['available_E_J']==a['b_E'][i] and s['H_mJ']==a['B_H'][i]*1000
            for label,key in expected_fields.items():assert np.array_equal(s[label],a[key][i]),(number,label)
            d=data[s['run']];m=native[s['run']];d.qpos[:]=a['q'][i];mujoco.mj_kinematics(m,d)
            body=m.body(r['cfg']['human_body']).id
            actual_point=d.xpos[body]+d.xmat[body].reshape(3,3)@r['cfg']['human_local']
            point_FK_error=max(point_FK_error,float(abs(actual_point-s['point_world_m']).max()))
            assert point_FK_error<1e-12
            if s['push_reached']:
                p=pushes[s['run'],frame['push']];origin=max(0,min(len(a['t'])-1,int(np.searchsorted(a['t'],p['start_s'],side='right')-1)))
                displacement=float((a['human_point'][i]-a['human_point'][origin])@np.asarray(p['fixed_axis_world'])*1000)
                assert displacement==s['fixed_axis_displacement_from_push_onset_mm']
            requested=s['requested_native_time_s']
            expected=max(0,min(len(a['t'])-1,int(np.searchsorted(a['t'],requested,side='right')-1)))
            assert i==expected
            if s['paused']:assert s['playback_rate']==0
            counts[s['mode']]=counts.get(s['mode'],0)+1
    rows=list(csv.DictReader(video.with_suffix('.frames.csv').open()))
    assert len(rows)==native_references
    for frame in frames:
        for s in frame['actual_rows']:
            row=rows.pop(0)
            assert int(row['frame'])==frame['frame'] and int(row['native_index'])==s['native_index']
            assert float(row['table_Fn_N'])==s['table_Fn_N'] and row['mode']==s['mode']
    for name in ['weak','medium','strong']:
        events[name]={}
        for arm,r in runs.items():
            p=pushes[arm,name]
            if not p['reached']:events[name][arm]={'reached':False};continue
            actual=[(f,s) for f in frames if f['push']==name for s in f['actual_rows'] if s['run']==arm]
            # Choose actual rendered sample closest to this round's native force peak;
            # never invent a pose at an unrendered peak.
            ids=np.flatnonzero((r['a']['t']>=p['start_s']-1e-9)&(r['a']['t']<p['protocol_end_s']-1e-9))
            peak=int(ids[np.argmax(r['norm'][ids])])
            f,s=min(actual,key=lambda fs:abs(fs[1]['native_time_s']-r['a']['t'][peak]))
            events[name][arm]={'reached':True,'native_force_peak_time_s':float(r['a']['t'][peak]),'native_force_peak_N':float(r['norm'][peak]),
                'representative_finished_frame':f['frame'],'video_s':f['frame']/30,'rendered_native_s':s['native_time_s'],'rendered_force_N':s['human_force_norm_N']}
    assert sha(video)==qa['sha256'] and qa['full_decode']['decode_ok'] and qa['full_decode']['decoded_frames']==len(frames)
    assert qa['renderer_sha256']==sha(Path(__file__).with_name('render_c_three_push.py'))
    assert qa['source_metrics_sha256']==sha(OUT/'METRICS.json')
    result=dict(status='PASS',native_references=native_references,frames=len(frames),mode_panel_counts=counts,per_push_representatives=events,point_FK_max_error_m=point_FK_error,
        video_sha256=sha(video),encoding=mp4_encoding(video),input_hashes={a:{n:sha(r['path']/n) for n in ['physical_log.npz','ticks.json','inputs.json','config.json']} for a,r in runs.items()},
        scope='all annotated frame values and time-to-row map checked exactly against frozen actual NPZ/JSON; full finished-video decode separately confirmed; no integration')
    write(target/'RAW_READBACK.json',result);print(json.dumps(result,indent=2))


if __name__=='__main__':main()
