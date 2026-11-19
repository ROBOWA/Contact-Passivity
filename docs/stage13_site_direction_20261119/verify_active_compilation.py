"""Independent source-index/account/port check of every compilation frame.

Saved data and native FK only; no dynamics or media edits.
"""
import argparse,csv,json
from pathlib import Path

import mujoco
import numpy as np

from kuka_table_sim.stage13_evidence import active_samples,sha


def verify(plan_path,video,out):
    plan_path,video,out=map(Path,(plan_path,video,out))
    if out.exists():raise FileExistsError(out)
    meta=json.loads(video.with_suffix('.json').read_text())
    records=list(csv.DictReader(video.with_suffix('.frames.csv').open()))
    assert sha(video)==meta['sha256'] and sha(video.with_suffix('.frames.csv'))==meta['per_frame_csv_sha256']
    plan=json.loads(plan_path.read_text());case_rows=[];cursor=0
    errors={k:0. for k in ('source_time_s','source_step_end_s','force_N','force_norm_N','pH_W','E_J','H_J','raw_E_J','raw_H_J','point_FK_m')}
    minimum_F=np.inf;checks=[]
    for case in plan['cases']:
        root=Path(case['run_path']);inputs=json.loads((root/'inputs.json').read_text())
        ticks=json.loads((root/'ticks.json').read_text());tt=np.array([r['t_s'] for r in ticks])
        cfg=json.loads((root/'config.json').read_text())['config']
        assert cfg['human_body']==case['site']['body']
        np.testing.assert_array_equal(cfg['human_local'],case['site']['local_m'])
        with np.load(root/'physical_log.npz',allow_pickle=False) as z:
            names=('t','t_end','q','human_point','human_force','p_H','E_c_start','B_H_start','E_c','b_E')
            a={k:z[k].copy() for k in names}
        mask=active_samples(a['t'],a['t_end'],a['human_force'],inputs,float(meta['force_tolerance_N']))
        ids=np.flatnonzero(mask);groups=[] if not len(ids) else np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)
        stride=round(float(meta['playback_rate_sim_s_per_video_s'])/float(meta['fps'])/.00025)
        expected=np.concatenate([g[::stride] for g in groups]) if groups else np.array([],int)
        rows=[r for r in records if r['case_id']==case['case_id']]
        assert len(rows)==len(expected) and len(rows)>0
        model=mujoco.MjModel.from_binary_path(str(root/'native_model.mjb'));data=mujoco.MjData(model)
        bid=model.body(cfg['human_body']).id;local=np.asarray(cfg['human_local'])
        emin=float(np.median(a['E_c']-a['b_E']))
        for row,index in zip(rows,expected):
            i=int(index);assert int(row['compiled_frame'])==cursor
            assert int(row['source_native_index'])==i and mask[i]
            assert row['body']==case['site']['body'] and row['site_id']==case['site_id'] and row['direction_id']==case['direction_id']
            assert row['window_active_and_nonzero']=='True' and row['mode']!='Halted'
            assert abs(float(row['compiled_time_s'])-cursor/float(meta['fps']))<1e-12
            tick=ticks[max(0,int(np.searchsorted(tt,a['t'][i]+1e-9,side='right')-1))]
            assert row['mode']==tick['mode']
            for key,value in [('source_time_s',float(row['actual_sim_time_s'])-a['t'][i]),
                ('source_step_end_s',float(row['actual_step_end_s'])-a['t_end'][i]),
                ('force_N',max(abs(float(row[f'force_{ax}_N'])-a['human_force'][i,j]) for j,ax in enumerate('xyz'))),
                ('force_norm_N',float(row['force_norm_N'])-np.linalg.norm(a['human_force'][i])),
                ('pH_W',float(row['pH_W'])-a['p_H'][i]),
                ('E_J',float(row['available_E_start_J'])-(a['E_c_start'][i]-emin)),
                ('H_J',float(row['H_start_J'])-a['B_H_start'][i]),
                ('raw_E_J',float(row['raw_E_switch_J'])-tick['raw_theta_J'][0]),
                ('raw_H_J',float(row['raw_H_switch_J'])-tick['raw_theta_J'][1])]:
                errors[key]=max(errors[key],abs(float(value)))
            minimum_F=min(minimum_F,float(row['force_norm_N']))
            data.qpos[:]=a['q'][i];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
            point=data.xpos[bid]+data.xmat[bid].reshape(3,3)@local
            errors['point_FK_m']=max(errors['point_FK_m'],float(abs(point-a['human_point'][i]).max()))
            assert float(row['site_mapping_error_m'])<=1e-9
            cursor+=1
        case_rows.append(dict(case_id=case['case_id'],frames=len(rows),first_native_index=int(expected[0]),last_native_index=int(expected[-1]),
            first_source_t_s=float(a['t'][expected[0]]),last_source_t_s=float(a['t'][expected[-1]]),
            source_step_end_s=float(a['t_end'][expected[-1]]),native_stride=stride,body=cfg['human_body'],local_m=cfg['human_local']))
    assert cursor==len(records)==meta['frames']
    assert len(case_rows)==len(meta['shots'])==len(plan['cases'])
    assert minimum_F>float(meta['force_tolerance_N'])
    assert max(errors.values())<=1e-10,errors
    assert meta['QA']['decode_ok'] and meta['QA']['decoded_frames']==cursor
    result=dict(schema='stage13-independent-all-frame-readback-v1',passed=True,frames=cursor,cases=len(case_rows),
        encoded_seconds=cursor/float(meta['fps']),force_tolerance_N=meta['force_tolerance_N'],minimum_encoded_force_N=minimum_F,
        actual_source_max_errors=errors,per_case=case_rows,
        assertions=['all frames map to complete active nonzero actually applied native substeps',
            'no prepush/inactive gap/afterhalt/repeated endpoint or title frames',
            'exact uniform native stride per bout; compiled frame/time count/order complete',
            'actual force/pH/start-E/start-H/same-time-raw thresholds match source',
            'actual declared body/local point independently matches native FK',
            'master whole-decode count matches source-frame manifest'],
        account_plot_ranges=meta['account_plot_ranges'],account_plot_colors=meta['account_plot_colors'],
        plot_scope='same frozen layout draws both accounts on every frame; physical/source readback checked for all frames, sampled encoded images separately inspected',
        video=dict(path=str(video.resolve()),bytes=video.stat().st_size,sha256=sha(video)),
        sources=dict(plan_sha256=sha(plan_path),frame_csv_sha256=sha(video.with_suffix('.frames.csv')),metadata_sha256=sha(video.with_suffix('.json'))),
        reader=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)))
    out.write_text(json.dumps(result,indent=2)+'\n');return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--plan',required=True,type=Path);p.add_argument('--video',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    a=p.parse_args();r=verify(a.plan,a.video,a.out);print(json.dumps({k:r[k] for k in ('passed','frames','cases','encoded_seconds','minimum_encoded_force_N','actual_source_max_errors')}))
