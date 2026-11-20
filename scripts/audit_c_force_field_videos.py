"""Independently read back finished C clips against their frozen actual rows."""
from pathlib import Path
import csv
import hashlib
import json
import subprocess

import numpy as np

from scripts.render_c_force_field_videos import OUTPUT, STUDY, SOURCE, FPS, sha, write, mp4_encoding


def audit(out=OUTPUT):
    manifest = json.loads((out/'MANIFEST.json').read_text())
    assert manifest['simulation_source_commit'] == SOURCE
    for name, expected in manifest['source_files_sha256'].items():
        assert sha(Path(__file__).resolve().parents[1]/name) == expected, name
    all_raw, all_derived, all_modes = {}, {}, {}
    for pair in ['S4_oblique', 'S3_normal']:
        for arm in ['OFF','ON']:
            key = pair+'_'+arm
            with np.load(STUDY/'runs'/key/'physical_log.npz',allow_pickle=False) as z:
                all_raw[key] = {name:z[name].copy() for name in z.files}
            with np.load(STUDY/'derived'/str(key+'.npz'),allow_pickle=False) as z:
                all_derived[key] = {name:z[name].copy() for name in z.files}
            ticks = json.loads((STUDY/'runs'/key/'ticks.json').read_text())
            all_modes[key] = np.repeat([x['mode'] for x in ticks],4)
    total_rows = 0; results = []
    for video in manifest['videos']:
        path = out/video['filename']
        assert sha(path) == video['sha256'] and path.stat().st_size == video['bytes']
        assert mp4_encoding(path) == video['encoding']
        records = json.loads(path.with_suffix('.frames.json').read_text())
        assert sha(path.with_suffix('.frames.json')) == video['frames_json_sha256']
        assert sha(path.with_suffix('.frames.csv')) == video['frames_csv_sha256']
        assert len(records) == video['full_decode']['decoded_frames'] == video['frames']
        assert video['full_decode']['decode_ok']
        assert video['duration_s'] == video['full_decode']['duration_s'] == len(records)/FPS
        previous = None; pose_sequences = {}; segment_rows = {}
        csv_expected = []
        for n, record in enumerate(records):
            assert record['frame'] == n and record['video_time_s'] == n/FPS
            requested = record['requested_native_time_s']
            rate = record['playback_rate']; segment = record['segment']
            if previous and previous['segment'] == segment:
                assert abs(requested-previous['requested_native_time_s']-rate/FPS) < 1e-10
            for sample in record['actual_rows']:
                key = sample['run']; i = sample['native_index']; raw = all_raw[key]; derived = all_derived[key]
                assert sample['native_time_s'] == raw['t'][i]
                assert -1e-10 <= requested-raw['t'][i] <= .00025+1e-10
                assert sample['mode'] == all_modes[key][i]
                assert sample['table_Fn_N'] == raw['task_force'][i,2]
                assert sample['human_force_norm_N'] == float(np.linalg.norm(raw['human_force'][i]))
                for field, array in [('human_force_world_N',raw['human_force']),('point_world_m',raw['human_point']),
                                     ('point_velocity_world_m_s',raw['human_velocity']),('diagnostic_target_world_m_s',derived['target'])]:
                    assert np.array_equal(sample[field],array[i]),(field,key,i)
                pose_sequences.setdefault(key,[]).append(i)
                csv_expected.append({**record,**sample})
                total_rows += 1
            if len(record['actual_rows']) == 2:
                left,right = record['actual_rows']
                assert left['native_index'] == right['native_index']
                assert left['native_time_s'] == right['native_time_s']
            segment_rows.setdefault(segment,[]).append(record)
            previous = record
        with path.with_suffix('.frames.csv').open() as f:
            actual_csv = list(csv.DictReader(f))
        assert len(actual_csv) == len(csv_expected)
        for a,b in zip(actual_csv,csv_expected):
            for key,value in a.items():
                if key in ['segment','run','mode']: assert value == b[key]
                else: assert float(value) == b[key]
        if path.name == 'C_S3_failure_actual.mp4':
            micro = segment_rows['event_replay_0.0075x']
            ids = [r['actual_rows'][0]['native_index'] for r in micro]
            assert len(ids) == 128 and np.all(np.diff(ids)==1)
            raw = all_raw['S3_normal_ON']
            assert sum(raw['task_force'][ids,2]>15) == 66
            root = int(np.flatnonzero(all_modes['S3_normal_ON']!='Track')[0])
            peak = int(np.argmax(raw['task_force'][:,2]))
            assert root in ids and peak in ids
            for segment,count in [('PAUSED_actual_peak',60),('PAUSED_final_Recover',45)]:
                rows = segment_rows[segment]
                assert len(rows) == count and all(r['playback_rate']==0 for r in rows)
                indices = [r['actual_rows'][0]['native_index'] for r in rows]
                assert len(set(indices)) == 1
            assert segment_rows['PAUSED_actual_peak'][0]['actual_rows'][0]['native_index'] == peak
            additional = [r for r in micro if r['actual_rows'][0]['native_index'] in [root-1,root,peak-1]]
            qa = out/'QA'/path.stem
            selected = [r['frame'] for r in additional]
            process = subprocess.run([str(out/'work/decode_selected'),str(path),str(qa),','.join(map(str,selected)),str(FPS)],
                                     capture_output=True,text=True,timeout=90)
            (out/'work/additional_event_decode.log').write_text(process.stdout+process.stderr)
            assert process.returncode == 0,process.stderr
            decoded = json.loads(process.stdout.strip().splitlines()[-1])
            for row in decoded:
                row['sha256'] = sha(row['path'])
                row['actual_frame_record'] = records[row['encoded_frame']]
            write(qa/'EXACT_ROOT_AND_CROSSING_FRAMES.json',decoded)
        for selected in video['decoded_representative_frames']:
            assert sha(selected['path']) == selected['sha256']
            assert selected['actual_frame_record'] == records[selected['encoded_frame']]
        results.append(dict(filename=path.name,frames=len(records),duration_s=len(records)/FPS,
                            source_qpos_sequence_sha256={key:hashlib.sha256(all_raw[key]['q'][ids].tobytes()).hexdigest()
                                                         for key,ids in pose_sequences.items()},
                            segments={key:dict(frame_start=rows[0]['frame'],frame_end_exclusive=rows[-1]['frame']+1,
                                              video_start_s=rows[0]['video_time_s'],video_end_exclusive_s=(rows[-1]['frame']+1)/FPS,
                                              rate=rows[0]['playback_rate'],actual_first_native_s=rows[0]['actual_rows'][0]['native_time_s'],
                                              actual_last_native_s=rows[-1]['actual_rows'][0]['native_time_s'])
                                      for key,rows in segment_rows.items()}))
    result = dict(status='PASS',simulation_source_commit=SOURCE,actual_rows_checked=total_rows,
                  exact_frame_values_and_CSV_match_raw=True,synchronized_pair_clocks=True,
                  no_pose_interpolation_or_hypothetical_rows=True,
                  all_66_native_over15_samples_present_in_micro_replay=True,
                  decoded_video_codec_SPS_420_8bit_faststart_verified=True,
                  videos=results,audit_source_sha256=sha(__file__))
    write(out/'RAW_READBACK.json',result)
    print(json.dumps(result,indent=2))


if __name__ == '__main__': audit()
