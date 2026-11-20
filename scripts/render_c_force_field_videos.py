"""Render frozen C ACTUAL trajectories only; never integrate or call a controller.

Native MuJoCo geometry/kinematics, Pillow charts, existing AVFoundation encoder.
Every encoded frame has an exact saved native-row mapping. No interpolation,
trajectory scaling, simulated force arrows, hypothetical candidate animation,
or closed-loop experiment is performed.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import time

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from kuka_table_sim.continuous_demo_visuals import SWIFT_HELPER
from kuka_table_sim.stage13_video import SELECTED_SWIFT

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / 'results/track-compliance/outputs/force_field_v1/behavior_pairs'
OUTPUT = ROOT / 'results/track-compliance/outputs/force_field_v1/videos'
SOURCE = 'ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3'
FPS = 30
SIZE = (1280, 720)
BLUE, ORANGE = '#2275b2', '#d75a24'
INK, MUTED, MAGENTA = '#172f45', '#516579', '#df2790'
MODE_COLOR = dict(Track='#19784f', Brake='#b14722', Yield='#526584', Recover='#89600b')
CAMERA = dict(lookat=[.27, 0., .34], distance=1.45, azimuth=135., elevation=-24.)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def font(size=15, bold=False):
    # Reuse the already installed plotting package's bundled fonts.
    import matplotlib
    name = 'DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf'
    return ImageFont.truetype(str(Path(matplotlib.get_data_path()) / 'fonts/ttf' / name), size)


def text(draw, xy, value, size=15, fill=INK, bold=False):
    draw.text(xy, value, font=font(size, bold), fill=fill)


class Run:
    def __init__(self, key, plan):
        self.key = key
        self.root = STUDY / 'runs' / key
        self.cfg = next(r['config'] for r in plan['runs'] if r['key'] == key)
        with np.load(self.root / 'physical_log.npz', allow_pickle=False) as z:
            self.a = {k: z[k].copy() for k in z.files}
        with np.load(STUDY / 'derived' / (key + '.npz'), allow_pickle=False) as z:
            self.d = {k: z[k].copy() for k in z.files}
        self.t = self.a['t']
        assert np.array_equal(self.t, self.d['t'])
        assert np.array_equal(self.a['human_point'], self.d['point'])
        assert np.array_equal(self.a['human_force'], self.d['force'])
        ticks = json.loads((self.root / 'ticks.json').read_text())
        self.modes = np.repeat([r['mode'] for r in ticks], 4)
        assert np.array_equal(self.modes, self.d['mode'])
        assert len(self.modes) == len(self.t)
        protocol = json.loads((self.root / 'inputs.json').read_text())[0]
        self.onset, self.release = protocol['time_s'], protocol['end_s']
        direction = np.asarray(self.cfg['planar_direction_world'], float)
        self.direction = direction / np.linalg.norm(direction)
        start = int(np.argmin(abs(self.t - self.onset)))
        self.displacement = (self.a['human_point'] - self.a['human_point'][start]) @ self.direction * 1000
        self.norm = np.linalg.norm(self.a['human_force'], axis=1)
        self.Fn = self.a['task_force'][:, 2]

    def index(self, requested):
        assert self.t[0] - 1e-10 <= requested <= self.a['t_end'][-1] + 1e-10
        # Right-biased lookup strictly uses an actual past/left native sample.
        return min(len(self.t) - 1, max(0, int(np.searchsorted(self.t, requested, side='right') - 1)))

    def record(self, index):
        return dict(run=self.key, native_index=index, native_time_s=float(self.t[index]),
                    mode=str(self.modes[index]), table_Fn_N=float(self.Fn[index]),
                    human_force_norm_N=float(self.norm[index]),
                    human_force_world_N=self.a['human_force'][index].tolist(),
                    point_world_m=self.a['human_point'][index].tolist(),
                    point_velocity_world_m_s=self.a['human_velocity'][index].tolist(),
                    diagnostic_target_world_m_s=self.d['target'][index].tolist(),
                    fixed_offset_displacement_from_input_onset_mm=float(self.displacement[index]))


class Scene:
    def __init__(self, run, width, height):
        self.run, self.width, self.height = run, width, height
        self.model = mujoco.MjModel.from_binary_path(str(run.root / 'native_model.mjb'))
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, width=width, height=height)
        self.camera = mujoco.MjvCamera()
        for name, value in CAMERA.items():
            if name == 'lookat': self.camera.lookat[:] = value
            else: setattr(self.camera, name, value)
        self.body = self.model.body(run.cfg['human_body']).id
        self.error = 0.

    def render(self, index):
        self.data.qpos[:] = self.run.a['q'][index]
        self.data.qvel[:] = self.run.a['qvel'][index]
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        point = self.data.xpos[self.body] + self.data.xmat[self.body].reshape(3, 3) @ self.run.cfg['human_local']
        self.error = max(self.error, float(abs(point - self.run.a['human_point'][index]).max()))
        assert self.error < 1e-12
        self.renderer.update_scene(self.data, camera=self.camera)
        scene = self.renderer.scene
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([.007] * 3),
                           point, np.eye(3).ravel(), np.array([.95, .05, .58, 1.]))
        scene.ngeom += 1
        image = Image.fromarray(self.renderer.render())
        # Project a leader onto the EXACT same material point; visible even if
        # the surface is occluded by the robot. It never moves the physical point.
        c0, c1 = scene.camera[0], scene.camera[1]
        pos = .5 * (c0.pos + c1.pos)
        forward, up = np.asarray(c0.forward), np.asarray(c0.up)
        right = np.cross(forward, up)
        rel = point - pos
        depth = float(rel @ forward)
        scale = self.height * c0.frustum_near / (c0.frustum_top - c0.frustum_bottom)
        x = self.width / 2 + float(rel @ right) / depth * scale
        y = self.height / 2 - float(rel @ up) / depth * scale
        draw = ImageDraw.Draw(image)
        draw.ellipse((x-5, y-5, x+5, y+5), outline=MAGENTA, width=2)
        lx, ly = max(8, min(self.width-155, x-145)), max(10, y-40)
        draw.line((x, y, lx+135, ly+13), fill=MAGENTA, width=2)
        draw.rectangle((lx-3, ly-2, lx+139, ly+21), fill='white')
        text(draw, (lx, ly), 'Human material point', 12, MAGENTA, True)
        return image

    def close(self):
        self.renderer.close()


class Chart:
    """Draw every native trace sample, never video-frame-downsampled data."""
    def __init__(self, width, height, title, start, end, limits, curves, *, reference=None, events=()):
        self.width, self.height = width, height
        self.start, self.end = start, end
        self.box = (47, width-12, 36, height-27)
        self.limits = limits
        self.base = Image.new('RGB', (width, height), 'white')
        d = ImageDraw.Draw(self.base)
        text(d, (8, 5), title, 14, bold=True)
        for f in (0., .5, 1.):
            x, y = self.xy(start+f*(end-start), limits[0]+f*(limits[1]-limits[0]))
            l, r, top, bottom = self.box
            d.line((l, y, r, y), fill='#e3e9ef')
            d.line((x, top, x, bottom), fill='#eef1f4')
            text(d, (3, y-8), f'{limits[0]+f*(limits[1]-limits[0]):g}', 11, MUTED)
            text(d, (max(2, min(width-55, x-24)), bottom+4), f'{start+f*(end-start):.3f}', 11, MUTED)
        if reference is not None:
            y = self.xy(start, reference)[1]
            for x in range(l, r, 7): d.line((x, y, min(x+3, r), y), fill='#9e2637', width=1)
            text(d, (r-52, y-17), f'{reference:g} N', 12, '#9e2637')
        for times, values, color in curves:
            ids = np.flatnonzero((times >= start-1e-10) & (times <= end+1e-10))
            # Native start samples are held to the next native start. All
            # 4 kHz force samples, including the 61.118726 N pulse, are retained.
            pts = []
            for j, i in enumerate(ids):
                x, y = self.xy(float(times[i]), float(values[i]))
                if j: pts.append((x, pts[-1][1]))
                pts.append((x, y))
            if len(pts) > 1: d.line(pts, fill=color, width=2)
        for at, color in events:
            if start <= at <= end:
                x = self.xy(at, limits[0])[0]
                for y in range(top, bottom, 5): d.line((x, y, x, min(y+2, bottom)), fill=color)

    def xy(self, t, value):
        l, r, top, bottom = self.box
        return (l+(t-self.start)/(self.end-self.start)*(r-l),
                bottom-(value-self.limits[0])/(self.limits[1]-self.limits[0])*(bottom-top))

    def frame(self, clock):
        im = self.base.copy(); d = ImageDraw.Draw(im)
        l, r, top, bottom = self.box
        x = int(np.clip(self.xy(clock, self.limits[0])[0], l, r))
        d.line((x, top, x, bottom), fill=INK, width=2)
        return im


def playback(start, end, rate):
    assert start < end and rate > 0
    return start + np.arange(int(math.ceil((end-start)*FPS/rate-1e-9))) * rate/FPS


def event_indices(run):
    root = int(np.flatnonzero(run.modes != 'Track')[0])
    peak = int(np.argmax(run.Fn))
    assert abs(run.t[root]-62.52900000020755) < 1e-10 and run.Fn[root] == 0
    assert abs(run.t[peak]-62.53075000020756) < 1e-10
    assert run.Fn[peak] == 61.11872621449434 and run.norm[peak] == 0
    assert peak == int(np.flatnonzero(run.Fn > 15.)[0])
    assert np.sum(run.Fn > 15.) == 66
    return root, peak


def comparison_layout(runs, scenes, charts, requested, pair):
    im = Image.new('RGB', SIZE, '#f3f6f9'); d = ImageDraw.Draw(im)
    text(d, (16, 8), f'C COMPLIANCE | {pair} | recorded OFF / ON comparison', 23, bold=True)
    text(d, (16, 39), '0.2x playback | Actual native poses only | Scene geometry and displacement at true scale', 16)
    records = []
    for arm, run, scene, x, color in zip(['OFF', 'ON'], runs, scenes, [0, 640], [BLUE, ORANGE]):
        i = run.index(requested); r = run.record(i); records.append(r)
        im.paste(scene.render(i), (x, 134))
        text(d, (x+12, 69), f'{arm}  {r["mode"]}  | native t={r["native_time_s"]:.6f} s', 17, color, True)
        text(d, (x+12, 94), f'|fH|={r["human_force_norm_N"]:.3f} N   table Fn={r["table_Fn_N"]:.3f} N', 15)
        vv, target = run.a['human_velocity'][i]*1000, run.d['target'][i]*1000
        text(d, (x+12, 115), 'vH xyz / target [mm/s]: '+','.join(f'{v:+.1f}' for v in vv)+' / '+','.join(f'{v:+.1f}' for v in target), 12)
    assert records[0]['native_time_s'] == records[1]['native_time_s']
    for k, chart in enumerate(charts): im.paste(chart.frame(records[0]['native_time_s']), (k*426, 455))
    text(d, (14, 646), 'Blue OFF / orange ON | All chart curves retain native samples | OFF target is diagnostic only', 14)
    note = ('S4: positive full-window travel mainly stored Brake/Yield fallback; no successful recovery shown.'
            if pair == 'S4_oblique' else
            'S3: normal ANCHOR OFFSET, not fixed force direction; active response reverses during release.')
    text(d, (14, 671), note, 15, '#913b29', True)
    text(d, (14, 698), 'Magenta: exact contacted link/material point (projection label can show through geometry). Source ee50a5c0.', 12, MUTED)
    return im, records


def failure_layout(run, scene, charts, i, label, detail, root, peak):
    im = Image.new('RGB', SIZE, '#f3f6f9'); d = ImageDraw.Draw(im)
    text(d, (14, 8), 'C S3 FAILURE | ACTUAL EXECUTION ONLY', 24, bold=True)
    text(d, (14, 42), label, 17, '#a33c27', True)
    text(d, (14, 68), detail, 14)
    im.paste(scene.render(i), (0, 132))
    record = run.record(i)
    text(d, (16, 103), f'native t={run.t[i]:.8f} s | {run.modes[i]} | |fH|={run.norm[i]:.6f} N', 17, bold=True)
    color = '#af2b24' if run.Fn[i] > 15 else INK
    text(d, (16, 518), f'ACTUAL table Fn = {run.Fn[i]:.6f} N', 24, color, True)
    text(d, (16, 557), 'Actual 15 N overage: 16.5 ms, all in Brake', 16, '#a33c27', True)
    text(d, (16, 585), 'Root / first Brake: 62.529000 s, Fn=0 N', 16)
    text(d, (16, 613), 'First >15 N = peak: 62.530750 s, 61.118726 N', 16)
    text(d, (16, 640), 'Human force at root and peak: 0 N', 16)
    text(d, (16, 670), 'Scene true scale. Magenta = human material point.', 14)
    for j, chart in enumerate(charts): im.paste(chart.frame(float(run.t[i])), (648, 102+j*167))
    text(d, (659, 611), 'Predicted rejection root 62.529 (violet line).', 14, '#753d97', True)
    text(d, (659, 635), 'Failed hypothetical QP node 62.530: NOT executed.', 14, '#753d97', True)
    text(d, (659, 659), 'Actual stored Brake continuation is shown; then Yield/Recover.', 13)
    text(d, (14, 699), 'A native upper force is advisory; prefix_verified does NOT certify actual Fn <=15 N. No resumed Track.', 13, '#913b29')
    return im, [record]


def compiler(out):
    work = out / 'work'; work.mkdir(exist_ok=True)
    env = dict(os.environ, CLANG_MODULE_CACHE_PATH=str(work / 'module_cache'),
               SWIFT_MODULECACHE_PATH=str(work / 'module_cache'))
    helper = work / 'encode.swift'; helper.write_text(SWIFT_HELPER)
    selected = work / 'selected.swift'; selected.write_text(SELECTED_SWIFT)
    for source, target in [(helper, work/'media_helper'), (selected, work/'decode_selected')]:
        result = subprocess.run(['/usr/bin/swiftc', '-module-cache-path', str(work/'module_cache'),
                                 str(source), '-o', str(target)], env=env, capture_output=True, text=True, timeout=120)
        (work/(source.stem+'_compile.log')).write_text(result.stdout+result.stderr)
        if result.returncode: raise RuntimeError(result.stderr[-2000:])
    return work/'media_helper', work/'decode_selected'


def mp4_encoding(path):
    """Read MP4 atom order and H.264 SPS to verify 8-bit 4:2:0, not guess it."""
    raw = path.read_bytes(); boxes = []; offset = 0
    while offset+8 <= len(raw):
        size, tag = struct.unpack_from('>I4s', raw, offset)
        if size == 1: size = struct.unpack_from('>Q', raw, offset+8)[0]
        elif size == 0: size = len(raw)-offset
        assert size >= 8
        boxes.append(tag.decode()); offset += size
    assert boxes.index('moov') < boxes.index('mdat'), boxes
    avcc = raw.index(b'avcC')+4
    assert raw[avcc] == 1
    n = struct.unpack_from('>H', raw, avcc+6)[0]
    sps = raw[avcc+8:avcc+8+n]
    # Remove emulation-prevention bytes from the SPS payload after NAL header.
    rbsp = sps[1:].replace(b'\x00\x00\x03', b'\x00\x00')
    bits = ''.join(f'{v:08b}' for v in rbsp); cursor = 0
    def read(n):
        nonlocal cursor
        result = int(bits[cursor:cursor+n], 2); cursor += n; return result
    def ue():
        zeros = 0
        while read(1) == 0: zeros += 1
        return (1 << zeros)-1 + (read(zeros) if zeros else 0)
    profile = read(8); read(8); level = read(8); ue()
    chroma, depth_luma, depth_chroma = 1, 8, 8
    if profile in (100, 110, 122, 244, 44, 83, 86, 118, 128, 138, 139, 134, 135):
        chroma = ue()
        if chroma == 3: read(1)
        depth_luma, depth_chroma = ue()+8, ue()+8
    assert chroma == 1 and depth_luma == depth_chroma == 8
    return dict(codec='H.264/avc1',pixel_format='yuv420p',SPS_profile_idc=profile,
                SPS_level_idc=level,chroma_format_idc=chroma,bit_depth_luma=depth_luma,
                bit_depth_chroma=depth_chroma,top_level_atoms=boxes,faststart=True)


def encode(out, name, helper, decoder, generator, expected_special=()):
    path = out/name
    if path.exists(): raise FileExistsError(path)
    partial = path.with_suffix('.partial.mp4')
    if partial.exists(): raise FileExistsError(partial)
    records, seen, representatives = [], set(), {}
    work = out/'work'; started = time.monotonic()
    with (work/(path.stem+'_encoder.stdout')).open('w') as stdout, (work/(path.stem+'_encoder.stderr')).open('w') as stderr:
        proc = subprocess.Popen([str(helper), 'encode', str(partial), '1280', '720', str(FPS)],
                                stdin=subprocess.PIPE, stdout=stdout, stderr=stderr)
        try:
            for n, (image, record) in enumerate(generator):
                if time.monotonic()-started > 240: raise TimeoutError('bounded 240 s rendering/encoding deadline')
                proc.stdin.write(np.asarray(image).tobytes())
                record.update(frame=n, video_time_s=n/FPS)
                records.append(record)
                label = record['segment']
                if label not in seen:
                    representatives[label] = n; seen.add(label)
                if n % 90 == 0: print(f'{name}: {n+1} frames; {label}', flush=True)
            proc.stdin.close(); code = proc.wait(timeout=60)
            if code: raise RuntimeError(f'AVFoundation encoder exit {code}; see {stderr.name}')
        except BaseException:
            proc.kill(); proc.wait(timeout=10); raise
    partial.rename(path)
    assert path.stat().st_size < 15*1024**2
    # Per-frame full native identity + requested/native clock/time-stretch map.
    write(path.with_suffix('.frames.json'), records)
    with path.with_suffix('.frames.csv').open('w', newline='') as f:
        fields = ['frame','video_time_s','segment','playback_rate','requested_native_time_s','run','native_index','native_time_s','mode','table_Fn_N','human_force_norm_N']
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader()
        for r in records:
            for sample in r['actual_rows']:
                w.writerow({k:({**r, **sample}).get(k) for k in fields})
    for tag in expected_special:
        assert tag in seen, tag
    qa_dir = out/'QA'/path.stem; qa_dir.mkdir(parents=True, exist_ok=True)
    checked = subprocess.run([str(helper), 'inspect', str(path)], capture_output=True, text=True, timeout=90)
    (work/(path.stem+'_inspect.log')).write_text(checked.stdout+checked.stderr)
    if checked.returncode: raise RuntimeError(checked.stderr[-2000:])
    qa = json.loads(checked.stdout.strip().splitlines()[-1])
    assert qa['decode_ok'] and qa['decoded_frames'] == len(records)
    assert qa['width'] == 1280 and qa['height'] == 720 and abs(qa['fps']-FPS)<1e-6
    assert abs(qa['duration_s']-len(records)/FPS)<1/FPS+1e-6
    # Decode FINISHED video frames, including actual mode changes and force peak.
    selected = set([0,len(records)-1,*representatives.values()])
    for mode in ['Brake','Yield','Recover']:
        ids = [r['frame'] for r in records if any(s['mode']==mode for s in r['actual_rows'])]
        if ids: selected.add(ids[0])
    for r in records:
        if any(abs(s['table_Fn_N']-61.11872621449434)<1e-10 for s in r['actual_rows']):
            selected.add(r['frame']); break
    decoded = subprocess.run([str(decoder), str(path), str(qa_dir), ','.join(map(str,sorted(selected))), str(FPS)],
                             capture_output=True, text=True, timeout=90)
    (work/(path.stem+'_selected_decode.log')).write_text(decoded.stdout+decoded.stderr)
    if decoded.returncode: raise RuntimeError(decoded.stderr[-2000:])
    previews = json.loads(decoded.stdout.strip().splitlines()[-1])
    for row in previews:
        row['sha256'] = sha(row['path']); row['actual_frame_record'] = records[row['encoded_frame']]
    write(qa_dir/'DECODED_FRAMES.json', previews)
    encoding = mp4_encoding(path)
    result = dict(filename=name,local_path=str(path),bytes=path.stat().st_size,sha256=sha(path),
                  frames=len(records),fps=FPS,duration_s=len(records)/FPS,size=list(SIZE),
                  encoding=encoding,full_decode=qa,decoded_representative_frames=previews,
                  frames_json_sha256=sha(path.with_suffix('.frames.json')),
                  frames_csv_sha256=sha(path.with_suffix('.frames.csv')),
                  render_wall_s=time.monotonic()-started)
    write(path.with_suffix('.json'), result)
    print(f'{name}: PASS {len(records)} frames, {len(records)/FPS:.3f}s, {path.stat().st_size} bytes', flush=True)
    return result


def comparison_frames(runs):
    for pair in ['S4_oblique','S3_normal']:
        arms = [runs[pair+'_OFF'], runs[pair+'_ON']]
        end = min(r.a['t_end'][-1] for r in arms)
        start = float(arms[0].t[0])
        curves = lambda values: [(r.t, v, c) for r,v,c in zip(arms,values,[BLUE,ORANGE])]
        charts = [Chart(426,184,'ACTUAL table Fn [N]',start,end,(0,65),curves([r.Fn for r in arms]),reference=15),
                  Chart(426,184,'ACTUAL human force magnitude [N]',start,end,(0,1.8),curves([r.norm for r in arms])),
                  Chart(426,184,'Point / fixed-offset travel [mm]',start,end,(-8,3),curves([r.displacement for r in arms]))]
        scenes = [Scene(r,640,314) for r in arms]
        try:
            for requested in playback(start,end,.2):
                image, actual = comparison_layout(arms,scenes,charts,float(requested),pair)
                yield image, dict(segment=pair,playback_rate=.2,requested_native_time_s=float(requested),actual_rows=actual)
        finally:
            for scene in scenes: scene.close()


def failure_frames(run):
    root, peak = event_indices(run)
    clock_root, clock_peak = run.t[root], run.t[peak]
    overview_start, end = 62.28000000020636, float(run.a['t_end'][-1])
    micro_ids = np.arange(root-20,root+108)  # -.005s to +.027s, every saved native sample.
    segments = [('release_to_Recover_0.1x',playback(overview_start,end,.1),.1,
                 '0.1x playback | Release -> stored Brake -> Yield / Recover',
                 'Full ACTUAL trace below. No task recovery success or actual 15 N force bound is claimed.'),
                ('event_replay_0.0075x',run.t[micro_ids],.0075,
                 'EVENT REPLAY (rewind) | 0.0075x | One saved 0.25 ms step per video frame',
                 'Violet: proposal rejection root. Orange: ACTUAL table contact force, retaining every native sample.'),
                ('PAUSED_actual_peak',np.repeat(clock_peak,60),0.,
                 'PAUSED PEAK FRAME | Native clock frozen at 62.530750 s for 2.0 video seconds',
                 'ACTUAL Brake: table Fn=61.118726 N, human force=0 N. This is not the rejected hypothetical node.'),
                ('PAUSED_final_Recover',np.repeat(run.t[-1],45),0.,
                 'PAUSED FINAL FRAME | Native clock frozen for 1.5 video seconds',
                 'Actual final mode Recover; no resumed Track observed. Prefix verification is not task recovery.')]
    scene = Scene(run,640,375)
    try:
        for name,times,rate,label,detail in segments:
            lo, hi = ((float(run.t[micro_ids[0]]),float(run.t[micro_ids[-1]]+.00025))
                      if name in ['event_replay_0.0075x','PAUSED_actual_peak'] else (overview_start,end))
            events = [(float(clock_root),'#753d97'),(float(clock_peak),'#a53430')]
            charts = [Chart(628,160,'ACTUAL table Fn [N] | native 4 kHz trace',lo,hi,(0,65),[(run.t,run.Fn,ORANGE)],reference=15,events=events),
                      Chart(628,160,'ACTUAL human force magnitude [N]',lo,hi,(0,1.3),[(run.t,run.norm,BLUE)],events=events),
                      Chart(628,160,'ACTUAL point / fixed-normal displacement [mm]',lo,hi,(-8,3),[(run.t,run.displacement,ORANGE)],events=events)]
            for requested in times:
                # For the every-native-sample section, index the same exact
                # saved timestamp, ensuring the first >15N / peak is displayed.
                i = run.index(float(requested))
                image, actual = failure_layout(run,scene,charts,i,label,detail,root,peak)
                yield image, dict(segment=name,playback_rate=rate,requested_native_time_s=float(requested),actual_rows=actual)
    finally: scene.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=OUTPUT)
    ap.add_argument('--preview-only',action='store_true')
    args = ap.parse_args(); out = args.out.resolve(); out.mkdir(parents=True,exist_ok=True)
    plan = json.loads((STUDY/'PLAN.json').read_text()); assert plan['source_commit'] == SOURCE
    prior = json.loads((STUDY/'MANIFEST.json').read_text())
    for name,expected in plan['sources'].items(): assert sha(ROOT/name)==expected
    for name,r in prior['files'].items(): assert sha(STUDY/name)==r['sha256'],name
    runs = {r['key']:Run(r['key'],plan) for r in plan['runs']}
    root,peak = event_indices(runs['S3_normal_ON'])
    if args.preview_only:
        gen = comparison_frames(runs); image,_ = next(gen); image.save(out/'comparison_preview.png'); gen.close()
        gen = failure_frames(runs['S3_normal_ON']); image,_ = next(gen); image.save(out/'failure_preview.png'); gen.close()
        return
    helper,decoder = compiler(out)
    result = [encode(out,'C_compliance_demo_ON_OFF.mp4',helper,decoder,comparison_frames(runs)),
              encode(out,'C_S3_failure_actual.mp4',helper,decoder,failure_frames(runs['S3_normal_ON']),
                     ['event_replay_0.0075x','PAUSED_actual_peak','PAUSED_final_Recover'])]
    # Finish by re-reading every source hash, so rendering cannot replace or
    # mutate any original experiment/evidence input.
    for name,r in prior['files'].items(): assert sha(STUDY/name)==r['sha256']
    source_files = {str(p.relative_to(ROOT)):sha(p) for p in [STUDY/'PLAN.json',STUDY/'MANIFEST.json']}
    for run in runs.values():
        for name in ['physical_log.npz','native_model.mjb','ticks.json','inputs.json','EXECUTION.json']:
            p=run.root/name; source_files[str(p.relative_to(ROOT))]=sha(p)
        p=STUDY/'derived'/str(run.key+'.npz');source_files[str(p.relative_to(ROOT))]=sha(p)
    manifest = dict(scope='render-only from frozen ACTUAL native trajectories; no dynamics/controller calls',
                    simulation_source_commit=SOURCE,pinned_A='7203b1475a9a3e6a68ffb0fdafaa38bc75b98b96',
                    report_audit_parent='eb77aefb2b97558a7208a07650c01ad48e72ccb1',
                    rendering_source_sha256=sha(__file__),source_files_sha256=source_files,
                    camera=CAMERA,pose_sampling='actual saved past/left sample; no interpolation or integration',
                    force_arrows='none; chart forces are actual saved forces ON robot',
                    material_point_marker_radius_m=.007,marker_label='projection through geometry when occluded; no physical displacement scaling',
                    diagnostic_target='same current-force formula also on OFF; not an applied command in OFF/Brake/Yield',
                    trajectory_display_scale=1.,videos=result)
    write(out/'MANIFEST.json',manifest)


if __name__ == '__main__': main()
