"""C advisor movie from saved native rows: kinematics only, never integration.

Preview an incomplete pilot, or encode a hash-bound externally audited final run.
Independent control/physics and encoded-video review remain external to this tool.
"""
from __future__ import annotations

import argparse
import csv
from functools import lru_cache
import hashlib
import importlib.util
import io
import json
import math
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RENDERER_SOURCE_BYTES = Path(__file__).read_bytes()
RENDERER_SOURCE_SHA256 = hashlib.sha256(RENDERER_SOURCE_BYTES).hexdigest()
STUDY = ROOT / "results/track-compliance/outputs/force_field_v1/advisor_three_pushes"
VIDEOS = STUDY / "videos"
HELPERS = ROOT / "results/track-compliance/outputs/force_field_v1/videos/work"
SIZE, FPS = (1920, 1080), 30
SCENE_BOX = (24, 154, 1250, 700)
CAMERA = dict(lookat=[.27, 0., .34], distance=1.35, azimuth=45., elevation=-24.)
# This exact Stage9 run reads maximum_s only in its outer while exit (line 148).
OBSERVATION_EXIT_RUNNER_SHA256 = "5aadda04c6e5235d8b402035b9de57111a77a5c1895f6d01aab72f9759b42f8b"
INK, MUTED, BLUE, ORANGE = "#183246", "#52687a", "#2376b6", "#d36327"
MAGENTA, GREEN, RED, PURPLE = "#cb2983", "#278664", "#b23c3c", "#8b57aa"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(value):
    return hashlib.sha256(value).hexdigest()


def file_sha(path):
    return digest(Path(path).read_bytes())


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def confined(path, parent=ROOT):
    path = Path(path).expanduser().resolve()
    require(path.is_relative_to(parent.resolve()), f"Path outside {parent}: {path}")
    return path


@lru_cache(maxsize=20)
def font(size=22, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    # Read installed font assets without initializing Matplotlib or its caches.
    spec = importlib.util.find_spec("matplotlib")
    require(spec is not None, "Installed Matplotlib font assets are required")
    return ImageFont.truetype(str(Path(spec.origin).parent / "mpl-data/fonts/ttf" / name), size)


def text(draw, xy, value, size=22, fill=INK, bold=False):
    draw.text(xy, str(value), font=font(size, bold), fill=fill)


def brake_execution_state(tick):
    """Classify saved execution, independently of the Brake supervisor label."""
    if tick["mode"] != "Brake":
        return None
    phase = tick.get("scheduled_phase")
    if phase == "Brake":
        return "physical_Brake"
    if phase == "Delay":
        return "scheduled_Delay"
    if phase == "Track" or tick.get("policy_mode") == "pending":
        return "queued_commands"
    return "saved_commands"


class Run:
    """An in-memory, hashed snapshot; all displayed state is pre-native-step."""
    def __init__(self, root):
        self.root = confined(root)
        model = self.root / "native_model.mjb"
        if not model.exists():
            model = self.root / "run/native_model.mjb"
        paths = ["run/physical_log.npz", "run/ticks.json", "run/inputs.json", "run/config.json"]
        paths += [str(model.relative_to(self.root))]
        for optional in ["run/rounds.json", "run/source_hashes.json", "run/summary.json",
                         "run/runner_source.py", "INVOCATION.json", "RECIPE.json"]:
            if (self.root / optional).exists():
                paths.append(optional)
        self.raw = {p: (self.root / p).read_bytes() for p in paths}
        self.hashes = {p: digest(v) for p, v in self.raw.items()}
        self.identity = digest(json.dumps(self.hashes, sort_keys=True).encode())
        self.model_path = model
        with np.load(io.BytesIO(self.raw["run/physical_log.npz"]), allow_pickle=False) as z:
            self.a = {k: z[k].copy() for k in z.files}
        self.ticks = json.loads(self.raw["run/ticks.json"])
        self.inputs = json.loads(self.raw["run/inputs.json"])
        self.config_file = json.loads(self.raw["run/config.json"])
        self.cfg = self.config_file.get("config", self.config_file)
        self.t = self.a["t"]
        self.end = float(self.a["t_end"][-1])
        self.tt = np.array([r["t_s"] for r in self.ticks], float)
        require(len(self.t) > 1 and len(self.tt) > 0, "Empty native/tick history")
        require(np.all(np.diff(self.t) > 0), "Native clock is not strictly increasing")
        require(np.allclose(self.a["t_end"][:-1], self.t[1:], rtol=0, atol=1e-10),
                "Native history has a gap or overlap")
        require(len(self.t) == 4 * len(self.tt)
                and np.allclose(self.t[::4], self.tt, rtol=0, atol=1e-9),
                "Expected four aligned native samples per actual control tick")
        # Alignment is established above. Avoid floating-point left/right
        # ambiguity at a supervisor transition by using its exact four-row batch.
        self.ti = np.arange(len(self.t)) // 4
        self.H = self.a["B_H_start"] * 1000.
        self.eta = float(self.cfg.get("eta_H_J", .00115)) * 1000.
        require(abs(self.eta - 1.15) < 1e-9, "Recipe eta_H differs from requested 1.15 mJ")
        self.raw_H_tick = np.array([r["raw_theta_J"][1] for r in self.ticks]) * 1000.
        self.reserve_tick = np.array([r["reserves_J"][1] for r in self.ticks]) * 1000.
        require(np.max(abs(self.raw_H_tick - self.reserve_tick - self.eta)) < 1e-8,
                "Raw H threshold does not equal eta + reserve")
        require(np.allclose(self.a["B_H_start"][::4],
                            [r["actual_balances_J"][1] for r in self.ticks],
                            atol=1e-10, rtol=0), "Native H-start and tick H disagree")
        self.raw_H = self.raw_H_tick[self.ti]
        self.reserve = self.reserve_tick[self.ti]
        self.force = self.a["human_force"]
        self.magnitude = np.linalg.norm(self.force, axis=1)
        self.Fn = (15. - self.a["native_Fn_margin_N"] if "native_Fn_margin_N" in self.a
                   else self.a["task_force"][:, 2])
        self.body = self.cfg["human_body"]
        self.local = np.asarray(self.cfg["human_local"], float)
        self.guard_ticks = [r for r in self.ticks if r.get("guard")]
        self.human_guard = next((float(r["t_s"]) for r in self.guard_ticks
                                 if r["guard"] == "human" and r["mode"] == "Brake"), None)
        self.first_scheduled_brake = next(
            (float(r["t_s"]) for r in self.ticks
             if self.human_guard is not None and r["t_s"] >= self.human_guard
             and brake_execution_state(r) == "physical_Brake"), None)
        self.transitions = [r for j, r in enumerate(self.ticks)
                            if j == 0 or r["mode"] != self.ticks[j - 1]["mode"]]
        for key in ["q", "qvel", "human_point", "human_velocity", "human_force", "B_H_start"]:
            require(np.isfinite(self.a[key]).all(), f"Nonfinite native channel {key}")
        require(np.max(abs(self.a["p_H"] + np.sum(self.force * self.a["human_velocity"], axis=1)))
                < 1e-8, "Actual force/velocity/pH identity fails")

    def index(self, clock):
        require(self.t[0] - 1e-9 <= clock <= self.end + 1e-9, "Clock outside saved prefix")
        return int(np.clip(np.searchsorted(self.t, clock, side="right") - 1, 0, len(self.t) - 1))

    def tick(self, index):
        return self.ticks[int(self.ti[index])]

    def episode(self, clock):
        return next((e for e in self.inputs if e["time_s"] - 1e-9 <= clock < e["end_s"] - 1e-9), None)

    def unchanged(self):
        for path, expected in self.hashes.items():
            require(file_sha(self.root / path) == expected, f"Source changed during rendering: {path}")

    def record(self, index):
        tick = self.tick(index)
        qp = tick.get("qp") or {}
        field = qp.get("objective", {}).get("field", {})
        fresh = (tick["mode"] == "Track" and tick.get("qp_allowed", False)
                 and not tick.get("pending_command", False)
                 and tick.get("scheduled_phase") == "Track")
        return dict(source_snapshot_sha256=self.identity, native_index=index,
                    native_time_s=float(self.t[index]), native_interval_end_s=float(self.a["t_end"][index]),
                    tick_index=int(self.ti[index]), tick_time_s=float(tick["t_s"]), mode=tick["mode"],
                    raw_theta_J=tick["raw_theta_J"], actual_tick_balances_J=tick["actual_balances_J"],
                    reserves_J=tick["reserves_J"], reserve_order=tick.get("reserve_order"),
                    reserve_age_s=tick.get("reserve_age_s"),
                    scheduled_phase=tick.get("scheduled_phase"), policy_mode=tick.get("policy_mode"),
                    brake_execution_state=brake_execution_state(tick),
                    first_scheduled_Brake_time_s=self.first_scheduled_brake,
                    guard=tick.get("guard"), H_start_mJ=float(self.H[index]),
                    raw_H_mJ=float(self.raw_H[index]), reserve_H_mJ=float(self.reserve[index]),
                    eta_H_mJ=self.eta, H_gap_mJ=float(self.H[index] - self.raw_H[index]),
                    table_Fn_N=float(self.Fn[index]), human_force_N=self.force[index].tolist(),
                    human_force_magnitude_N=float(self.magnitude[index]),
                    material_point_m=self.a["human_point"][index].tolist(),
                    material_velocity_m_s=self.a["human_velocity"][index].tolist(),
                    p_H_outgoing_W=float(self.a["p_H"][index]),
                    qp_delta_peak_Nm=float(tick.get("qp_delta_peak_Nm", 0.)),
                    field_active_in_saved_objective=bool(field.get("active", False)),
                    fresh_Track_field_solve=bool(fresh and field.get("active", False)),
                    qp_status=tick.get("qp_status"), field_objective=field,
                    field_effective_weight=field.get("w_effective", 0.),
                    field_target_m_s=field.get("target_world_m_s", [0., 0., 0.]),
                    internal_contact_phase=str(self.a["phase"][index]),
                    contact_model_stable=bool(self.a["contact_model_stable"][index]))


def final_gate(run, audit_path):
    require(audit_path is not None, "FINAL encoding requires --final-audit")
    path = confined(audit_path)
    audit = json.loads(path.read_bytes())
    require(audit.get("status") == "PASS", "External native audit status must be PASS")
    require(Path(audit.get("run_root", "")).resolve() == run.root, "Audit identifies another run")
    for name in ["three_admitted_pushes", "first_actual_guard_human",
                 "continuous_actual_run", "native_physical_ledger"]:
        require(audit.get("checks", {}).get(name) is True, f"External audit lacks PASS check {name}")
    for path_key in ["run/physical_log.npz", "run/ticks.json", "run/inputs.json",
                     "run/config.json", str(run.model_path.relative_to(run.root))]:
        require(audit.get("hashes", {}).get(path_key) == run.hashes[path_key],
                f"Audit is not bound to current {path_key}")
    require([e["name"] for e in run.inputs] == ["weak", "medium", "strong"],
            "FINAL requires exactly three ordered actual admitted pushes")
    require(all(run.t[0] <= e["time_s"] < e["end_s"] <= run.end + 1e-9 for e in run.inputs),
            "A final input window is outside actual saved coverage")
    require(all(a["end_s"] < b["time_s"] for a, b in zip(run.inputs, run.inputs[1:])),
            "Overlapping input windows")
    require(run.guard_ticks and run.guard_ticks[0]["guard"] == "human"
            and run.guard_ticks[0]["mode"] == "Brake", "First actual raw guard is not HUMAN→Brake")
    strong = run.inputs[2]
    require(strong["time_s"] <= run.human_guard <= strong["end_s"], "Human guard is outside strong")
    require(all(r.get("failure") is None for r in run.ticks), "Saved ticks contain an actual failure")
    if "run/rounds.json" in run.raw:
        rounds = json.loads(run.raw["run/rounds.json"])
        require(len(rounds) == 3, "Expected three actual admission receipts")
        for ep, receipt in zip(run.inputs, rounds):
            require(receipt.get("name") == ep["name"] and receipt.get("actual_gate_pass") is True
                    and receipt.get("actual_continuation_verified") is True
                    and abs(receipt.get("actual_B_H_J", 0.) - .008) < 1e-10,
                    f"Admission receipt incomplete for {ep['name']}")
    return dict(path=str(path), sha256=file_sha(path), status="PASS",
                scope="external native audit gate; independent movie QA remains pending")


def matched_off(on, off):
    """Check declared matching; do not estimate a counterfactual or shift clocks."""
    require(on.hashes[str(on.model_path.relative_to(on.root))]
            == off.hashes[str(off.model_path.relative_to(off.root))], "OFF model differs")
    require(abs(on.t[0] - off.t[0]) < 1e-9, "OFF native clock differs")
    for key in ["q", "qvel", "human_point", "B_H_start", "E_c_start"]:
        require(np.array_equal(on.a[key][0], off.a[key][0]), f"OFF initial {key} differs")
    require(off.cfg.get("force_field", {}).get("enabled") is False, "OFF field is not disabled")
    on_max, off_max = on.cfg.get("maximum_s"), off.cfg.get("maximum_s")
    require(all(type(value) in (int, float) and math.isfinite(value) and value > 0
                for value in [on_max, off_max]), "Missing/invalid observation maximum_s")
    shorter_off = on_max != off_max
    exit_evidence = None
    if shorter_off:
        require(off_max < on_max, "Only a shorter OFF observation maximum_s is allowed")
        for arm in [on, off]:
            require(arm.hashes.get("run/runner_source.py") == OBSERVATION_EXIT_RUNNER_SHA256,
                    "maximum_s exception requires the verified exit-only Stage9 runner in both runs")
            require("INVOCATION.json" in arm.raw and "RECIPE.json" in arm.raw,
                    "maximum_s exception requires both full source and selected-recipe receipts")
        invocations = [json.loads(arm.raw["INVOCATION.json"]) for arm in [on, off]]
        manifests = [value.get("source", {}).get("source_sha256") for value in invocations]
        require(isinstance(manifests[0], dict) and bool(manifests[0])
                and manifests[0] == manifests[1], "ON/OFF full executed-source manifests differ")
        for key in ["host_sha256", "runner_sha256"]:
            require(bool(invocations[0].get(key))
                    and invocations[0][key] == invocations[1].get(key),
                    f"ON/OFF executed wrapper identity differs: {key}")
        recipes = [json.loads(arm.raw["RECIPE.json"]) for arm in [on, off]]
        require(recipes[0].get("pushes") == recipes[1].get("pushes")
                and [p["name"] for p in recipes[0].get("pushes", [])] == ["weak", "medium", "strong"],
                "Short OFF observation must retain the identical full three-push recipe")
        # Field enable is the existing ON/OFF intervention; all recipe gains stay exact.
        recipe_fields = [{k: v for k, v in recipe.get("field", {}).items() if k != "enabled"}
                         for recipe in recipes]
        require(recipe_fields[0] == recipe_fields[1], "ON/OFF recipe field gains differ")
        exit_evidence = dict(runner_source_sha256=OBSERVATION_EXIT_RUNNER_SHA256,
                             sole_run_read_line=148,
                             sole_run_use="while float(sim.data.time)-t0 < config.maximum_s",
                             control_use_in_run=False,
                             full_source_manifest_sha256=digest(json.dumps(manifests[0], sort_keys=True).encode()),
                             host_sha256=invocations[0]["host_sha256"],
                             runner_wrapper_sha256=invocations[0]["runner_sha256"],
                             identical_full_three_push_recipe=True)
    def clean(cfg):
        cfg = json.loads(json.dumps(cfg))
        cfg.get("force_field", {}).pop("enabled", None)
        for k in ["component_anchor_path", "shared_native_model"]:
            cfg.pop(k, None)
        if shorter_off:
            cfg.pop("maximum_s")
        return cfg
    require(clean(on.cfg) == clean(off.cfg),
            "ON/OFF configs differ beyond field enable/path and verified OFF observation maximum_s")
    for key in ["run/source_hashes.json"]:
        if key in on.raw or key in off.raw:
            require(key in on.raw and key in off.raw and on.raw[key] == off.raw[key],
                    "ON/OFF recorded module hashes differ")
    ep = next(e for e in on.inputs if e["name"] == "medium")
    other = next(e for e in off.inputs if e["name"] == "medium")
    for key in ["body", "local", "time_s", "end_s", "ramp_s", "hold_s", "K", "D", "anchor", "anchor_final"]:
        left, right = ep[key], other[key]
        equal = left == right if isinstance(left, str) else np.allclose(left, right, atol=1e-9, rtol=0)
        require(equal, f"OFF medium program differs: {key}")
    required_end = float(ep["end_s"]) + .3
    require(off.end >= required_end - 1e-9, "OFF lacks actual medium release plus 0.3 s coverage")
    direction = np.asarray(ep.get("anchor_offset_direction_world", ep.get("direction_world")), float)
    require(direction.shape == (3,) and np.linalg.norm(direction) > 1e-12, "Missing actual medium axis")
    direction /= np.linalg.norm(direction)
    return dict(axis_world=direction.tolist(), medium_start_s=ep["time_s"], medium_end_s=ep["end_s"],
                observation_bounds=dict(
                    on_maximum_s=on_max, off_maximum_s=off_max,
                    allowed_difference="maximum_s only; OFF observation exit" if shorter_off else None,
                    on_planned_exit_native_s=float(on.t[0])+on_max,
                    off_planned_exit_native_s=float(off.t[0])+off_max,
                    on_actual_saved_end_s=on.end, off_actual_saved_end_s=off.end,
                    off_prefix_shorter_than_ON=bool(off.end < on.end),
                    required_OFF_saved_end_s=required_end,
                    OFF_post_medium_release_coverage_s=off.end-float(ep["end_s"]),
                    actual_coverage_checked=True,
                    exit_bound_scope="outer-loop exit; current certified block may finish beyond maximum_s",
                    runner_evidence=exit_evidence),
                OFF_third_claimed=False, OFF_comparison_scope="medium only; no OFF third outcome claimed",
                scope="same-clock actual geometry; matching metadata checked, no causal-effect verdict")


class NativeScene:
    def __init__(self, run):
        self.run = run
        self.model = mujoco.MjModel.from_binary_path(str(run.model_path))
        self.data = mujoco.MjData(self.model)
        self.model.vis.global_.offwidth = max(self.model.vis.global_.offwidth, SCENE_BOX[2])
        self.model.vis.global_.offheight = max(self.model.vis.global_.offheight, SCENE_BOX[3])
        self.renderer = mujoco.Renderer(self.model, width=SCENE_BOX[2], height=SCENE_BOX[3])
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = CAMERA["lookat"]
        for key in ["distance", "azimuth", "elevation"]:
            setattr(self.camera, key, CAMERA[key])
        self.body = self.model.body(run.body).id
        self.fk_max_error_m = 0.

    def project(self, point):
        a, b = self.renderer.scene.camera
        rel = point - .5 * (a.pos + b.pos)
        forward, up = np.asarray(a.forward), np.asarray(a.up)
        depth = float(rel @ forward)
        require(depth > 0, "Marker lies behind camera")
        scale = SCENE_BOX[3] * a.frustum_near / (a.frustum_top - a.frustum_bottom)
        return np.array([SCENE_BOX[2]/2 + (rel @ np.cross(forward, up))/depth*scale,
                         SCENE_BOX[3]/2 - (rel @ up)/depth*scale])

    def render(self, index):
        self.data.qpos[:] = self.run.a["q"][index]
        self.data.qvel[:] = self.run.a["qvel"][index]
        # Deliberately no mj_step, forward dynamics, integration or controller call.
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        point = self.data.xpos[self.body] + self.data.xmat[self.body].reshape(3, 3) @ self.run.local
        error = float(np.max(abs(point - self.run.a["human_point"][index])))
        self.fk_max_error_m = max(self.fk_max_error_m, error)
        require(error < 1e-11, f"Native material-point FK mismatch: {error}")
        self.renderer.update_scene(self.data, camera=self.camera)
        scene = self.renderer.scene
        require(scene.ngeom < scene.maxgeom, "Scene marker capacity")
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                           np.array([.005]*3), point, np.eye(3).ravel(), np.array([.85, .05, .48, 1.]))
        scene.ngeom += 1
        im = Image.fromarray(self.renderer.render())
        draw = ImageDraw.Draw(im)
        a = self.project(point)
        require(8 <= a[0] < im.width-8 and 8 <= a[1] < im.height-8, "Material marker cropped")
        draw.ellipse((a[0]-6, a[1]-6, a[0]+6, a[1]+6), outline="white", width=2)
        draw.rounded_rectangle((16, 16, 380, 58), radius=8, fill="#f5f8fc")
        text(draw, (28, 22), "Actual link4 material point", 22, MAGENTA, True)
        draw.line([(380, 38), tuple(a)], fill=MAGENTA, width=2)
        force = self.run.force[index]
        mag = float(np.linalg.norm(force))
        if mag > 1e-8:
            end = self.project(point + force * min(.12, .18/mag))
            require(8 <= end[0] < im.width-8 and 8 <= end[1] < im.height-8,
                    "Actual scaled force arrow would be cropped")
            vector = end - a
            length = np.linalg.norm(vector)
            draw.line([tuple(a), tuple(end)], fill=MAGENTA, width=5)
            if length > 3:
                u = vector/length
                normal = np.array([-u[1], u[0]])
                draw.polygon([tuple(end), tuple(end-15*u+6*normal), tuple(end-15*u-6*normal)], fill=MAGENTA)
        draw.rounded_rectangle((16, im.height-74, 680, im.height-16), radius=8, fill="#f5f8fc")
        text(draw, (28, im.height-68), f"Actual force on robot  |F| = {mag:.3f} N", 23, MAGENTA, True)
        text(draw, (28, im.height-39), "Arrow 0.12 m/N, capped at 0.18 m; geometry 1:1", 18, MUTED)
        return im

    def close(self):
        self.renderer.close()


class Plot:
    """Rasterize every native sample once; do not decimate narrow force/guard peaks."""
    def __init__(self, size, title, start, end, series, reference=(), events=()):
        self.width, self.height = size
        self.start, self.end = start, end
        self.box = (68, 58, self.width-18, self.height-42)
        values = np.concatenate([np.asarray(y, float) for _, y, _, _ in series]
                                + [np.asarray([y], float) for y, _, _ in reference])
        low, high = float(values.min()), float(values.max())
        span = max(high-low, .1)
        self.low, self.high = (0. if low >= 0 else low-.08*span), high+.12*span
        self.base = Image.new("RGB", size, "white")
        d = ImageDraw.Draw(self.base)
        text(d, (14, 10), title, 22, bold=True)
        for value in np.linspace(self.low, self.high, 4):
            _, y = self.xy(start, value)
            d.line((self.box[0], y, self.box[2], y), fill="#e5eaf0")
            text(d, (5, y-10), f"{value:.2g}", 17, MUTED)
        for clock in np.linspace(start, end, 4):
            x, _ = self.xy(clock, self.low)
            label = f"{clock:.2f}"
            width = d.textlength(label, font=font(17))
            text(d, (np.clip(x-width/2, 4, self.width-width-5), self.height-33), label, 17, MUTED)
        for value, color, label in reference:
            y = self.xy(start, value)[1]
            d.line((self.box[0], y, self.box[2], y), fill=color, width=1)
        for clock in events:
            x = self.xy(clock, self.low)[0]
            if self.box[0] <= x <= self.box[2]:
                d.line((x, self.box[1], x, self.box[3]), fill="#d5dae2")
        for times, values, color, label in series:
            points = [self.xy(float(t), float(v)) for t, v in zip(times, values)]
            if len(points) > 1:
                d.line(points, fill=color, width=2)
        labels = [(label, color) for _, _, color, label in series]
        labels += [(label, color) for _, color, label in reference]
        x = self.box[0]
        for label, color in labels:
            text(d, (x, self.height-20), label, 14, color)
            x += int(d.textlength(label, font=font(14)))+16

    def xy(self, clock, value):
        left, top, right, bottom = self.box
        return (left+(clock-self.start)/(self.end-self.start)*(right-left),
                bottom-(value-self.low)/(self.high-self.low)*(bottom-top))

    def frame(self, clock):
        im = self.base.copy()
        if clock is not None:
            d = ImageDraw.Draw(im)
            x = np.clip(self.xy(clock, self.low)[0], self.box[0], self.box[2])
            d.line((x, self.box[1], x, self.box[3]), fill=INK, width=2)
        return im


def native_key_events(run):
    """Bind every required input/media event to an exact saved native row."""
    events = []

    def add(label, clock, native_index=None):
        if clock < run.t[0]-1e-9 or clock > run.t[-1]+1e-9:
            return
        index = (int(np.clip(np.searchsorted(run.t, clock-1e-9, side="left"), 0, len(run.t)-1))
                 if native_index is None else int(native_index))
        events.append(dict(label=label, scheduled_native_time_s=float(clock), native_index=index,
                           native_time_s=float(run.t[index])))

    for ep in run.inputs:
        name, start, end = ep["name"], float(ep["time_s"]), float(ep["end_s"])
        add(name+"_onset", start)
        mask = np.flatnonzero((run.t >= start-1e-9) & (run.t < end-1e-9))
        if len(mask):
            peak = int(mask[np.argmax(run.magnitude[mask])])
            add(name+"_actual_force_peak", float(run.t[peak]), peak)
        release = float(ep.get("release_s", ep.get("ramp_s", 0.)))
        add(name+"_release_start", end-release)
        add(name+"_release_end", end)
    if run.human_guard is not None:
        add("first_actual_HUMAN_guard", run.human_guard)
        delay = next((float(r["t_s"]) for r in run.ticks
                      if r["t_s"] >= run.human_guard
                      and brake_execution_state(r) == "scheduled_Delay"), None)
        if delay is not None:
            add("first_scheduled_Delay", delay)
        if run.first_scheduled_brake is not None:
            add("first_physical_Brake", run.first_scheduled_brake)
    return events


def schedule(run, idle_speed=1.):
    """Continuous intervals; exact boundary knots, no omitted native-time interval."""
    lo, hi = float(run.t[0]), float(run.t[-1])
    knots = {lo, hi}
    for ep in run.inputs:
        knots.update([ep["time_s"], ep["end_s"]])
    knots.update(float(r["t_s"]) for r in run.transitions)
    knots.update(float(r["t_s"]) for j, r in enumerate(run.ticks) if j and
                 r.get("scheduled_phase") != run.ticks[j-1].get("scheduled_phase"))
    if run.human_guard is not None:
        knots.update([run.human_guard-.05, run.human_guard, run.human_guard+.05])
    key_events = native_key_events(run)
    knots.update(e["native_time_s"] for e in key_events)
    # Canonical native clocks eliminate near-duplicate knots caused by tiny
    # decimal/record timestamp differences at input and scheduled-phase edges.
    knots = sorted({float(run.t[int(np.clip(np.searchsorted(run.t, x-1e-9, side="left"),
                                          0, len(run.t)-1))])
                    for x in knots if lo <= x <= hi})
    rows = []
    recovered = next((float(r["t_s"]) for r in run.transitions
                      if r["mode"] == "Track" and r["t_s"] > (run.human_guard or hi)), None)
    for start, end in zip(knots, knots[1:]):
        mid = (start+end)/2
        tick, ep = run.tick(run.index(mid)), run.episode(mid)
        if run.human_guard is not None and abs(mid-run.human_guard) <= .05 + 1e-10:
            requested, label = .05, "near actual HUMAN guard"
        elif tick["mode"] == "Brake":
            requested = .4
            label = {"physical_Brake": "physical certified Brake",
                     "scheduled_Delay": "scheduled Delay; physical Brake pending",
                     "queued_commands": "queued commands; physical Brake pending"}.get(
                         brake_execution_state(tick), "saved commands; physical Brake pending")
        elif tick["mode"] == "Recover":
            requested, label = 2., "actual Recover"
        elif ep is not None:
            requested = {"weak": .4, "medium": .2, "strong": .4}.get(ep["name"], 1.)
            label = ep["name"] + " actual interaction"
        elif tick["mode"] == "Track" and recovered is not None and mid >= recovered:
            requested, label = 1., "final actual Track"
        elif tick["mode"] == "Track" and idle_speed > 1:
            requested, label = idle_speed, "IDLE COMPRESSION (continuous actual clock)"
        else:
            requested, label = 1., "ordinary wipe" if tick["mode"] == "Track" else tick["mode"]
        count = max(1, int(math.ceil((end-start)*FPS/requested)))
        effective = (end-start)*FPS/count
        for j in range(count):
            clock = start+(end-start)*j/count
            rows.append(dict(requested_native_time_s=clock, playback_rate=effective,
                             requested_rate=requested, segment=label,
                             interval_start_s=start, interval_end_s=end))
    rows.append(dict(requested_native_time_s=hi, playback_rate=1., requested_rate=1.,
                     segment="last actual native sample", interval_start_s=hi, interval_end_s=run.end))
    events_by_index = {}
    for event in key_events:
        events_by_index.setdefault(event["native_index"], []).append(event)
    seen_events = set()
    for row in rows:
        row["key_events"] = events_by_index.get(run.index(row["requested_native_time_s"]), [])
        seen_events.update(e["label"] for e in row["key_events"])
    require(seen_events == {e["label"] for e in key_events}, "Frame map misses a required native event")
    return rows


class Layout:
    def __init__(self, run, off=None):
        self.run, self.off = run, off
        self.match = matched_off(run, off) if off else None
        self.scene = NativeScene(run)
        lo, hi = float(run.t[0]), float(run.t[-1])
        events = [e["time_s"] for e in run.inputs]
        if run.human_guard is not None:
            events.append(run.human_guard)
        self.plots = [
            Plot((594, 245), "Actual human force [N]", lo, hi,
                 [(run.t, run.magnitude, ORANGE, "|F|"), (run.t, run.force[:, 0], BLUE, "Fx"),
                  (run.t, run.force[:, 1], GREEN, "Fy"), (run.t, run.force[:, 2], MAGENTA, "Fz")],
                 events=events),
            Plot((594, 285), "H-start / raw guard [mJ]", lo, hi,
                 [(run.t, run.H, BLUE, "H"), (run.t, run.raw_H, RED, "raw"),
                  (run.t, run.reserve, PURPLE, "reserve")],
                 reference=[(1.15, MUTED, "eta 1.15"), (0., MUTED, "physical floor 0")],
                 events=events),
            Plot((594, 245), "Actual table normal force [N]", lo, hi,
                 [(run.t, run.Fn, ORANGE, "Fn")], reference=[(15., RED, "15 N")], events=events)]
        self.travel = None
        if off:
            ep = self.match
            curves = []
            self.displacement = {}
            for label, arm, color in [("ON", run, ORANGE), ("OFF", off, BLUE)]:
                i0 = arm.index(ep["medium_start_s"])
                axis = np.asarray(ep["axis_world"])
                displacement = (arm.a["human_point"]-arm.a["human_point"][i0]) @ axis * 1000
                self.displacement[label] = displacement
                mask = (arm.t >= ep["medium_start_s"]-1e-9) & (arm.t <= ep["medium_end_s"]+1e-9)
                curves.append((arm.t[mask], displacement[mask], color, label))
            self.travel = Plot((815, 184), "MEDIUM ONLY · actual point travel [mm]",
                               ep["medium_start_s"], ep["medium_end_s"], curves)

    def frame(self, clock, rate, final=False):
        r = self.run
        i = r.index(clock)
        record = r.record(i)
        im = Image.new("RGB", SIZE, "#f1f5f8")
        d = ImageDraw.Draw(im)
        ep = r.episode(float(r.t[i]))
        active_name = ep["name"] if ep else None
        for j, (name, title) in enumerate([("weak", "ORDINARY WIPE"), ("medium", "SOFT QP / TRACK"),
                                          ("strong", "SUSTAINED BLOCK / HUMAN RESERVE")]):
            x = 24+j*630
            active = active_name == name
            d.rounded_rectangle((x, 14, x+612, 74), radius=10,
                                fill="#dcebf4" if active else "white")
            heading = f"{j+1}  {title}" if name == "strong" else f"{j+1}  {name.upper()} · {title}"
            text(d, (x+16, 20), heading, 23, bold=True)
            onset = next((e["time_s"] for e in r.inputs if e["name"] == name), None)
            status = "not yet admitted" if onset is None or r.t[i] < onset else "admitted actual input"
            if name == "strong" and r.human_guard is not None and r.t[i] >= r.human_guard:
                states = {
                    "physical_Brake": "HUMAN reserve reached → physical Brake",
                    "scheduled_Delay": "HUMAN guard → scheduled Delay (1 ms); Brake pending",
                    "queued_commands": "HUMAN guard → queued commands; Brake pending",
                    "saved_commands": "HUMAN guard → saved commands; Brake pending",
                }
                status = states.get(record["brake_execution_state"], "after actual HUMAN guard")
            elif name == "strong" and active and record["p_H_outgoing_W"] > 0:
                status = "spending human budget"
            text(d, (x+16, 49), status, 16, MUTED)
        text(d, (28, 86), f'C ON · {record["mode"]} · native t={r.t[i]:.6f} s · {rate:.3g}×', 28, bold=True)
        contact = record["internal_contact_phase"].upper()
        badge = (f'Track field ACTIVE · actual δ={record["qp_delta_peak_Nm"]:.4f} Nm'
                 if record["fresh_Track_field_solve"] else
                 f'Track saved command · actual δ={record["qp_delta_peak_Nm"]:.4f} Nm'
                 if record["mode"] == "Track" and record["field_active_in_saved_objective"] else
                 f'Track field inactive · actual δ={record["qp_delta_peak_Nm"]:.4f} Nm'
                 if record["mode"] == "Track" else
                 f'{record["mode"]}/{record["scheduled_phase"]}: saved · no fresh field solve')
        text(d, (850, 90), badge, 23, GREEN if record["fresh_Track_field_solve"] else MUTED, True)
        text(d, (28, 124), f"Contact/reference state: {contact} · actual geometry, no displacement exaggeration", 19, MUTED)
        if r.human_guard is not None and r.t[i] >= r.human_guard:
            brake_time = record["first_scheduled_Brake_time_s"]
            label = (f"Recorded physical Brake onset: t={brake_time:.6f} s"
                     if brake_time is not None else "Physical Brake not yet in saved prefix")
            text(d, (1120, 126), label, 18, MUTED)
        im.paste(self.scene.render(i), SCENE_BOX[:2])
        for plot, y in zip(self.plots, [154, 411, 708]):
            im.paste(plot.frame(float(r.t[i])), (1302, y))
        text(d, (1306, 966), f'Fn={record["table_Fn_N"]:.3f} N  |F|={record["human_force_magnitude_N"]:.3f} N', 23, bold=True)
        text(d, (1306, 1000), f'H={record["H_start_mJ"]:.4f}  raw={record["raw_H_mJ"]:.4f} mJ', 22, BLUE)
        text(d, (1306, 1032),
             f'raw = physical floor 0 + R {record["reserve_H_mJ"]:.4f} + eta 1.15 mJ', 19, MUTED)
        text(d, (1306, 1058),
             f'Spendable gap H − raw = {record["H_gap_mJ"]:+.4f} mJ',
             17, RED if record["H_gap_mJ"] <= 0 else MUTED)
        if self.travel:
            medium_live = self.match["medium_start_s"] <= r.t[i] <= self.match["medium_end_s"]
            im.paste(self.travel.frame(float(r.t[i]) if medium_live else None), (24, 872))
            text(d, (864, 890), "MEDIUM ONLY · ON / OFF", 21, bold=True)
            text(d, (864, 923), "Same native clock in medium" if medium_live
                 else "Recorded medium window; no cursor", 18, MUTED)
            text(d, (864, 956), "No OFF third/recovery comparison", 18, MUTED)
            record["medium_inset_scope"] = "live_medium_clock" if medium_live else "recorded_medium_window"
            if medium_live:
                oi = self.off.index(float(r.t[i]))
                record["matched_OFF"] = dict(native_index=oi, native_time_s=float(self.off.t[oi]),
                                             source_snapshot_sha256=self.off.identity,
                                             point_m=self.off.a["human_point"][oi].tolist(),
                                             travel_mm=float(self.displacement["OFF"][oi]))
                record["ON_medium_travel_mm"] = float(self.displacement["ON"][i])
        else:
            text(d, (28, 884), "One unbroken actual ON history", 25, bold=True)
            text(d, (28, 925), "Native traces retain every saved sample; scene uses exact saved poses.", 21, MUTED)
            text(d, (28, 959), "Left-sample lookup only. No interpolation, dynamics or fabricated continuation.", 20, MUTED)
        caption = ("Actual native simulation · one continuous C ON run"
                   if final else "PILOT PREVIEW · NOT FINAL QA")
        if final and self.travel:
            # Keep the neutral caption inside the narrow inset-side gutter.
            first, second = caption.split(" · ", 1)
            text(d, (866, 1014), first + " ·", 18, MUTED)
            text(d, (866, 1038), second, 18, MUTED)
        else:
            text(d, (866 if self.travel else 28, 1014), caption,
                 18, MUTED if final else RED, not final)
        return im, record

    def close(self):
        self.scene.close()


def helpers():
    encoder, decoder = HELPERS/"media_helper", HELPERS/"decode_selected"
    require(encoder.is_file() and decoder.is_file(), "Existing Swift helpers are missing; no installation/compile is automatic")
    return encoder, decoder


def inspect_video(path, records, qa_dir):
    encoder, decoder = helpers()
    qa_dir.mkdir(parents=True, exist_ok=False)
    completed = subprocess.run([str(encoder), "inspect", str(path)], capture_output=True, text=True, check=True)
    (qa_dir/"inspect.log").write_text(completed.stdout+completed.stderr)
    result = json.loads(completed.stdout.strip().splitlines()[-1])
    require(result["decode_ok"] and result["decoded_frames"] == len(records), "Full decode/frame-count failure")
    require((result["width"], result["height"]) == SIZE and abs(result["fps"]-FPS) < 1e-6,
            "Encoded dimensions/fps differ")
    require(abs(result["duration_s"] - len(records)/FPS) <= 1/FPS+1e-6, "Encoded duration differs")
    raw = path.read_bytes()
    require(b"avc1" in raw and b"avcC" in raw, "Expected H.264 avc1/avcC")
    selected = {0, len(records)-1}
    seen = set()
    for j, row in enumerate(records):
        label = (row["mode"], row["scheduled_phase"], row["segment"])
        if label not in seen:
            seen.add(label)
            selected.add(j)
        if row.get("key_events"):
            selected.add(j)
        if j and row["mode"] != records[j-1]["mode"]:
            selected.add(max(0, j-1))
            selected.add(j)
    for key, choose in [("human_force_magnitude_N", max), ("table_Fn_N", max), ("H_start_mJ", min),
                        ("qp_delta_peak_Nm", max)]:
        selected.add(choose(range(len(records)), key=lambda j: records[j][key]))
    completed = subprocess.run([str(decoder), str(path), str(qa_dir),
                                ",".join(map(str, sorted(selected))), str(FPS)],
                               capture_output=True, text=True, check=True)
    (qa_dir/"selected_decode.log").write_text(completed.stdout+completed.stderr)
    decoded = json.loads(completed.stdout.strip().splitlines()[-1])
    sheet = Image.new("RGB", (960, math.ceil(len(decoded)/3)*220), "white")
    for j, row in enumerate(decoded):
        row["sha256"] = file_sha(row["path"])
        row["frame_record"] = records[row["encoded_frame"]]
        row["native_key_events"] = row["frame_record"].get("key_events", [])
        with Image.open(row["path"]) as source:
            thumb = source.convert("RGB").resize((320, 180), Image.Resampling.LANCZOS)
        x, y = (j % 3)*320, (j // 3)*220
        sheet.paste(thumb, (x, y))
        d = ImageDraw.Draw(sheet)
        text(d, (x+4, y+181), f'frame {row["encoded_frame"]} · t={row["frame_record"]["native_time_s"]:.5f}', 14)
        text(d, (x+4, y+200), row["frame_record"]["mode"], 14)
    sheet.save(qa_dir/"contact_sheet.jpg", quality=94)
    write_json(qa_dir/"DECODED_FRAMES.json", decoded)
    return dict(full_decode=result, selected_frames=decoded,
                contact_sheet_sha256=file_sha(qa_dir/"contact_sheet.jpg"),
                independent_encoded_video_review="PENDING")


def encode(run, layout, name, gate, idle_speed):
    require(name and Path(name).name == name and not Path(name).suffix, "--name must be a simple stem")
    encoder, decoder = helpers()
    VIDEOS.mkdir(parents=True, exist_ok=True)
    path = VIDEOS / (name+".mp4")
    work = VIDEOS / (name+".work")
    require(not path.exists() and not work.exists(), "Output already exists; use a new name")
    work.mkdir()
    require(file_sha(__file__) == RENDERER_SOURCE_SHA256, "Renderer changed after it was loaded")
    renderer_archive = work / "render_c_advisor.py"
    renderer_archive.write_bytes(RENDERER_SOURCE_BYTES)
    partial = work / "encoding.partial.mp4"
    mapping = schedule(run, idle_speed)
    records = []
    try:
        with (work/"encoder.stdout").open("w") as stdout, (work/"encoder.stderr").open("w") as stderr:
            proc = subprocess.Popen([str(encoder), "encode", str(partial), str(SIZE[0]), str(SIZE[1]), str(FPS)],
                                    stdin=subprocess.PIPE, stdout=stdout, stderr=stderr)
            try:
                for j, item in enumerate(mapping):
                    im, row = layout.frame(item["requested_native_time_s"], item["playback_rate"], final=True)
                    row.update(item, frame=j, video_time_s=j/FPS)
                    row["native_coverage_from_index"] = records[-1]["native_index"] if records else 0
                    records.append(row)
                    proc.stdin.write(im.tobytes())
                    if j % 90 == 0:
                        print(f'{j+1}/{len(mapping)} frames; native t={row["native_time_s"]:.6f}', flush=True)
                proc.stdin.close()
                require(proc.wait(timeout=180) == 0, "Encoder failed; see work logs")
            except BaseException:
                proc.kill()
                proc.wait(timeout=15)
                raise
        run.unchanged()
        if layout.off:
            layout.off.unchanged()
        require(file_sha(__file__) == RENDERER_SOURCE_SHA256, "Renderer changed during encoding")
        require(all(b["native_time_s"] >= a["native_time_s"] for a, b in zip(records, records[1:])),
                "Frame map has a native clock reversal")
        write_json(work/"frames.json", records)
        columns = ["frame", "video_time_s", "native_index", "native_time_s", "requested_native_time_s",
                   "playback_rate", "segment", "mode", "scheduled_phase", "policy_mode", "guard",
                   "brake_execution_state", "first_scheduled_Brake_time_s",
                   "H_start_mJ", "raw_H_mJ", "reserve_H_mJ", "eta_H_mJ", "table_Fn_N",
                   "human_force_magnitude_N", "qp_delta_peak_Nm", "fresh_Track_field_solve",
                   "source_snapshot_sha256"]
        with (work/"frames.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(records)
        qa = inspect_video(partial, records, work/"decoded")
        manifest = base_manifest(run, layout)
        manifest.update(output=str(path), mp4_sha256=file_sha(partial), external_audit=gate,
                        frames=len(records), duration_s=len(records)/FPS,
                        frame_map_json=str(work/"frames.json"), frame_map_sha256=file_sha(work/"frames.json"),
                        frame_csv_sha256=file_sha(work/"frames.csv"), media_validation=qa,
                        renderer_source_archive=str(renderer_archive),
                        renderer_source_archive_sha256=file_sha(renderer_archive),
                        native_key_events=native_key_events(run),
                        encoder_sha256=file_sha(encoder), decoder_sha256=file_sha(decoder),
                        idle_speed=idle_speed, status="ENCODED_AWAITING_INDEPENDENT_REVIEW")
        partial.rename(path)
        write_json(VIDEOS/(name+".json"), manifest)
        return manifest
    except BaseException as exc:
        write_json(work/"INTERRUPTED.json", dict(error=str(exc), saved_frame_records=len(records),
                                               status="NOT_FINAL", source_snapshot_sha256=run.identity))
        if records:
            write_json(work/"frames.partial.json", records)
        raise


def base_manifest(run, layout):
    return dict(run_root=str(run.root), source_hashes=run.hashes, source_snapshot_sha256=run.identity,
                renderer_sha256=RENDERER_SOURCE_SHA256, dimensions=list(SIZE), fps=FPS,
                camera=CAMERA, scene_box=list(SCENE_BOX), scene_displacement_scale=1.,
                native_fk_max_error_m=layout.scene.fk_max_error_m,
                force_arrow=dict(m_per_N=.12, maximum_m=.18, convention="actual human on robot"),
                H_clock="B_H_start at displayed pre-native-step time; raw/reserve from contemporaneous actual tick",
                actual_first_scheduled_Brake_time_s=run.first_scheduled_brake,
                motion_scope="saved native q/qvel, mj_kinematics + mj_comPos only",
                matched_OFF=dict(run_root=str(layout.off.root), hashes=layout.off.hashes,
                                 checks=layout.match) if layout.off else None,
                independent_final_review_rounds_completed=0)


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument("--run-root", type=Path, required=True)
    parser.add_argument("--matched-off-root", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--preview", type=Path, help="New pilot PNG under advisor_three_pushes/presentation")
    group.add_argument("--encode", action="store_true", help="Final encoding, external audit PASS required")
    parser.add_argument("--at-native-time", type=float)
    parser.add_argument("--final-audit", type=Path)
    parser.add_argument("--name", default="C_advisor_primary")
    parser.add_argument("--idle-speed", type=float, default=1., help="Explicit idle compression; final resumed Track stays 1x")
    args = parser.parse_args()
    require(Path.cwd().resolve() == ROOT, "Run from the C worktree")
    require(subprocess.check_output(["git", "branch", "--show-current"], text=True).strip()
            == "track/compliance", "Expected track/compliance branch")
    require(math.isfinite(args.idle_speed) and args.idle_speed >= 1., "Idle speed must be finite and >=1")
    run = Run(args.run_root)
    off = Run(args.matched_off_root) if args.matched_off_root else None
    gate = final_gate(run, args.final_audit) if args.encode else None
    layout = Layout(run, off)
    try:
        if args.preview:
            path = confined(args.preview, STUDY/"presentation")
            require(path.suffix.lower() == ".png" and not path.exists() and not path.with_suffix(".json").exists(),
                    "Preview must be a new PNG and sidecar")
            clock = float(run.t[-1]) if args.at_native_time is None else args.at_native_time
            image, row = layout.frame(clock, 1., final=False)
            run.unchanged()
            if off:
                off.unchanged()
            path.parent.mkdir(parents=True, exist_ok=True)
            image.save(path)
            manifest = base_manifest(run, layout)
            manifest.update(status="PILOT_LAYOUT_PREVIEW_ONLY", preview_sha256=file_sha(path),
                            actual_frame=row, requested_native_time_s=clock,
                            no_final_candidate_selected=True)
            write_json(path.with_suffix(".json"), manifest)
            print(json.dumps(dict(preview=str(path), native_time_s=row["native_time_s"],
                                  native_fk_max_error_m=layout.scene.fk_max_error_m)))
        else:
            result = encode(run, layout, args.name, gate, args.idle_speed)
            print(json.dumps(dict(output=result["output"], status=result["status"])))
    finally:
        layout.close()


if __name__ == "__main__":
    main()
