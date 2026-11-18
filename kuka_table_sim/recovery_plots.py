"""Plot saved independent Stage 4A cases; never replay dynamics or filter logs.

    python -m kuka_table_sim.recovery_plots --results RESULTS --out cases.png

``--jets-out jets.png`` additionally shows the rejoin actual/reference planar
jets and the saved three-dimensional velocity/acceleration handoff errors.
Missing cases are labeled unavailable so this can also inspect a partial batch.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


CASES = ("rejoin", "insufficient", "recontact_fill", "recontact_connector")
MODE_COLORS = dict(Track="#87b58d", Recover="#e1be6c", Brake="#de9678",
                   Yield="#aab7c5", TerminalYield="#b2a0c7", Halted="#d27f7f")


def _json(path, default):
    return json.loads(path.read_text()) if path.is_file() else default


def load_case(results, name):
    folder = Path(results)/name
    try:
        ticks = _json(folder/"ticks.json", [])
        with np.load(folder/"physical_log.npz", allow_pickle=False) as source:
            a = {key: source[key].copy() for key in
                 ("t", "t_end", "b_E", "B_H", "p_H", "task_force")}
        if not ticks or not len(a["t"]):
            raise ValueError("empty saved ticks/physical trace")
        return dict(name=name, available=True, arrays=a, ticks=ticks,
                    summary=_json(folder/"summary.json", {}),
                    jumps=_json(folder/"transfer_jumps.json", []),
                    t0=float(a["t"][0]), folder=folder)
    except (OSError, ValueError, KeyError, EOFError) as exc:
        return dict(name=name, available=False, reason=f"saved case pending: {exc}")


def _mode_runs(case):
    rows = case["ticks"]
    ends = [i for i in range(1, len(rows)) if rows[i]["mode"] != rows[i-1]["mode"]]
    starts = [0]+ends
    ends += [len(rows)]
    for start, end in zip(starts, ends):
        lo = float(rows[start]["t_s"])-case["t0"]
        hi = (float(rows[end]["t_s"]) if end < len(rows)
              else float(case["arrays"]["t_end"][-1]))-case["t0"]
        yield lo, hi, rows[start]["mode"]


def _markers(case):
    s = case["summary"]
    return [(float(s[key])-case["t0"], label, color, style)
            for key, label, color, style in
            (("physical_handoff_s", "measured Track handoff", "#16652d", "--"),
             ("recontact_time_s", "known human recontact", "#ab2940", "-."),
             ("latch_time_s", "terminal latch", "#222222", ":"))
            if s.get(key) is not None]


def _balance_trace(case, key, component):
    """Include both sides of exact paid jumps, not a diagonal across a jump."""
    a, t0 = case["arrays"], case["t0"]
    samples = [(float(t)-t0, float(v), 0) for t, v in zip(a["t_end"], a[key])]
    initial = case["summary"].get("initial_balances_J")
    if initial is not None:
        samples.append((0., float(initial[component]), -1))
    for jump in case["jumps"]:
        t = float(jump["time_s"])-t0
        samples.append((t, float(jump["before_J"][component]), 1))
        samples.append((t, float(jump["after_J"][component]), 2))
    samples.sort(key=lambda v: (v[0], v[2]))
    return np.asarray([(t, value) for t, value, _ in samples]).T


def _decorate(ax, case):
    for lo, hi, mode in _mode_runs(case):
        ax.axvspan(lo, hi, color=MODE_COLORS.get(mode, "#cccccc"), alpha=.14, lw=0)
    for t, _, color, style in _markers(case):
        ax.axvline(t, color=color, ls=style, lw=1.)
    ax.set_xlim(0., max(.001, float(case["arrays"]["t_end"][-1])-case["t0"]))
    ax.grid(True, alpha=.2)
    ax.ticklabel_format(axis="y", style="plain", useOffset=False)


def _saved_target(results, case):
    # Prefer explicitly logged actual-controller targets.  Otherwise the rejoin
    # column may show its saved planned-route target, clearly labeled as such.
    rows = case["ticks"]
    pairs = [(float(r["t_s"]), r["force_target_N"]) for r in rows
             if r.get("force_target_N") is not None]
    if pairs:
        return np.asarray(pairs, float), "logged force target", "ticks.json"
    if case["name"] == "rejoin":
        for name in ("recovery_plan.json", "plan.json"):
            path = Path(results)/name
            if path.is_file():
                try:
                    plan = _json(path, {})
                except (OSError, ValueError):
                    continue
                pairs = [(float(r["t_s"]), float(r["force_target_N"]))
                         for r in plan.get("rows", []) if r.get("force_target_N") is not None]
                if pairs:
                    return np.asarray(pairs), "saved route force target", str(path)
    return None, None, None


def plot_cases(results, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    results, out = Path(results), Path(out)
    cases = [load_case(results, name) for name in CASES]
    fig, axes = plt.subplots(4, 4, figsize=(17., 11.5), sharex="col")
    status = {}
    for col, case in enumerate(cases):
        axcol = axes[:, col]
        name = case["name"]
        status[name] = dict(available=case["available"])
        if not case["available"]:
            axcol[0].set_title(name.replace("_", " ")+" — pending", fontsize=11)
            for ax in axcol:
                ax.text(.5, .5, "Saved case unavailable", ha="center", va="center",
                        transform=ax.transAxes, fontsize=9)
                ax.set_axis_off()
            continue
        a, rows, s, t0 = (case[k] for k in ("arrays", "ticks", "summary", "t0"))
        t, tend = a["t"]-t0, a["t_end"]-t0
        balance_t, be = _balance_trace(case, "b_E", 0)
        bh_t, bh = _balance_trace(case, "B_H", 1)
        ax, right = axcol[0], axcol[0].twinx()
        l1 = ax.plot(balance_t, be, color="#1764ab", lw=1.3, label=r"$b_E$ (J)")
        l2 = right.plot(bh_t, bh*1e3, color="#8b4d9b", lw=1.2, label=r"$B_H$ (mJ)")
        ax.set_ylabel(r"$b_E$ (J)", color="#1764ab")
        right.set_ylabel(r"$B_H$ (mJ)", color="#8b4d9b")
        right.tick_params(axis="y", labelcolor="#8b4d9b", labelsize=8)
        right.ticklabel_format(axis="y", style="plain", useOffset=False)
        ax.legend(l1+l2, [line.get_label() for line in l1+l2], loc="best", fontsize=8)
        jump_t = [0.]+[float(j["time_s"])-t0 for j in case["jumps"]]
        paid = [0.]+np.cumsum([float(j["delta_J"]) for j in case["jumps"]]).tolist()
        jump_t.append(float(tend[-1])); paid.append(paid[-1])
        axcol[1].step(jump_t, np.asarray(paid)*1e3, where="post", color="#67528d", lw=1.3)
        axcol[1].set_ylabel("Cumulative paid refill (mJ)")
        axcol[1].text(.03, .94, f"{len(case['jumps'])} recorded jumps", transform=axcol[1].transAxes,
                      va="top", fontsize=8)
        fn = a["task_force"][:, 2]
        axcol[2].plot(t, fn, color="#383838", lw=.9, label=r"native $F_n$ (+compression)")
        target, label, source = _saved_target(results, case)
        if target is not None:
            axcol[2].plot(target[:, 0]-t0, target[:, 1], color="#cd6a0b", ls="--", lw=1., label=label)
        axcol[2].set_ylabel("Normal force (N)")
        if np.max(abs(fn))==0.:axcol[2].set_ylim(0.,1.)
        axcol[2].legend(loc="best", fontsize=7)
        row_t = np.asarray([r["t_s"] for r in rows])
        tick_index = np.clip(np.searchsorted(row_t, a["t"], side="right")-1, 0, len(rows)-1)
        modes = np.asarray([r["mode"] for r in rows])[tick_index]
        zero_recover = (modes == "Recover") & (fn <= 1e-12)
        zero_duration = float((a["t_end"]-a["t"])[zero_recover].sum())
        if zero_duration > 0:
            axcol[2].text(.025, .035, f"Recover: Fn=0 for {zero_duration*1e3:.1f} ms",
                          color="#a32e30", fontsize=7.5, transform=axcol[2].transAxes,
                          bbox=dict(facecolor="white", alpha=.85, edgecolor="none"))
        axcol[3].plot(t, a["p_H"]*1e3, color="#a12f5b", lw=.9)
        axcol[3].axhline(0., color="black", lw=.6, alpha=.5)
        contact = np.asarray([bool(r.get("contact_active", False)) for r in rows])
        axcol[3].fill_between(row_t-t0, 0., .065, where=contact, step="post",
                              transform=axcol[3].get_xaxis_transform(), color="#bd3347", alpha=.65)
        axcol[3].set_ylabel(r"Signed outgoing $p_H$ (mW)")
        if np.max(abs(a['p_H']))==0.:axcol[3].set_ylim(-.01,.01)
        axcol[3].set_xlabel(f"Time since entry (s)\nentry t={t0:.3f} s")
        complete = "passed finite case" if s.get("completed") is True else "case incomplete"
        axcol[0].set_title(f"{name.replace('_', ' ')}\n{complete}", fontsize=11)
        for ax in axcol:
            _decorate(ax, case)
            ax.tick_params(labelsize=8)
        status[name].update(samples=len(t), completed=s.get("completed"),
                            zero_force_in_Recover_s=zero_duration, target_source=source)
    fig.suptitle("Stage 4A — independent finite recovery / funding / recontact fixtures", fontsize=15, y=.993)
    fig.legend(handles=[Patch(facecolor=color, alpha=.5, label=mode) for mode, color in MODE_COLORS.items()],
               loc="upper center", bbox_to_anchor=(.5, .965), ncol=6, fontsize=9)
    fig.legend(handles=[Line2D([], [], color=color, ls=style, label=label) for label, color, style in
                        (("measured Track handoff", "#16652d", "--"),
                         ("known human recontact", "#ab2940", "-."),
                         ("terminal latch", "#222222", ":"))]
               +[Patch(facecolor="#bd3347", label="known human contact (bottom band)")],
               loc="lower center", bbox_to_anchor=(.5, .026), ncol=4, fontsize=8)
    fig.text(.5, .012, "Raw samples; no filtering. Tank balances: substep end; power/force: substep start. "
             "Paid jumps are exact steps. Recover temporarily unloads table (Fn=0); contact is not uninterrupted.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(.005, .065, .995, .932), w_pad=1.8, h_pad=1.2)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return dict(plot=str(out), results=str(results), filtered=False, cases=status)


def plot_rejoin_jets(results, out):
    """Optional raw actual/reference planar jets and full-vector gate errors."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    case = load_case(results, "rejoin")
    fig, axes = plt.subplots(3, 2, figsize=(12., 10.), sharex=True)
    rows = ([r for r in case["ticks"] if "reference_x" in r] if case["available"] else [])
    if not rows:
        for ax in axes.flat:
            ax.text(.5, .5, "Saved rejoin jets unavailable", ha="center", transform=ax.transAxes)
    else:
        dt = float(np.median(np.diff([r["t_s"] for r in case["ticks"]])))
        t = np.asarray([r.get("t_end_s", float(r["t_s"])+dt) for r in rows])-case["t0"]
        limits = case["summary"].get("handoff_tolerances", {})
        for i, (jet, scale, units, limit_key) in enumerate(
                (("x", 1e3, "mm", "position_m"), ("v", 1e3, "mm/s", "velocity_m_s"),
                 ("a", 1., "m/s²", "acceleration_m_s2"))):
            actual = np.asarray([r["actual_"+jet] for r in rows])
            reference = np.asarray([r["reference_"+jet] for r in rows])
            origin = actual[0].copy() if jet == "x" else np.zeros(3)
            for j, color in enumerate(("#1764ab", "#bb5e13")):
                axes[i, 0].plot(t, (actual[:, j]-origin[j])*scale, color=color, lw=.9, label=f"actual {'xy'[j]}")
                axes[i, 0].plot(t, (reference[:, j]-origin[j])*scale, color=color, lw=1., ls="--", label=f"reference {'xy'[j]}")
            vector = (actual-reference)[:, :2] if jet == "x" else actual-reference
            error = np.linalg.norm(vector, axis=1)*scale
            axes[i, 1].plot(t, error, color="#a12f5b", lw=1., label="planar error" if jet == "x" else "3D error")
            if limit_key in limits:
                axes[i, 1].axhline(limits[limit_key]*scale, color="#24713e", ls="--", lw=1., label="declared handoff limit")
            label = "position relative to first actual x/y" if jet == "x" else f"{jet} planar components"
            axes[i, 0].set_ylabel(f"{label} ({units})")
            axes[i, 1].set_ylabel(f"{jet} error ({units})")
            for ax in axes[i]:
                _decorate(ax, case)
                ax.legend(loc="best", fontsize=8)
        for ax in axes[-1]:
            ax.set_xlabel("Simulation time since fixture entry (s)")
    fig.suptitle("Saved rejoin reference jets and measured tracking — raw, unfiltered", fontsize=14)
    fig.text(.5, .012, "Jets: tick end (t_s + fast-step duration); position components share the same initial actual coordinate offset.\n"
             "Analytic C2 reference continuity does not imply C2 measured tracking; native contact unloads during Recover.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(.01, .035, .99, .963))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return dict(plot=str(out), samples=len(rows), filtered=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jets-out", type=Path)
    args = parser.parse_args(argv)
    result = plot_cases(args.results, args.out)
    if args.jets_out is not None:
        result["jets"] = plot_rejoin_jets(args.results, args.jets_out)
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
