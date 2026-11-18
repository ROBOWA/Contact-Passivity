"""Plot saved Stage 3 supervisor fixtures, without replaying simulation.

Example::

    python -m kuka_table_sim.stage3_supervisor_plots \
        --results results/stage3-supervisor-final-20261118 \
        --out results/stage3-supervisor-final-20261118/strong_terminal.png \
        --qp-inset

Columns are the saved ``strong`` and ``terminal`` cases.  Missing or not-yet-
written cases remain explicitly unavailable.  No trace is filtered/resampled.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def load_case(results: Path, name: str) -> dict:
    """Read only the small tick/summary documents and required physical arrays."""
    folder = Path(results) / name
    paths = (folder / "physical_log.npz", folder / "ticks.json")
    if not all(p.is_file() for p in paths):
        return {"name": name, "available": False, "reason": "saved physical log/ticks pending"}
    try:
        ticks = json.loads(paths[1].read_text())
        with np.load(paths[0], allow_pickle=False) as source:
            keys = ("t", "t_end", "b_E", "B_H", "p_H", "task_force", "human_force")
            arrays = {key: source[key].copy() for key in keys}
        n = len(arrays["t"])
        if not n or any(len(a) != n for a in arrays.values()):
            raise ValueError("empty or inconsistent saved arrays")
        if arrays["task_force"].shape != (n, 3) or arrays["human_force"].shape != (n, 3):
            raise ValueError("expected three-dimensional physical forces")
        summary_path = folder / "summary.json"
        summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    except (OSError, ValueError, KeyError, EOFError) as exc:
        return {"name": name, "available": False, "reason": f"saved artifacts incomplete: {exc}"}
    t0 = float(ticks[0]["t_s"]) if ticks else float(arrays["t"][0])
    return dict(name=name, available=True, folder=folder, arrays=arrays,
                ticks=ticks, summary=summary, t0=t0)


def _first_time(ticks: list[dict], phase: str) -> float | None:
    return next((float(row["t_s"]) for row in ticks
                 if row.get("dispatched_phase") == phase), None)


def plot_summary(results: Path, out: Path, *, qp_inset: bool = False) -> dict:
    """Write a 4x2 figure from existing logs; return concise provenance/status."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    cases = [load_case(results, name) for name in ("strong", "terminal")]
    fig, axes = plt.subplots(4, 2, figsize=(14.2, 12.8), sharex="col")
    colors = dict(balance="#1764ab", raw="#d46a08", bounded="#138c7d",
                  power="#a12f5b", normal="#383838", human="#8c5bb7")
    status = {}
    for col, case in enumerate(cases):
        axcol = axes[:, col]
        name = case["name"]
        status[name] = {"available": case["available"]}
        if not case["available"]:
            status[name]["reason"] = case["reason"]
            axcol[0].set_title(f"{name.capitalize()} — saved evidence unavailable")
            for ax in axcol:
                ax.text(.5, .5, case["reason"], ha="center", va="center",
                        transform=ax.transAxes, wrap=True, fontsize=9)
                ax.set_axis_off()
            continue
        a, ticks, summary, t0 = (case[k] for k in ("arrays", "ticks", "summary", "t0"))
        physical_time = a["t"] - t0
        settlement_time = a["t_end"] - t0
        tt = np.asarray([float(r["t_s"]) - t0 for r in ticks])
        raw = np.asarray([r.get("theta_sw_J", [np.nan, np.nan]) for r in ticks])
        bounded = np.asarray([r.get("theta_qp_J", [np.nan, np.nan]) for r in ticks])
        initial = ticks[0].get("actual_balances_J") if ticks else None
        for row, (key, factor, component) in enumerate((("b_E", 1., 0), ("B_H", 1e6, 1))):
            t_balance, balance = settlement_time, a[key] * factor
            if initial is not None:
                t_balance = np.r_[0., t_balance]
                balance = np.r_[float(initial[component]) * factor, balance]
            axcol[row].plot(t_balance, balance, color=colors["balance"], lw=1.5,
                            label=r"$b_E=E_c-E_{min}$" if row == 0 else r"$B_H$")
            if len(tt):
                axcol[row].step(tt, raw[:, component] * factor, where="post",
                                color=colors["raw"], lw=1.2, label=r"raw $\theta^{sw}$")
                axcol[row].step(tt, bounded[:, component] * factor, where="post",
                                color=colors["bounded"], lw=1.1, ls="--",
                                label=r"bounded $\theta^{QP}$")
            axcol[row].axhline(0., color="black", lw=.65, alpha=.45)
            axcol[row].legend(loc="best", fontsize=8, framealpha=.85)
        axcol[0].set_ylabel("Controller balance / thresholds (J)")
        axcol[1].set_ylabel("Human balance / thresholds (µJ)")
        axcol[2].plot(physical_time, a["p_H"] * 1e3, color=colors["power"], lw=1.,
                      label=r"signed $p_H=-f_H^T v_H$")
        axcol[2].axhline(0., color="black", lw=.75, alpha=.6)
        axcol[2].set_ylabel("Outgoing human power (mW)")
        axcol[2].legend(loc="best", fontsize=8)
        axcol[3].plot(physical_time, a["task_force"][:, 2], color=colors["normal"],
                      lw=1., label=r"measured $F_n$ (+compression)")
        axcol[3].plot(physical_time, np.linalg.norm(a["human_force"], axis=1),
                      color=colors["human"], lw=1., label=r"actual $\|f_H\|$")
        axcol[3].set_ylabel("Physical force (N)")
        axcol[3].legend(loc="best", fontsize=8)
        axcol[3].set_xlabel(f"Simulation time since fixture entry (s); entry t={t0:.3f} s")
        brake = _first_time(ticks, "Brake")
        strict_yield = summary.get("yield_entry_time_s")
        if strict_yield is None:
            strict_yield = _first_time(ticks, "Yield")
        brake = None if brake is None else brake - t0
        strict_yield = None if strict_yield is None else float(strict_yield) - t0
        for ax in axcol:
            if brake is not None:
                ax.axvline(brake, color="#9b6c00", ls=":", lw=1.15)
            if strict_yield is not None:
                ax.axvline(strict_yield, color="#24713e", ls="-.", lw=1.15)
            if brake is not None and strict_yield is not None:
                ax.axvspan(brake, strict_yield, color="#dfbc68", alpha=.10)
            ax.grid(True, alpha=.2)
            ax.set_xlim(0., max(float(settlement_time[-1]), .001))
            ax.ticklabel_format(axis="y", style="plain", useOffset=False)
        completed = summary.get("completed")
        result = "completed" if completed is True else "incomplete" if completed is False else "summary pending"
        axcol[0].set_title(f"{name.capitalize()} — {result}; raw recorded samples", fontsize=11)
        if qp_inset:
            applied = [r for r in ticks if r.get("dispatched_phase") == "Track"
                       and 0. <= float(r["t_s"]) - t0 <= .020]
            if applied:
                inset = axcol[2].inset_axes([.54, .48, .43, .43])
                it = np.asarray([float(r["t_s"]) - t0 for r in applied]) * 1e3
                intervention = [r.get("qp", {}).get("delta_peak_Nm", 0.) for r in applied]
                inset.step(it, intervention, where="post", color="#383838", lw=.9)
                inset.plot(it, intervention, ".", color="#383838", ms=2.5)
                inset.set(xlim=(0, 20), xlabel="fixture time (ms)", ylabel="Nm")
                inset.set_title(r"Applied Track $\|\delta\tau\|_\infty$", fontsize=7)
                inset.tick_params(labelsize=6)
                inset.xaxis.label.set_size(6)
                inset.yaxis.label.set_size(6)
                inset.grid(True, alpha=.15)
        status[name].update(samples=len(physical_time), completed=completed,
                            absolute_entry_s=t0, first_brake_command_s=brake,
                            strict_yield_entry_s=strict_yield,
                            physical_log=str(case["folder"] / "physical_log.npz"),
                            ticks=str(case["folder"] / "ticks.json"))
    fig.suptitle("KUKA Stage 3 — recorded dual-ledger supervisor evidence", fontsize=15, y=.991)
    fig.legend(handles=[Line2D([], [], color="#9b6c00", ls=":", label="first actual Brake command"),
                        Line2D([], [], color="#24713e", ls="-.", label="strict Yield: first actual fixed-policy command")],
               loc="upper center", bbox_to_anchor=(.5, .973), ncol=2, fontsize=9)
    fig.text(.5, .012, "No filtering/resampling. Balances: settled substep end; power/force: actual substep start. "
             "pH > 0 spends BH; pH < 0 charges BH. Thresholds: fast-tick samples, held between ticks.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(.012, .033, .998, .949), h_pad=1.)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return dict(plot=str(out), results=str(results), cases=status, filtered=False)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--qp-inset", action="store_true", help="show applied Track corrections in first 20 ms")
    args = parser.parse_args(argv)
    print(json.dumps(plot_summary(args.results, args.out, qp_inset=args.qp_inset), sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
