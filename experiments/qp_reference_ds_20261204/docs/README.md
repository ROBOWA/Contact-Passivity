# v5 dual-account QP around the proposed DS (sphere wiping)

Branch `research/qp-reference-ds-20261204`, folder `experiments/qp_reference_ds_20261204`.
The v5 weighted dual-account QP (Track / Brake, actuator account C, human account H, human-force
observer) is the one in `results/releases/rss_v5_h18_1000_500`; its sphere integration was copied
from `results/sphere_A_live/20261203_A_s2xe15ha` (code only). `run_qp.py` reproduces that
experiment's 10 mm/s trial record-for-record (all 7,656 native records identical), then swaps
only the DS's normal feedforward. Conditions, metrics and rules: `../PRE_REGISTRATION.md`
(committed before any proposed-law QP run). 72 runs, none crashed.

## Short answer

- **The QP works with the proposed DS unchanged.** Swapping the DS changes the normal force and
  nothing else of note: where both laws track, Brake triggers within 0.07 s of the archived-law run,
  human work and the minimum human balance are the same, and the true human balance stays
  above zero in all 18 proposed-law QP runs (lowest 1.78 mJ).
- **The proposed law keeps its normal-force advantage under the QP:** Track force RMSE is
  lower in 17 of 18 matched pairs, median 72% lower.
  D = 150: 0.033-0.089 N vs 0.126-0.365 N (and vs ~9.05 N on the 30%-softer surface, where the
  archived law collapses to ~1 N). D = 400: 0.12-0.27 N vs 0.26-0.57 N.
- **Wiping within +/-1 N is unchanged** (the two laws share the tangential law), except that
  the archived law wipes nothing in band on the soft surface at D = 150 (0 mm vs 21-46 mm).
- **Pre-registered rules, all three strictly not met:**
  1. protection: true H > 0 in 18/18 and no Brake-budget overrun in 18/18, but **one QP failure**
     (start-up, below) -> rule not met;
  2. force better in 17/18 (the 18th pair is that start-up run, which never tracked);
  3. in-band distance not lower in 15/18 (that run, plus two pairs lower by 0.06 mm and 0.25 mm).
- **What the QP adds (QP off):** without the QP the person receives more work than the
  18.95 mJ budget in every D = 400 run (true balance down to -24 ... -247 mJ) and in the
  20 mm/s D = 150 runs (-16 to -17 mJ); with the QP it never goes below 1.4 mJ (1.78 mJ for the
  proposed law). At D = 150 and 10-15 mm/s the 4 N push overpowers the soft DS, the person does
  work on the robot and no Brake is needed: the proposed law stays above 10 mJ with or without
  the QP.
- **Unchanged limitation:** after an H-triggered Brake the sustained 4 N push carries the arm to
  the workspace limit and the run stops (all D = 400 runs and all 20 mm/s runs, at 6.2-8.6 s;
  the start-up failure below at 4.9 s),
  exactly as in the archived experiment. It does not depend on the DS.
- **Side observation:** with the QP on, both laws track force better than with it off
  (e.g. D = 150, 38 kN/m, 10 mm/s: archived 0.146 vs 0.253 N; proposed 0.034 vs 0.059 N). The QP
  changes every Track command (about 0.1 Nm RMS at D = 150 and 0.5-0.65 Nm at D = 400).

## The one QP failure

Every run starts from a 10 mm/s in-contact state and the speed reference jumps to 15 or 20 mm/s
at t = 0 (the archived protocol). In the proposed-law run at D = 400, 26.6 kN/m, 20 mm/s, the
nominal torque at the second command had moved further from the last applied torque than the
slew budget plus the QP's correction radius allow; the QP's torque box was empty
(`ACTUATOR_BOX_EMPTY`), Brake took over at 2 ms as designed, and the run later stopped on an
unexpected-collision check during Brake (4.88 s). The archived law did not hit this in the same
cell. A ramped speed change would avoid it, but the protocol was kept as registered.

## Figures

![D=150 traces](figQ1_traces_D150_k38_v10.png)

![D=400 traces](figQ2_traces_D400_k38_v10.png)

![pairs](figQ3_pairs_qp_on.png)

Every run: `TABLES_QP.md`, `QP_RESULTS.csv`; verdict counts: `QP_SUMMARY.json`.

## Reproduce

```sh
cd results/worktrees/qp-reference-ds/experiments/qp_reference_ds_20261204
PY=/Users/carl/code/contactPassivity/.venv/bin/python
# checkpoints (already committed): make_checkpoint.py --law L --d D --plant-k K --out checkpoints/L_DD_kK.json
$PY -B run_matrix.py --out ../../results/qp-reference-ds/matrix --jobs 6     # 72 runs, ~2 min each
$PY -B analyze_qp.py --runs ../../results/qp-reference-ds/matrix --out docs
$PY -B plot_qp.py --runs ../../results/qp-reference-ds/matrix --results docs --out docs
```

The canonical v5 modules are imported in place from `results/releases/rss_v5_h18_1000_500`
(hash-pinned in `SOURCE_PIN.json`); robot meshes are symlinked from the same release. Raw run
records (~1.5 GB) stay under the git-ignored `results/qp-reference-ds/`.
