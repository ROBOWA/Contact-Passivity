# Gate A: immutable accepted numerical failure reproduction

Accepted source revision: `ff1f28a036c9542bfaf5122e296c17803f3fc43c`.
Output: `results/stage6_solver_20261118/gateA_saved/`.
No Stage 5 artifacts or controller behavior files were changed by this check.
The original `dual_candidate_qp.py` and causal driver were extracted from that
revision before the live numerical repair. Their SHA256 values are:

* solver: `47d55ee7b82a9dc98e3a588f020cb18df1acc9063460906e79ee2d6907a30c13`
* causal driver: `923d8eee3e6e2e786d0b6e2a3ccc6bc6da751467827fb394f60578d29f9bfee6`

The standalone runner imports this frozen solver into **its own process**;
parent-process/live solver changes cannot alter these old results.

| Saved problem | Iteration cap | Original result | Hard feasibility | Level-1 optimum | Measured wall time |
|---|---:|---|---|---:|---:|
| prospective 63.212 s | 30,000 | Level-2 maximum iterations | feasible, Phase-I 0 | 0.2634094279034453 | 0.05098 s |
| prospective 63.212 s | 300,000 | Level-2 maximum iterations | feasible, Phase-I 0 | 0.2634094279034453 | 0.50015 s |
| genuine BH=0 | 30,000 | hard affine infeasible | infeasible | N/A | 0.00130 s |
| genuine BH=0 | 300,000 | hard affine infeasible | infeasible | N/A | 0.00109 s |

For a failed old result, `CandidateQPResult.level1_optimum` is unset; the
successful first-stage value is retained in `diagnostics.level1_optimum`.
The reporting above reads that diagnostic rather than treating `None` as
failure of the first stage.

The BH=0 conflict is `account_prefix` alone. Its constant row `energy_J:1`
has upper `-1.2572652916805338e-6 J`, all torque coefficients exactly zero,
and declared tolerance `1e-10 J`. Actuator/slew alone is feasible. This is a
real sampled account-row conflict in the chosen policy/input state, not a
universal physical-impossibility proof.

The archived deliberate 9 N verifier context has a **solved** original QP,
feasible original hard rows and level-1 optimum zero. Its tighter nonlinear
rejection remains a separate disclosed injection. This numerical check did
not re-execute that nonlinear plant fixture; the later repaired-path regression
covers its supervisor semantics separately.

## Causal replay, not only stored matrices

The frozen accepted driver replayed 204,840 recorded past native commands and
known forces, reconstructing the force-feedback/controller/Recover state.
Every q/v boundary was bit-identical. Maximum saved-request discrepancy was
`5.083933274363517e-11 Nm`, below the unchanged `1e-10 Nm` tolerance.
The prospective original failure reproduced at `63.212000000210814 s`, with
exactly zero theta and soft-intercept errors. Total time was **23.73137 s**
(history replay **22.17923 s**).

All **13 arrays** in each of the three newly reconstructed problems 00/01/02
are exactly equal to the preserved Stage 5 numerical arrays. This comparison
is to the archived causal reconstructions. The original future A/H matrices
were never archived, so no byte-comparison to those unsaved originals is
claimed. The past replay uses realized past inputs only; prospective forces
come from the declared script and current/candidate state, not future plant
measurements.

Machine-readable outputs: `summary.json`, `saved_matrix_replays.json`,
`late_hard_diagnostic.json`, `BH0_hard_diagnostic.json`,
`tight_verifier_qp_replay.json`, `causal_matrix_comparison.json`, and
`causal_reconstruction/reconstruction.json`.

## Reproduction command

From the worktree, use a fresh output directory (the runner refuses to
replace the causal output). Copy `reproduce_original.py`,
`dual_candidate_qp.py`, and `stage5_reconstruct.py` from the preserved
`gateA_saved` directory into that new directory, then run:

```sh
PYTHONPATH=. /Users/carl/code/contactPassivity/.venv/bin/python results/NEW_gateA/reproduce_original.py
```

The script deliberately fixes the accepted historical input path
`results/stage4b-continuous-attempt6-20261118`. The successful original command
used `results/stage6_solver_20261118/gateA_saved/reproduce_original.py` and is
captured in `execution.log`. An initial missing-PYTHONPATH launch stopped at
import before any numerical work; the successful command above corrects that
shell-launch issue.

No PDF bytes were received locally. The equation audit uses the user's
transcription and stated PDF identity
`51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd`.
These are offline numerical/simulation results, not realtime or hardware claims.
