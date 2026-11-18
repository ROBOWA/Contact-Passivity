# Stage 4B local result

One continuous native KUKA trajectory passed the declared finite checks: **53.791 s**, from audited native time 12.000 to 65.791 s. No stitching, in-run bank reset or imposed robot motion was used. External supervisor review and boundary sweeps are pending.

| Event (native clock) | Evidence |
|---|---|
| Nominal, 12–24 s | 2.000448 measured turns; human bank exactly 4.2 mJ. |
| Weak, 24–24.6 s | Zero QP correction. |
| Medium, 24.8–25.4 s | Track throughout; 285 corrected milliseconds, peak max-joint deviation 0.304369 Nm. |
| Strong | 108 corrected milliseconds, peak 0.348752 Nm; raw H guard at 25.744 s, fixed Yield at 25.831 s. |
| Paid rejoin | 99 contact-free payments, total 2.944303 mJ; Recover at 29.131 s and measured Track at 31.231 s. |
| Late fallback | Numerical level-2 QP failure at admission 63.210 s (future candidate 63.212 s) started a verified Brake. Both iteration caps failed; this was not hard infeasibility. |
| Permanent termination | Actual E-reserve guard at 63.221 s latched terminal **during Brake**. Same fixed Yield from 63.291 to 65.791 s; no later transfer or restart. |

The late numerical failure is retained, so this is **not a fault-free, E-guard-first initial Brake**. The real guard nevertheless permanently selected Terminal Yield from the valid braking continuation.

Minimum available controller bank was **19.777186 mJ** (physical Ec minimum 1.019777186 J, Emin 1 J); minimum human bank was **1.112404 mJ**. Maximum ledger closure error was 9.06e-14 J. Credits were zero. Actual motor work, signed human work, physical upper spill and paid jumps are logged separately.

Same-entry, fixed-policy input counterfactuals isolate added motion from coasting: max vector displacement difference was **1.216096 mm ordinary / 1.194141 mm terminal**, above the declared 1 mm threshold. Both use exactly the same piY torque law. Over each 2.5 s observation, ordinary maximum positive pH was 2.03319e-11 W (gross positive work 8.25156e-14 J); terminal values were zero. The named power tolerance is 1e-7 W.

Nominal clean cycles spend about 0.237 J/turn. The initial **1.173206 J upper spill** and the first post-Recover transient are reported separately. This recovery had **532.25 ms of zero normal force during verified approach**; it is not the prior Stage 4A seed's 130.5 ms result.

The declared empirical margins are etaE=15 mJ and etaH=1.15 mJ. They have no uniform bound proof. Native integration is 0.25 ms, virtual supervision 1 kHz/100 Hz with 2/3 ms scheduled latency. Measured harness wall time was 928.482 s; no realtime claim is made. Native contact storage/dissipation is not certified or refunded.

Validation: **427 full regressions**, **102 final focused simulation checks**, and **18 final visualization/diagnostic checks** passed. See `validation.json`, `performance.json`, `summary.json`, `yield_compliance.json`, and the independent audit receipt. The exact executed runner and source hashes remain in the run directory.

Artifacts are local in:

`results/stage4b-continuous-attempt6-20261118/`

- `continuous_demo.mp4`: full, contiguous, 1× playback; fully decoded.
- `interaction_detail_0p1x.mp4`: contiguous native 24–28.8 s at 0.1×; timestamps are explicit.
- `diagnostics/diagnostics.png` and `diagnostics/diagnostics.json`: raw measurements, mode shading, powers, banks, reserves, shaping, payments, clipping/validity and rejection cause.
- `artifact_manifest.json` and `stage4b_review_package.zip`: final sizes, SHA256 and compact review package. Full native logs remain local and are not duplicated in the review ZIP.

Repeat from this worktree using a **new** output directory:

```sh
/Users/carl/code/contactPassivity/.venv/bin/python -m kuka_table_sim.continuous_demo --out results/NEW_STAGE4B
```

Rendering and short independent branch commands are in `README.md`. Prior failed prefixes, the captured failed numerical QP, the B_H=0 boundary case and the earlier low-controller-budget pilot remain preserved. No new boundary sweep, hardware execution, main-branch change or push was performed.
