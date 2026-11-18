> Historical preliminary radii only. The user subsequently specified **exactly 200 mm diameter (100 mm radius)**. These diagnostics are not evidence for that target. Continuation: `docs/stage8_200mm_20261118/`.

# Stage 8 — verified recovery and enlarged wiping circle

In progress from accepted Stage 7 terminal source `0c38678d3ec6ef123cb07c87b8a21fac6267b068`.
Historical Stage 5/6/7 artifacts and the Stage 6 accepted continuous demo are retained.
The Stage 7 full scenario stopped in ordinary Yield at 28.213 s; its unissued
normal-approach proposal first violated the native 15 N cap at 29.411 s (35.324608 N).
It is a regression diagnostic, not an executed collision or completed recovery.

Authorized changes are a verified C2 recovery handoff/approach and an enlarged
circle, initially radius 20 -> 25 mm with period 6 -> 7.5 s at unchanged nominal
linear speed 20.943951 mm/s. Plant/table/contact law, constraints, zero floors,
Stage 7 QP applicability/activation, guard priority, and fixed piY remain effective.
Native dissipation credits remain zero. Evidence is finite deterministic offline
simulation; no uniform passivity/intersample/real-time or hardware certification.

Independent recovery and enlarged-lap gates precede the new uninterrupted run.
No candidate can be paid or applied until its complete route and joint terminal
continuation pass original-plant replay. Rejected proposals must leave live state,
queues, controller memory, timers and banks unchanged. Final results will state
any physical rejection and distinguish applied trajectories from predictions.

## Independent gates complete

- Exact-state paid recovery: `results/stage8_recovery_circle_20261118/recovery_exact_applied`.
  Native peak 10.142992 N (15 N cap), first-touch normal speed −1.998934 mm/s,
  actual Track handoff 32.574 s, 3.196975 mJ paid, no payment in contact,
  minimum available banks [1.842095938, .002303024939] J, closure 3.42e−14 J.
  Selected C2 pose capture .6 s, normal approach speed scale .4; connector/ramp
  remain 1.2 s. The first of three declared candidates passes; old legacy
  approach remains selectable and its 35.324608 N rejection is retained.
- Enlarged lap: `results/stage8_recovery_circle_20261118/lap_enlarged_1p25_complete_footprint`.
  All 16 checks pass. Actual XY spans 52.6101/51.7976 mm, path RMS 1.1775 mm,
  force RMS .0030504 N, force range 9.69756–10.30484 N, finite whole-tool
  table-edge margin 114.923 mm. Uncapped measured cycle debit .279952403 J,
  controller slope −.037326987 J/s, human balance exactly flat.
- Explicit batch adapter registration preserves the closed callback graph;
  40 actual native rows equal the certified prefix bitwise. Arbitrary new
  controller subclasses remain rejected before actuation.

The first enlarged full attempt was rejected at initialization for the missing
explicit adapter registration, before any demo step; its diagnostic directory
is preserved. The restarted uninterrupted run is
`results/stage8_recovery_circle_20261118/continuous_enlarged_1p25_attempt2`.
The 25 mm run finished its 45.031 s actual trajectory at 57.729 s in TerminalYield. All actual physical/ledger checks passed, but the desired strong H-guard sequence did not: a proposed joint Brake tail missed its stopped-entry check and the valid stored fallback was dispatched first. It is not a complete requested demo. The 22.5 mm diagnostic was interrupted and retained as a prefix when the user clarified the diameter.

See `recovery.md`, `circle.md`, and `independent_audit.md` for exact state,
transactional search, whole geometry, and reproducibility limitations.
