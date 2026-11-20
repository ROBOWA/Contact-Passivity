Independent A reference review for C advisor three pushes
=======================================================

Verdict: A supplies useful short input definitions and a verified diagnostic HUMAN-guard example. Neither reviewed artifact establishes the complete advisor demonstration. diagnostic_01b is a one-input diagnostic with zero paid recovery and a failed post-Track contact-quality check. candidate_02 has successful weak behavior, meaningful medium QP correction with a brief table-contact loss, and only a partial strong interaction at the frozen review cutoff. Its final guard/recovery/video acceptance is unestablished. C can proceed independently with its own frozen source, inputs, native execution, and encoded video.

This review asserted cwd /Users/carl/code/contactPassivity/results/worktrees/track-compliance and branch track/compliance, initially and immediately before writing. The only written file is this report, with its parent directories. No simulator, replay, experiment, hardware process, test suite, installation, controller/policy edit, commit, publication, or session-message access was performed.

The authorized read-only A root is /Users/carl/code/contactPassivity/results/worktrees/track-failure/results/track-failure/outputs/stage13_advisor_continuous_20261120. Below, “A/” means that exact directory. Git reads were limited to pinned objects 09ce00a528a7f326b489e076f538d1dd352319ed and e435384d740395e9ca256a33872ae20e25ca9b33. Paths outside this A root that appear in A provenance were treated as recorded references; their live contents were not opened.

The evidence snapshot was captured at 2026-11-20 10:16:31 UTC. A was actively advancing during review: an earlier inventory had only two candidate input records; all three were present by the frozen snapshot below. This report fixes its claims to the hashed physical/tick prefix and its accompanying checkpoint instead of waiting for A.

| Artifact | Native evidence actually reviewed | Saved status and limitation |
| --- | --- | --- |
| diagnostic_01b | 60.879000000199675–72.97400000000236 s; 48,380 native rows; 12,095 control ticks | Stopped, not complete; summary.passed=false and AUDIT.passed=false; first_failure=null; one strong input only |
| candidate_02 | 23.180000000019668–31.79000000006078 s; 34,440 native rows; 8,610 control ticks | All saved ticks remain Track; no saved actual guard. Checkpoint is newer: 31.850000000061065 s, Track, bE=2.940029937190836 J, H=2.5635553571404105 mJ. That newer state is not a replacement for the physical prefix. |

Read evidence included A/PROTOCOL.md, ACTIVE.json, TESTS.json, both frozen run_scenario.py and scenario.json files, candidate SOURCE_COMMIT.json, both configs, inputs, checkpoints, attempts, initial archives, source manifests, native physical logs, native-aligned ticks, round receipts, funding/transfer records, the diagnostic summary/AUDIT, events.csv and guard_neighbors.csv. The candidate has no summary, engine_result, AUDIT, events.csv, or guard_neighbors.csv at the reviewed inventory. diagnostic_01b has no SOURCE_COMMIT.json. The first candidate events.json record was inspected; the large full events JSON files were not loaded. The diagnostic compact event CSV and both complete native-aligned tick prefixes provide the actual-mode/first-guard chronology without reading full event streams.

Both prefixes have exactly four native rows per control tick, matching times, and no native time gaps. Independently recomputed pH equals minus actual human_force dot actual human_velocity exactly in both logs. Maximum power/Jacobian identity errors were approximately 4.16e-17 W for the diagnostic and 1.39e-17 W for the candidate. Maximum interval ledger residuals were 4.67e-14 J and 2.67e-14 J, respectively. Every reviewed task_verified_execution flag is true; unexpected-contact counts are zero. These are checks on the archived data, not a rerun of A's native verifier.

The immutable execution identities are as follows.

| Item | diagnostic_01b | candidate_02 |
| --- | --- | --- |
| Launch HEAD recorded in scenario | 09ce00a528a7f326b489e076f538d1dd352319ed | 09ce00a528a7f326b489e076f538d1dd352319ed, with an explicit patch |
| Independently matched module source | All 156 frozen modules match 09ce00a | All 156 frozen modules and frozen wrapper match e435384d740395e9ca256a33872ae20e25ca9b33 |
| Recovery adapter version | recover_reference.py SHA256 9acf711796c5474155566d1efec80de53fc2a02ff5065021f9af39b2e7f8e01c | recover_reference.py SHA256 0dc5482d31cf671caded2a6e7d96ad597f8865d39ab8155bfa085471ece4b66a |
| Source admission | Recorded S4_D1 admission, time 60.879000000199675 s | Recorded original Stage11 admission, time 23.180000000019668 s |
| Initial accounts | Ec=2.72941831920431 J, bE=1.72941831920431 J, H=8 mJ | Ec=4 J, bE=3 J, H=8 mJ |
| Source vs effective initial archive | Byte-identical | Controller blob changes under the explicitly installed contact governor; all plant, energy, previous torque, base_qfrc, step/update counts and H NPY payloads remain byte-identical |

The diagnostic wrapper does not exist in the 09ce00a Git tree; its frozen bytes must therefore be identified by their hash below. The two module sets differ only in recover_reference.py. The candidate's SOURCE_COMMIT claim was independently checked against pinned Git blobs, rather than inferred from launch HEAD. The source_base_commit=302770c7e50da06715c8100db4f89c4b2f1a4649 in both run configs is inherited runner metadata, not the immutable executed-source identity.

A's pinned recovery change preserves the opt-in governor after recovery connector/force/normal blends, including its virtual clock and SEARCH handling. PROTOCOL.md identifies this integration defect. The changed source and A's recorded “14 focused / 230 regression passed” do not establish candidate recovery behavior before that behavior has actually executed; no A tests were rerun here.

Full SHA256 receipts follow. “Executed module manifest” is SHA256 of sorted lines consisting of relative module path, one space, its file SHA256, and LF, using the 156 entries in scenario.executed_sources_sha256. All remaining rows are hashes of exact file bytes; the realized input recipe is run/inputs.json.

| Evidence / recipe component | diagnostic_01b SHA256 | candidate_02 SHA256 |
| --- | --- | --- |
| Executed module manifest (156 files) | f286ba293d5b1585955b27eaaa932451dd6d42b57d0afc341a96669c00bec534 | e121f99a9e5fe439056ba0049385560efeec89c60a4af80a51b0ba02a40119ad |
| Frozen recipe: run_scenario.py | 17287dc82c4baa062498f4427b074a88197a53185d0e3dc22eb5b1e11c6ee335 | 29c6a8d9dbe0c037706672010a036efabd15c3191c8a62c77d5d1e832647b9ae |
| Launch recipe/provenance: scenario.json | de15784ac7d24f5b9e1f137708bb91cb9570fd06bd0972a63b86d6845090faf0 | 68e4a1af3b1854d86044350b1e3e2a302a14d447fbfb276408d3ad56ef01d371 |
| Effective run config | 42d7d136075be47763eeb932df16a5df9065db507bcf83e0d9648dc7a8a3d44b | 1c03bd0d80e197a61b70e88912a2eae7577572747da53ecd79bac6d8b7d0ceb8 |
| Copied source admission | 51136e6f4061bda596fbfc0978b5a2d91cb9a4649e43dde3411c10caf2f78258 | 226482c164a3ae92cebe3e4ef82985b6c803dd530afec0a89b1a83be27106a58 |
| Effective initial archive | 51136e6f4061bda596fbfc0978b5a2d91cb9a4649e43dde3411c10caf2f78258 | 28a9d792ed2edc302210c3587c61ccf7a2ed0cdf3d21b22b7d0faba323c47d2c |
| Frozen native model | e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f | e000a2f824c8ded27174cfe5015ecd4ba345367ccdf3c7a7d59d75d1ed987d3f |
| Realized input recipe | 71ca1827369ad647e1709544151983dbe00d5cc5f1db545dc3b8144fcf2cef80 | bdf41767760a559c2de14b5ce81d0e94f0f0769190db81d78ef0e2ebd2e86e64 |
| Physical log at review cutoff | 0f5ac243d6be11d049009da30d02e8c2274f1e489ced933da4f36d5fa3382b24 | a3cbc6f1fb256f2b2e279913ee592cf6d74974e926beeff56844ff1394f0a901 |
| Ticks at review cutoff | e2aa309cc1be8e40f223de3b93c18ec5f797077a7e75582e6e3de177f79d86d5 | cb840e4a9d44513f36046418cc2056efe2a51459022427135a18c12390c4c40c |
| Checkpoint at review cutoff | 27670f9e162676c589d7f6b46599296f96962770e292222e10cc5eee1f26c56e | ffd28f482efa83fe045d3782ba0d2e75b10439102efe09fb83f73212feecda8e |
| Attempts at review cutoff | b7e2f63c5f83f586fee78a50d5276ebc1f1b3fe691e24277873380a16b938545 | 025ab74eb7190f13bf924776b23533f7c14882def063bb941d3c45135feafd17 |
| Round/onset receipts | fd50bdaa4d5da4c0e6c0d3a4f8bd2bb440595e3ccd8f0da01b97ba251230d09a | 297e03185b0c39912d68efc02e74bb1667e36d55c482de5c8c95fb9dab76ab94 |

The candidate SOURCE_COMMIT.json SHA256 is f8c21ad880d6c8a10c03d4aaed02a65a3d4bc5e87de2a54915a325e5f2056b36. Its copied archived_inputs.json SHA256 is 882a2a30e5844066114a54aeb63e557814fa12bf4756f9e7f53da4f53598f464, but archived_first_two=false. Those old inputs are provenance, not the first two programs executed in candidate_02. The candidate admission_energy.initial_snapshot_sha256=3ba573fbbfb4dadbad19e6e16e9361420c30db07dbdb1b1183d4df4ad5b2f7db is an internal snapshot identity; it is distinct from the effective NPZ archive-byte hash in the table.

The actual input recipe is much simpler than several inherited config names suggest. The authoritative frozen wrapper selects these values; medium_K_N_m=200 and planar_K_N_m=120 in the generic config do not specify these executed pushes.

All pushes act at link4 local material point [0.0035663333701911916, 0.036660331846798816, 0.11215833317286493] m. The measured fixed tabletop geometry is geom 69, tabletop, body table, world position [0.65, 0, 0.13] m, identity world orientation, normal [0,0,1], and projector P=diag(1,1,0). Each stationary anchor is chosen opposite the actual projected point velocity at installation. With u=P v_onset / norm(P v_onset), anchor a=x_onset−offset*u. Force is the finite-window spring/damper law f=w(t)[kP(a−x)−dPv], and outgoing power is pH=−f·v. The quintic activity ramp is s³(10−15s+6s²), with symmetric release and exact zero force outside the window.

| Profile | k, d in the table plane | Anchor offset | Ramp / hold / release | candidate onset/end, absolute s | Relative onset from admission |
| --- | --- | --- | --- | --- | --- |
| Weak | 4 N/m, 0.5 Ns/m | 5 mm | 0.1 / 0.4 / 0.1 s | 24.68100000002683 / 25.28100000002683 | 1.501 s |
| Medium | 80 N/m, 3 Ns/m | 8 mm | 0.2 / 0.4 / 0.2 s | 27.681000000041156 / 28.481000000041153 | 4.501 s |
| Strong | 400 N/m, 0 Ns/m | 15 mm | 0.25 / 1.2 / 0.25 s | 31.181000000057868 / 32.88100000005787 | 8.001 s |

The candidate requests installation at relative 1.5/4.5/8 s and starts the finite physical window one 1 ms control period later. Its maximum_s is 22. The diagnostic uses only the strong profile, installed at relative 0.300 s, starting at 61.180000000201105 s and ending at 62.88000000020111 s, with maximum_s=12. It is not a continuous three-push source and must never supply footage to the final C movie.

Each recorded installation/onset passed the actual gate with H=8 mJ, capture/continuation verification, and sufficient absence of human contact. Candidate no-contact dwell at installation was 1.5, 2.399, and 2.699 s; the diagnostic's was 0.300 s. “No contact” in these receipts means the human interaction channel, not absence of tool/table contact.

| Realized program receipt | Recorded program SHA256 |
| --- | --- |
| diagnostic strong | 33c9b02eea8beb6267dfffd1f5f3953e7b10024dce9252891dc25e2fb250a29e |
| candidate weak | 24648de485bde650f95ab19a2e9203eedd101da8936c2ed35d3d7b1040f26f79 |
| candidate medium | 3d1de68a874c1fac3443b5a80058134c065eb54abb18f7adad998aaab25ddc90 |
| candidate strong | cc56d14495303d26aa890faf6e5a98dab8b97e9b67c478911b85371287263a75 |

These are recorded native program identities, separate from hashes of JSON containers. The diagnostic actual-onset snapshot receipt is af4942e6812269cf7242e71cb413c8c58fad44980c9e24e1f31485f6783bc620. Candidate actual-onset receipts, in order, are da7f19cc678e5da336132c5279c8221eb79c32f2ffce6615b476bbe80f27d9d6, c7d89015dac3a7357517a9e855cf70f4e16cc07e00f2f756777d04c761dde771, and ee60d0d84ed0b7038573b9a95421f7e3b3e5224d32e0fa706b03600bfeaab41d.

Actual work and intervention measurements, integrated only over the saved native intervals, are below. Wout integrates max(pH,0); Win integrates max(−pH,0); signed work is Wout−Win. QP counts use correction greater than the configured 0.01 Nm threshold, with qp_allowed and no pending-command flag; they do not count Brake/Delay as new QP solutions. Human force has exactly zero world-Z component throughout both reviewed logs.

| Actual window | Peak human force N | Wout mJ | Win mJ | H start → minimum/end mJ | Fresh QP correction ticks; peak Nm | Actual supervisory result |
| --- | ---: | ---: | ---: | --- | --- | --- |
| candidate weak, full 0.6 s | 0.029211 | 0.048712 | 0 | 8 → 7.951288 | 0; 0 | Track throughout |
| candidate medium, full 0.8 s | 1.083099 | 4.412710 | 0 | 8 → 3.587290 | 298; 0.473064 | Track throughout; first meaningful correction 27.978000000042577 s |
| candidate strong, only first 0.609 s saved | 6.682666 | 4.913265 | 0 | 8 → 3.086735 | 581; 0.557544 | Track throughout saved portion; first meaningful correction 31.209000000058005 s |
| diagnostic strong, full 1.7 s | 6.802747 | 6.850933 | 48.291010 | 8 → 1.149067, then 8 | 845; 0.578355 | HUMAN Track→Brake, then stopped Yield and Recover |

The weak profile meets the “no meaningful correction” behavior in A, although a 0.029 N physical force may be hard to see without a truthful overlay. The medium profile meets the QP-and-remain-Track subgoal in A. Its raw H threshold ranges from 1.15 to 1.521973 mJ, while H remains at least 3.587290 mJ. Weak raw H peaks at 1.198710 mJ, far below its remaining H. Neither weak nor medium has an actual guard. Candidate strong remains incomplete at the native cutoff; its raw H range in that portion is 1.15–1.514233 mJ. Its future crossing cannot be inferred from the diagnostic's different admission/phase.

The first actual diagnostic guard is HUMAN, not a queue/solver rejection, E guard, force guard, SEARCH transition, or zero-floor event. Its chronology is:

| Absolute time s | Actual observation and implication |
| --- | --- |
| 61.18000000020111 | A proposed 1000-step queue is shortened. Detail predicts a nonzero optimum at 61.208000000201245; the attempt says “replan at unchanged actual source.” This is a planning rejection, not a physical guard. |
| 61.208000000201245 | First actual correction over 0.01 Nm; 845 corrected Track ticks execute before the guard. |
| 62.04900000020526 | A 10-step proposal is stopped after four provisional accepted steps before the predicted raw guard. This attempt is not itself an actual mode transition. |
| 62.052000000205275 | Last Track neighbor: H=1.1945003409595338 mJ, raw threshold=1.1916772215265128 mJ, gap=+0.0028231194330211 mJ. |
| 62.05300000020528 | First actual Track→Brake supervisor transition: H=1.1898727267491196 mJ, raw=1.1916772215265128 mJ, gap=−0.0018044947773931 mJ. Physical scheduled phase remains Delay; no QP is allowed. |
| 62.054000000205285 | First physical certified Brake step, H=1.1852654807231655 mJ. This is one millisecond after the supervisor transition. |
| 63.254000000211015 | Brake→ordinary Yield, H=8 mJ, not latched. Maximum joint speed at entry is 2.7376422701585642e-6 rad/s; TCP speed 5.168579191359959e-7 m/s. |
| 63.35400000021149 | Yield→Recover after the actual 0.1 s quiet strict-Yield observation. H=8 mJ. Funding audit delta_J=0. |
| 68.85400000009979 | Measured Recover→Track handoff; subsequent regular Track executes through 72.97400000000236 s. |

At the actual guard, raw_H=eta_H+reserve_H=1.15+0.04167722152651279 mJ. The reserve packet is order 118, age 0.004000000000019099 s. E available is 1.721143908029089 J against raw_E=0.015098025262849077 J, leaving 1.70604588276624 J. Thus controller priority cannot explain this switch. The H floor is zero; the actual H minimum later reaches 1.149067442487072 mJ and remains positive. eta_H is not the account floor. Repeated guard flags in subsequent Brake ticks do not represent multiple Track→Brake transitions.

The diagnostic compact audit reports one actual human_guard_brake event (continuous-005027), 1,200 executed physical Brake ticks, no new QP in Brake, stopped/non-latched Yield entry, and strict actual Yield pH≤0. Its 100 ms Yield observation is quiet: the human force has ended already. It provides no active-backdrive demonstration.

Restoration in this diagnostic is legitimate incoming human work, not a paid H recovery. From the guard to Recover, the audit records Win=48.291009739974974 mJ, Wout=0.04080528426204755 mJ, H spill=41.440077182462076 mJ, and paid_Yield=0. H is already at its 8 mJ cap at Yield entry. summary.paid_J=0, transfers.json is empty, and funding_audits.json admits recovery with delta_J=0. The full-run signed human work is −41.440077182462114 mJ. Calling this “paid recovery” would be incorrect.

Candidate inter-push H restoration is different: 150 conservative paid Track transfers total 4.4614219755472755 mJ. All are mode Track, outside human contact, with continuation_verified=true; maximum jump-sum error is 4.45e-16 J. The weak refill begins at 25.581000000031132 s, after 0.3 s human-contact absence, and reaches full at 25.59100000003118 s. The medium refill finishes at 30.25100000005343 s, before the strong onset. These receipts establish actual paid Track refilling, not a post-Brake paid Yield→Recover episode. The transfers/track_refills file SHA256 is f4296f8c9f1283376e1fa741efa3d050ed2deb0a786b3fc9efba7ebc5fe565af.

Contact quality prevents treating either reference as a complete visual success. Actual Fn is reconstructed from 15−native_Fn_margin_N, with endpoint force checked separately. Both logs stay below 15 N: diagnostic peak 10.017906 N (endpoint 10.018311 N), candidate peak 10.007736 N (endpoint 10.008250 N). This satisfies an upper-force observation; there is no positive Track force floor, so an upper-band pass does not prove continuing wiping contact.

| Window | Actual Fn range N | Fraction contact_model_stable | Longest Fn≤1 N segment | Assessment |
| --- | --- | ---: | ---: | --- |
| candidate 1.501 s baseline | 9.998300–10.005101 | 100% | 0 | Normal visible-motion opportunity; integrated task-port speed gives about 31.466 mm motion |
| candidate weak | 9.987480–10.006740 | 100% | 0 | Clean weak example in this A prefix |
| candidate 2.4 s gap after weak | 9.987392–9.993126 | 100% | 0 | Clean inter-push wiping |
| candidate medium | 0–9.989433 | 68.875% | 0.173 s | Brief real table-contact loss; 0.249 s in internal SEARCH, despite remaining supervisory Track |
| candidate 2.7 s gap after medium | 2.279389–10.007736 | 88.630% | 0 | Recontact/resumption occurs; final contiguous stable-contact segment is 2.393 s |
| candidate strong, saved 0.609 s only | 0–9.986904 | 11.330% | 0.38325 s | Most of this prefix is internal SEARCH; no physical Brake yet |
| diagnostic strong | 0–9.987613 | 4% | 0.816 s | Guard evidence includes substantial contact disruption |
| diagnostic post-Track 68.854–72.974 s | 9.986931–9.997708 | 0% | 0 | Normal force has returned, but the recovery adapter leaves no stable-contact-model proof in this version |

The diagnostic has a 5.21675 s contiguous Fn≤1 N interval somewhere in the full brake/recovery trajectory. Its post-Track interval physically moves about 86.14 mm according to A/AUDIT.json, with near-10 N measured force, but AUDIT.checks.post_Track_contact=false and post_resume.all_stable_slide=false. The post-resume stable flag is false in every native row. The stale governor/model flag is consistent with the frozen adapter code and the defect described in PROTOCOL.md; it should not be misreported as absence of physical force throughout the post-Track interval. Conversely, restored normal force alone cannot satisfy the complete contact-quality claim. The candidate's new adapter has not reached recovery in the reviewed physical prefix.

The cheap reusable parts for C are the finite, measured-geometry input definition and the checks that distinguish physical outcomes.

1. Use the 1.5/4.5/8 s installation schedule and the three explicit k/d/offset/window tuples as candidate starting profiles. Select the table projector and link material-point anchor from C's own actual onset geometry. These A coefficients are not a C success certificate, especially with C's force-field compliance. Weak is already a good A low-correction reference; medium is an A QP reference with a disclosed contact-loss limitation; strong is an A guard-tuning reference.
2. Keep the input dependent only on measured geometry at installation and the declared finite physical spring/damper law thereafter. Refuse near-zero projected onset velocity instead of inventing an opposing direction. Recheck full H, human-contact dwell, capture and continuation on the actual onset one control period later. Preserve the realized anchor, program identity and installation/onset snapshot receipts.
3. Integrate actual signed pH and both its positive and negative parts at native rate. Plot H against its contemporaneous eta+reserve threshold and zero floor. A fixed stationary spring can first drain H and later inject enough work to refill it; signed net work alone hides the guard-causing outgoing segment. Never label that incoming work as a paid transfer.
4. Count fresh, physically executed correction ticks separately from queued commands, provisional planning results, Delay, physical Brake, and SEARCH. Show the first actual supervisor transition and the first physical Brake step as distinct times. Keep E and H threshold gaps together to identify the first actual guard and controller-priority ordering.
5. Require measured table/contact evidence during the intended wiping intervals: Fn, slip/contact validity, stable-model flag, reference progress, and actual tool motion. A Track label or Fn upper bound alone is insufficient. SEARCH is an internal reference/contact state and supplies no Brake evidence.
6. For recovery claims, match every H jump to measured incoming work, capped spill, or a conservative paid receipt. Track refills are not Yield recovery payments. Any eligible task-work credit must originate in already executed native samples; future backup credit remains zero, with source/route/queue receipts preserved.
7. Keep C's final encoded movie tied to its own continuous actual log and frozen source. Decode and review the encoded frames later, checking force arrows, port location, timing labels, table contact, actual guard/Brake order, stopped Yield, measured recovery/handoff, and post-handoff wiping. No A movie or diagnostic splice is a substitute for C evidence.

A's archived wrapper still references old templates/admissions outside the authorized advisor root. Their recorded provenance and copied admission were inspected, but those external live files were not accessed and the wrapper was not run. C should freeze its own complete resolved recipe under results/track-compliance/outputs/force_field_v1/advisor_three_pushes; the main agent owns that freeze/controller/pilot work.

The protected old C diagnostic source at results/track-compliance/outputs/force_field_v1/three_pushes_A09ce00a/execution_v2 was read only for a source-tree fingerprint. Its 159 Python source files (kuka_table_sim/*.py plus run_c_recipe.py) have aggregate SHA256 fe2cefc9600512fc758febcd87e19d707049f61aa73099e6f711f98b3fd6aea0, using sorted relative-path + space + file-SHA256 + LF. No old-C artifact was modified. Final independent encoded-video review remains a later task.
