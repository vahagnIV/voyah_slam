---
phase: 02-loop-closing-false-positive-rejection
plan: 13
subsystem: release
tags: [release, version-0.10.0, docs, release-gates, tsan, conan]

requires:
  - phase: 02-loop-closing-false-positive-rejection
    provides: "plans 02-03 to 02-12: drift gate, verify-before-publish, defaults, merge margins, corridor1 acceptance"
provides:
  - "voyahslam 0.10.0 (SOVERSION 0.10) on branch feat/phase2-loop-rejection: project(), recipe, README, DESIGN version row and test-suite entry"
  - "Release docs: ROADMAP step 6 first item done, TODO decisions of 2026-11-06, diagnosis 'Status (0.10.0)', README --loop_closing text"
  - "Release gates passed: check_all 910/910, ThreadSanitizer clean (events, slam components, integration), app smokes, three conan packages voyahslam/0.10.0"
affects: []

actuals:
  tokens: 4400
  tasks: 2
  commits: 1
plan_head_before: 14b188d27ac95b25e5cf5e7527e1bd0f03736c22
plan_head_after: 344f41843d8c91a4c5ac59df2750e14cd3b7be31

key-files:
  created: []
  modified:
    - CMakeLists.txt
    - conanfile.py
    - README.md
    - docs/DESIGN.md
    - docs/TODO.md
    - docs/ROADMAP.md
    - docs/loop-closing-diagnosis.md

key-decisions:
  - "Package version 0.10.0 (D-19, the reserved minor); the TrackingLost enumerator value shifts from 5 to 7"
  - "Loop closing stays off by default; the stereo start-room return not being detected is stated in DESIGN, README and ROADMAP, not hidden"

requirements-completed: [LOOP-01, LOOP-03, LOOP-04, MERGE-01]

status: complete
completed: 2026-11-06
duration: "about 20 min of documents; gates about 90 min wall (TSan integration 45 min)"
---

# Phase 2 Plan 13: Version 0.10.0, Docs and Release Gates Summary

**Phase 2 ships as voyahslam 0.10.0 on `feat/phase2-loop-rejection`: version, release docs and every gate green (check_all 910 of 910, ThreadSanitizer 0 warnings, app smokes, three conan packages); nothing merged or pushed, the branch waits for the user's literal "merge and push".**

## Task 1: version and docs (commit `344f418`)

- `project(voyah_slam VERSION 0.10.0)`, `version = "0.10.0"`, README (`voyahslam/0.10.0` x3, `libvoyah_slam.so.0.10`), DESIGN's packaging text (SOVERSION 0.10).
- DESIGN decisions log: **Package version 0.10.0** row listing every API addition and behaviour change (new event types, the shifted `TrackingLost`, option fields, `QueryStats`, drift types, rejection of loops and merges, the `BundleAdjust` fix), loop closing still off by default, and the stereo start-room limit stated plainly. DESIGN test-suite entry: 910 tests (869 unit, 40 integration, 1 vocabulary), 44 new unit tests, known load-dependent flakes.
- CLAUDE.md counts (869 / 910) already matched: `ctest -N -L unit` prints 869, `ctest -N` prints 910, measured after building every test target (CLAUDE.md was updated in `14b188d`, no change needed).
- ROADMAP step 6: first item marked done with the pointer to DESIGN's acceptance tables, loop closing opt-in. TODO: the thin merge-margin item ticked (user decision: bar stays 1.5x, target dropped; the one-seam item stays open) and the user's `check_all` decision noted on the slow-tests item; the deferred items (normal-gate removal, default flip, work-copy cost, one-seam merge, place recogniser) were already open items. Diagnosis: closing "Status (0.10.0)" paragraph.
- README's `--loop_closing` paragraph said look-alikes make corridor1 worse; it now states the 0.10.0 behaviour, the stereo start-room limit and the memory cost (an addition to the plan's README scope, documentation only).

## Task 2: release gates (logs in the executor scratchpad `.../scratchpad/logs/02-13-*.log`)

| Gate | Result |
|---|---|
| `check_all` (Debug, `-O2 -g`) | `100% tests passed, 0 tests failed out of 910`, 136.69 s; VocabularyEquivalence skipped (no ORBvoc), as before; no flaky test failed |
| TSan `voyah_events_tests` (death tests excluded) | 84 tests PASSED, 0 `WARNING: ThreadSanitizer` |
| TSan `voyah_slam_tests` (Tracker*:Mapper*:Slam*:GlobalBundle*:LoopCloser*:MapFollower*) | 236 tests PASSED (541 s), 0 warnings |
| TSan `voyah_integration_tests` (all, death tests excluded) | 37 tests PASSED (2678 s = 44.6 min), 0 warnings |
| Debug apps, corridor1 `--rate=0 --max-frames=40` | both exit 0, `tracker state:` present, no `terminate called`; binocular 39 FrameTracked, 3 Frames, 777 points (the 0.9.2 numbers), follower 0 of 5 applied after Stop(); monocular WaitingForMap, 0 Frames (same as Phase 1) |
| Release stereo, 300 frames, `--loop_closing --loop_csv` (`tools/corridor1_runs.sh`, label `release_smoke_0.10`) | exit 0, ATE 0.0213 m (298 of 298 matched), 1 map, 0 loops, 55.9 s, 134 MB |
| `conan create` linux-gcc13 static | success; `voyahslam 0.10: unproject error 2.48e-14, pose error 8.21e-16, inliers 30` |
| `conan create` linux-gcc13 `-o shared=True` | success; same `voyahslam 0.10:` line; `libvoyah_slam.so.0.10.0` with soname `.0.10` |
| `conan create` android-arm64 (`-pr:b default`) | success, `voyahslam/0.10.0` armv8 Android in the local cache |

`git branch --show-current` prints `feat/phase2-loop-rejection`. `master` is ahead of `origin/master` by ten `docs(...)` planning commits only (no change under `libs/`); no Phase 2 code was merged anywhere, nothing was pushed, tagged or uploaded.

## Message for the voyah_jni session

Library version 0.10.0 (SOVERSION 0.10; a binding built against 0.9 cannot load it by soname, rebuild against the new package).

1. **Event types.** `EventType::LoopRejected` and `EventType::LoopCandidates` are new and sit **before `TrackingLost`, so `TrackingLost`'s numeric value changes from 5 to 7** (`MapTransaction` 0 ... `GlobalBAFinished` 4, `LoopRejected` 5, `LoopCandidates` 6, `TrackingLost` 7). Use the enumerator, never a stored or hard-coded number. `event_marshal.cpp`'s `default: break;` ignores both new types until you choose to marshal them; no change is required for correct behaviour.
2. **New plain-data events and types:** `events::LoopRejected` (the Mapper dropped a loop correction or merge: kind, reason, query / match, the outlier share), `LoopKind { Loop, Merge }`, `LoopRejectionReason`, `events::LoopCandidates` (opt-in, per query), `LoopCandidateRecord`, `LoopCandidateSite`, `LoopGate`.
3. **New option fields (defaults):** `LoopCloserOptions::monocular_drift` / `binocular_drift` (translation 0.05 of the path, rotation 5 degrees, `|log scale|` 0.5 mono / 0.05 stereo), `publish_candidates` (false), `max_rejected_regions` (256); `LoopCorrectionOptions::max_outlier_share` (0.13, loops and merges), `min_verification_observations` (2000), `dry_run` (false), `max_recent_rejections` (64). `Mapper::num_corrections_rejected()` and two new `QueryStats` counts (`rejections_received`, `suppressed_candidates`).
4. **Behaviour.** With loop closing on, a loop correction or a merge may now be rejected and is announced with `LoopRejected` (the map is not changed); a map that shows no loop is unchanged from 0.9.2.
5. **Loop closing is still off by default** (`LoopCloserOptions::enabled = false`); switching it on costs about 2x peak memory in the corridor1 runs, and the stereo start-room return is not detected yet (place recogniser, in TODO).

## Deviations from Plan

**1. [Documentation addition] README `--loop_closing` paragraph rewritten.** The old text said look-alikes make corridor1 worse; keeping it would contradict the release. Docs only, no behaviour change.

**2. [Environment] TSan integration took 44.6 min, not the plan's 12 min** (the denser merge tests of plan 02-11 dominate: `MonoMergesMaps` / `StereoMergesMaps` under TSan). Result unaffected; the plan's time budget in future gates should say about 45 min.

**3. [Tooling] `$LOGS`** was the executor scratchpad, as the plan allows; the app smoke label is `release_smoke_0.10` under `~/data/voyahslam-runs/phase2/`.

No code, default or library behaviour changed. No auth gates; no flaky test failed in any gate, so none had to be re-run.

## Known Stubs

None.

## Threat Flags

None. T-02-28 mitigated by the minor bump and SOVERSION 0.10 (checked: shared library `libvoyah_slam.so.0.10`) and the version row naming the shifted value; T-02-29: nothing merged or pushed.

## Needs the user

The branch `feat/phase2-loop-rejection` is ready (version 0.10.0, all gates green). A merge into `master` and a push start only on the user's literal "merge and push".

## Self-Check: PASSED

- `344f418` is an ancestor of HEAD; CMakeLists.txt, conanfile.py and README carry 0.10.0; `docs/DESIGN.md` has the "Package version 0.10.0" row; `bool enabled = false` in `common_region.h` unchanged; all gate logs exist.
