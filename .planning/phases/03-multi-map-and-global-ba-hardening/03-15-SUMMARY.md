---
phase: 03-multi-map-and-global-ba-hardening
plan: 15
subsystem: release
tags: [release, version, soversion, conan, gpl, docs, threadsanitizer, voyah_jni]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "the defaults and the acceptance of plan 03-14, every API addition of plans 03-01..03-13"
provides:
  - "voyahslam 0.11.0 / SOVERSION 0.11: project(), conanfile.py, README.md; the first release under GPL-3.0-or-later"
  - "DESIGN decisions-log row 'Package version 0.11.0' (every API addition, behaviour change and default, TrackingLost 7 to 8, known limits stated plainly)"
  - "DESIGN Phase 3 and 'Test suite (Phase 3, 0.11.0)' entries; CLAUDE.md test counts (937 unit, 981 total) from ctest -N; docs/ROADMAP.md Phase 3 entry"
  - "conan packages voyahslam/0.11.0 for linux-gcc13 static and shared and android-arm64, each with LICENSE and THIRD_PARTY_NOTICES.md under licenses/"
  - "the message for the voyah_jni session (below)"
affects: [voyah_jni, merge-to-master]

actuals:
  tokens: 6200
  tasks: 3
  commits: 2
plan_head_before: e0dae1cdb6235336902fb10a0483727d89b5791b
plan_head_after: 3ffebd0bbe322250c7f270d154b91f50ce6edecf

tech-stack:
  added: []
  patterns:
    - "release gates run sequentially (check_all, TSan, app smokes, conan), each log kept under the scratchpad logs/ directory and cited"

key-files:
  created: []
  modified:
    - CMakeLists.txt
    - conanfile.py
    - README.md
    - CLAUDE.md
    - docs/DESIGN.md
    - docs/TODO.md
    - docs/ROADMAP.md

key-decisions:
  - "0.11.0 is the first release under GPL-3.0-or-later (user's licence commit e0dae1c); the licence text and notices are untouched"
  - "The load-sensitive SlamTest.StereoRelocalizesAfterBlackout is not retuned and not rewritten to lock-step by the executor: both change its bound, which is a decision (see Issues Encountered)"

requirements-completed: [GBA-01, ATLAS-01]

coverage:
  - id: D1
    description: "Version 0.11.0 in project(), conanfile.py and README.md; a static linux-gcc13 conan create runs test_package and prints 'voyahslam 0.11:'"
    requirement: "GBA-01"
    verification:
      - kind: other
        ref: "conan create . --build=missing -pr profiles/linux-gcc13 (03-15-conan-static.log)"
        status: pass
    human_judgment: false
  - id: D2
    description: "Shared linux and android-arm64 packages as voyahslam/0.11.0; shared libraries get soname .so.0.11; every package holds licenses/LICENSE and licenses/THIRD_PARTY_NOTICES.md identical to the repository's"
    requirement: "ATLAS-01"
    verification:
      - kind: other
        ref: "conan create -o shared=True; conan create -pr:h profiles/android-arm64 (03-15-conan-shared.log, 03-15-conan-android.log); cmp of the licences"
        status: pass
    human_judgment: false
  - id: D3
    description: "ThreadSanitizer: voyah_events_tests (85), voyah_slam_tests components (294) and voyah_integration_tests (40), death tests excluded, no 'WARNING: ThreadSanitizer'"
    requirement: "GBA-01"
    verification:
      - kind: other
        ref: "03-15-tsan-events.log, 03-15-tsan-slam.log, 03-15-tsan-integration.log"
        status: pass
    human_judgment: false
  - id: D4
    description: "App smokes: 40-frame Debug smoke of both apps, 300-frame Release stereo run with --loop_closing (exit 0, ATE 0.0218 m)"
    requirement: "GBA-01"
    verification:
      - kind: other
        ref: "03-15-smoke-*.log, 03-15-release-smoke.log, release_smoke_0.11/summary.tsv"
        status: pass
    human_judgment: false
  - id: D5
    description: "check_all: 981 tests, 980 pass; SlamTest.StereoRelocalizesAfterBlackout (a documented load-sensitive test) failed in every full run of this session"
    requirement: "GBA-01"
    verification:
      - kind: unit
        ref: "03-15-check_all.log, 03-15-check_all-run1-flake.log, 03-15-check_all-run2-flake.log, 03-15-ctest-direct.log"
        status: fail
    human_judgment: true
    rationale: "The test passes alone (16 of 16) and in ctest -L integration -j8, and passes under ThreadSanitizer; whether to widen its bound, rewrite it, or re-run the gate in a quiet machine state is the user's decision"
  - id: D6
    description: "Release documentation (DESIGN row, CLAUDE.md counts, ROADMAP, TODO, README) and the message for the voyah_jni session"
    requirement: "ATLAS-01"
    verification: []
    human_judgment: true
    rationale: "Documentation prose; the user reads it before the merge"

duration: "about 1 h 20 min active (7 h 54 min wall: the laptop lid was closed from 10:31 to 17:07 +04:00 during the Debug rebuild, a system suspend; no gate ran across it)"
completed: 2026-12-03
status: complete
---

# Phase 3 Plan 15: Release 0.11.0 Summary

**voyahslam 0.11.0 (SOVERSION 0.11, first release under GPL-3.0-or-later) is built and documented on `feat/phase3-gba-atlas`; ThreadSanitizer, both app smokes and the three conan packages pass, and `check_all` passes 980 of 981 tests: the documented load-sensitive `SlamTest.StereoRelocalizesAfterBlackout` failed in every full run of this session and needs a decision of yours. Nothing is merged or pushed.**

## Performance

- **Duration:** about 1 h 20 min active; 7 h 54 min wall (the laptop lid was closed 10:31:40-17:07:41 +04:00 and the system suspended during the Debug rebuild after Task 1, `journalctl`; no measured gate overlapped it)
- **Started:** 2026-12-03T06:29:07Z
- **Completed:** 2026-12-03T14:23Z
- **Tasks:** 3
- **Files modified:** 7

## Accomplishments

- Version 0.11.0 reaches the built package: `project(voyah_slam VERSION 0.11.0)`, `version = "0.11.0"`, the README references, `libvoyah_slam.so.0.11`. The static, shared and android packages are `voyahslam/0.11.0`; the two linux `test_package` runs print `voyahslam 0.11: unproject error 2.48e-14, pose error 8.21e-16, inliers 30` (the same numbers as 0.10).
- The packaged licences survive in all three packages (`licenses/LICENSE`, `licenses/THIRD_PARTY_NOTICES.md`, byte-identical to the repository's: `cmp`); the shared libraries carry the soname `.so.0.11` (`.so.0.11.0`).
- The release is documented: the DESIGN row, the Phase 3 and test-suite entries, CLAUDE.md's counts (937 unit, 981 total, from `ctest -N` after building every test target), the ROADMAP entry, TODO, README (the global BA budget, `--gba_time_budget`, the real defaults of `--max_old_maps` and `--reloc_max_candidates`).
- ThreadSanitizer is clean on every binary, and the app smokes match the 0.10.0 numbers.

## Release notes (0.11.0)

**Say plainly.**

1. **The stereo ATE bar (0.1336 m) was missed in 3 of the 5 acceptance runs** (the three M4 and the two `base3_stereo` runs: 0.1559, 0.1487 and 0.1581 m; 3 of 7 with the two merge-smoke runs). It was accepted by the user's decision (2026-12-03) as the run-to-run spread of stereo; no bar change; a TODO item ("Stereo accuracy: revisit if real use shows stereo accuracy issues") keeps the question open. It is not claimed as met.
2. **Loop-closing memory is not reduced.** With loop closing the peak is still about 2x (stereo) and 2.3x (mono) of runs without it (corridor1: 2.84-2.99 GB and 2.18-2.29 GB against 1.47-1.48 GB and 0.94-0.97 GB). There is no memory budget, by the user's decision (2026-11-24); the reductions R1-R3 are deferred to Phase 5. With the default `max_old_maps` 4, old maps of corridor1 size (about 1.45 GB mono, 1.73 GB stereo each) can take the live heap past that baseline; a session with tight memory sets the cap lower.
3. **Relocalization directly into an old map is shown by the synthetic `Slam` tests** (`SlamTest.{Mono,Stereo}RelocalizesIntoInactiveMap`), **not on corridor1**: 0 reactivations in 8 corridor1 runs. There the Tracker correctly stays in its active map (it holds the start-room entry), and with loop closing the maps merge.
4. The user's general rule (2026-12-03): no speculative measurement; open questions stay in `docs/TODO.md` until real use shows a problem.

**Licence.** 0.11.0 is the first release under **GPL-3.0-or-later** (the user's commit `e0dae1c`): `LICENSE` and `THIRD_PARTY_NOTICES.md` ship under `licenses/` in every package. A consumer that links the library is bound by the GPLv3.

**Changed defaults.** Global BA time budget 30 s (was unbounded); `RelocalizationOptions::max_candidates` 16; `AtlasOptions::max_old_maps` 4 (now also applied with loop closing, where inactive maps were unbounded); P3P stays the default PnP solver (MLPnP is opt-in); `keep_lost_maps` is opt-in (off). Loop closing is still off by default.

**Event ABI.** `EventType::RelocalizedInMap` is inserted before `TrackingLost`, so `TrackingLost` moves from 7 to 8 (counting from `MapTransaction` = 0): the SOVERSION moves to 0.11.

**Other behaviour.** A bounded global BA keeps its partial result (last finished iteration), the stop request cuts an LM iteration (`Slam::Stop()` 1.1-172.5 ms in 9 of 10 loop-closing corridor1 runs, 2.9 s in the tenth, against 6-8 s; measured, not promised); a lost Tracker searches inactive maps; at most 16 relocalization candidates; `SearchFromFrame` has ORB-SLAM3's scale-distance gate.

## Message for the voyah_jni session

- **Version 0.11.0, SOVERSION 0.11** (`voyahslam/0.11.0`): rebuild against it; a binary built against 0.10 cannot load the 0.11 library by soname. **Licence: GPL-3.0-or-later** from this release: a binary that links the library (the JNI `.so` that links the static libraries included) is bound by the GPLv3; the packages ship `licenses/LICENSE` and `licenses/THIRD_PARTY_NOTICES.md`.
- **New event type:** `EventType::RelocalizedInMap` (`events::RelocalizedInMap`: `map_id`, `target_map`, `frame`, `timestamp`, `num_inliers`), published by the Tracker, answered by the Mapper with an ordinary `MapTransaction`. It sits before `TrackingLost`; the marshaller's `default: break;` ignores it until it chooses to marshal it.
- **`TrackingLost`'s numeric value changed again:** 7 to 8 counting from `MapTransaction` = 0. Compare against the enumerator, never a stored number; a per-type table sized by `TrackingLost` grows by one.
- **New options and defaults:** `GlobalBaOptions::time_budget_s` 30 s (was unbounded; `+infinity` = unbounded); `AtlasOptions::keep_lost_maps` false, `AtlasOptions::max_old_maps` 4; `RelocalizationOptions::max_candidates` 16, `RelocalizationOptions::pnp_solver` `LambdaTwistP3P` (`Mlpnp` opt-in); the Tracker's `relocalization` options carry them. New read-only accessors: `Mapper::num_reactivations()`, `Tracker::num_reactivation_requests()`; `voyahslam::CurrentMemoryUsage()` in `voyah_common`.
- **New `std::invalid_argument` cases** (constructors): `GlobalBundleAdjuster` for a `time_budget_s` that is NaN, zero or negative; `Mapper` for `atlas.max_old_maps` 0; `Tracker` for `relocalization.max_candidates` 0.
- **Global BA results may now be partial:** a run that reaches the 30 s budget publishes its last finished iteration as a normal `GlobalBAFinished` (the poses may not have converged); `Slam::Stop()` returns faster (measured, not promised).
- **Loop closing is still off by default** (`LoopCloserOptions::enabled = false`); `keep_lost_maps` is off, so without loop closing a lost map is discarded as in 0.10.0. With loop closing on, the old-map cap 4 now applies.

## Gate results

Logs are in `/tmp/claude-1000/-home-vahagn-git-voyah-slam/df9e0f52-fc13-4c48-a82f-4066afbb5b98/scratchpad/logs/`.

| Gate | Result | Log |
|---|---|---|
| `ctest -N` after building every test target | `-L unit` Total Tests: 937; all Total Tests: 981 (`integration` 43, `vocabulary` 1) | (command output) |
| `check_all` (Debug) | **99% tests passed, 1 tests failed out of 981** in three runs (139, 138, 139 s), and in a direct `ctest -C Debug -j8 --timeout 300` (same failure); the failed test is `SlamTest.StereoRelocalizesAfterBlackout` every time, centre error 0.0575 / 0.0589 / 0.0580 / 0.0588 m against the bound 0.03255 | `03-15-check_all-run1-flake.log`, `03-15-check_all-run2-flake.log`, `03-15-check_all.log`, `03-15-ctest-direct.log` |
| `check_all` re-run by the orchestrator on a quiet machine (2026-12-03, at `4623d9d`) | **100% tests passed, 0 tests failed out of 981** (140.7 s); `SlamTest.StereoRelocalizesAfterBlackout` passed in 0.82 s. The gate is green; the 4 failures followed the 10:31-17:07 suspend | `orch-check_all.log` |
| the same test alone / `ctest -L integration -j8` | passes: 16 of 16 alone (0.8 s), 43 of 43 in the integration label at `-j8` (132 s) | (command output) |
| ThreadSanitizer `voyah_events_tests` (death tests excluded) | `[  PASSED  ] 85 tests.`, 0 warnings | `03-15-tsan-events.log` |
| ThreadSanitizer `voyah_slam_tests` (`Tracker*:Mapper*:Slam*:GlobalBundle*:GlobalBa*:LoopCloser*:MapFollower*:Relocaliz*`) | `[  PASSED  ] 294 tests.`, 0 warnings | `03-15-tsan-slam.log` |
| ThreadSanitizer `voyah_integration_tests` (all) | `[  PASSED  ] 40 tests.` (2 318 s), 0 warnings; this includes `StereoRelocalizesAfterBlackout`; whole TSan gate 13:26:48Z-14:18:40Z, 0 `WARNING: ThreadSanitizer` in all four logs | `03-15-tsan-integration.log`, `03-15-tsan-build.log` |
| Debug apps, corridor1 `--rate=0 --max-frames=40` | both exit 0, `tracker state:` present, no `terminate called`; binocular `tracker state: Tracking`, 3 Frames, 777 points (the 0.10 numbers); monocular `tracker state: WaitingForMap`, 0 Frames (as in Phase 1 and 2) | `03-15-smoke-monocular_full_slam.log`, `03-15-smoke-binocular_full_slam.log` |
| Release stereo, 300 frames, `--loop_closing` (`tools/corridor1_runs.sh stereo release_smoke_0.11 1`) | exit 0, ATE 0.0218 m (298 of 298 matched; 0.10: 0.0213 m), 1 map, 0 loops, 51.1 s, 128 652 kB (0.10: 55.9 s, 134 MB) | `03-15-release-smoke.log`; `~/data/voyahslam-runs/phase3/release_smoke_0.11/summary.tsv` |
| `conan create` linux-gcc13 static | success; `voyahslam 0.11: unproject error 2.48e-14, pose error 8.21e-16, inliers 30` | `03-15-conan-static.log` |
| `conan create` linux-gcc13 `-o shared=True` | success; the same `voyahslam 0.11:` line; `libvoyah_*.so.0.11.0`, soname `.0.11` | `03-15-conan-shared.log` |
| `conan create` android-arm64 | success (exit 0, test_package cross-built, not run) | `03-15-conan-android.log` |
| licences in the packages | `licenses/LICENSE` and `licenses/THIRD_PARTY_NOTICES.md` byte-identical to the repository's in the static, shared and android packages | (`cmp`) |
| branch / merge state | `git branch --show-current`: `feat/phase3-gba-atlas`; `git log origin/master..master` holds 4 unpushed commits, all `.planning` documents (the phase plans), no Phase 3 code | (command output) |

## Task Commits

1. **Task 1: Tracer, version 0.11.0 end to end** - `34c2e6b` (chore); the verify ran the whole chain (greps, static conan create, `voyahslam 0.11:` in the log); the tracer gate was the same `<verify>`, passed, expansion continued
2. **Task 2: Release documentation and the message for the voyah_jni side** - `3ffebd0` (docs)
3. **Task 3: Release gates** - no code commit (gates only; logs above)

**Plan metadata:** the docs(03-15) commit of this SUMMARY follows.

## Files Created/Modified

- `CMakeLists.txt`, `conanfile.py`, `README.md` - version 0.11.0 (`libvoyah_slam.so.0.11`)
- `README.md` - the global BA budget and the real defaults of `--max_old_maps` and `--reloc_max_candidates`; `--gba_time_budget`
- `docs/DESIGN.md` - the 'Package version 0.11.0' row, the Phase 3 and 'Test suite (Phase 3, 0.11.0)' entries, a stale 'Next' line
- `CLAUDE.md` - 937 unit tests, 981 total
- `docs/ROADMAP.md` - the Phase 3 entry
- `docs/TODO.md` - the load-sensitive test's update

## Decisions Made

- 0.11.0 is announced as the first release under GPL-3.0-or-later in the DESIGN row, the release notes and the voyah_jni message; the licence text and notices were not touched.
- The three user-decided limits (stereo ATE bar, memory, direct rejoin) are written plainly in the DESIGN row and here, not softened.
- The failing load-sensitive test is not made to pass by the executor: widening its bound or switching it to `lock_step` changes what it asserts.

## Deviations from Plan

### Auto-fixed Issues

**1. [Plan adaptation] `check_all` ran before the docs commit**
- **Found during:** Task 2 (the DESIGN entry needs the measured `check_all` time, CLAUDE.md the counts)
- **Fix:** built every test target and ran `check_all` (gate 1 of Task 3) before writing the docs; the docs commit followed, and the other gates ran after it. The docs commit changes no code, so every gate saw the same code.
- **Commits:** `3ffebd0`

**2. [Rule 2 - Stale documentation] README statements the release made wrong**
- **Found during:** Task 2
- **Issue:** the README said a global BA takes up to about 85 s, gave `max_candidates` 10 as the default, and described `--max_old_maps` as `--keep_lost_maps` only; there was no `--gba_time_budget` entry.
- **Fix:** corrected to the 30 s budget (with the measured 30.5-35.3 s), 16, the cap in both modes with its memory cost, and a `--gba_time_budget` bullet. README is in the plan's `files_modified`.
- **Files modified:** `README.md`
- **Commit:** `3ffebd0`

**3. [Rule 1 candidate, attempted and reverted] the load-sensitive test**
- **Found during:** Task 3 gate 1
- **Issue:** `SlamTest.StereoRelocalizesAfterBlackout` failed in every full `check_all`/`ctest -j8` run (4 of 4).
- **Attempt:** one try of the TODO's own remedy, `lock_step = true` for `ExpectRelocalizesAfterBlackout`. It is deterministic but gives other errors (mono 0.1506 m against the bound 0.13965, stereo 0.0448 m against 0.03255), so it needs re-derived bounds, a decision. Reverted (`git checkout`), nothing committed.
- **Resolution:** left to the user (below).

**Total deviations:** 1 plan adaptation, 1 stale-document fix, 1 attempted fix reverted.
**Impact on plan:** none on the release content; the check_all gate was red after the suspend and green on a quiet re-run (981 of 981).

## Issues Encountered

- **`check_all` is not green: `SlamTest.StereoRelocalizesAfterBlackout` fails in every full run.** It is documented as load-sensitive (TODO; DESIGN lists it among the known load-dependent flakes: about 1 run in 20 under 12 parallel copies, centre error 0.036-0.058 m). This session it failed in 4 of 4 full runs (0.0575-0.0589 m against 0.03255), although `check_all` at plan 03-14 (`ed19ac0`) passed 981 of 981 and the only changes since are a version bump and licence comments. It passes alone (16 of 16), in `ctest -L integration -j8` (43 of 43) and under ThreadSanitizer (40 of 40). The full runs happened right after the system resumed from a 6.6 h suspend (the run at 03-14 had AC on and no suspend), so a machine-state cause (CPU frequency, powersave governor) is possible but not shown. **Decision needed from you**, options: (a) widen the bound to cover the documented range (it is a test constant, a retune); (b) rewrite it with `lock_step` and re-derive both bounds (mono 0.1506 m, stereo 0.0448 m measured); (c) re-run `check_all` in a quiet state (after a reboot) and accept it if it is green; (d) accept the documented flake and merge. No change was made. The merge waits for your literal "merge and push" in any case.
- The laptop suspended during the Debug rebuild after Task 1 (lid closed 10:31-17:07); the build finished after the resume, and no measurement ran across it.

## Known Stubs

None.

## Threat Flags

None. The plan adds no endpoint, auth path or file access; only version strings and documents changed (T-03-34: SOVERSION 0.11 and the voyah_jni message; T-03-35: nothing merged or pushed).

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Phase 3 is complete on `feat/phase3-gba-atlas` (68 commits ahead of `master`); the next step is yours: decide the `check_all` flake above, then `merge and push` if you want 0.11.0 on `master`. The executor did not merge, push or tag.
- Open, stated honestly: stereo ATE above its bar in 3 of 5 runs (TODO "Stereo accuracy"); loop-closing memory not reduced (Phase 5); the rejoin of an old map not shown on corridor1 (TODO).

## Self-Check: PASSED

Created and modified files exist (`CMakeLists.txt`, `conanfile.py`, `README.md`, `CLAUDE.md`, `docs/DESIGN.md`, `docs/TODO.md`, `docs/ROADMAP.md`, the gate logs); the commits `34c2e6b` and `3ffebd0` are ancestors of HEAD. The self-check covers files and commits only: the `check_all` gate itself is recorded above as 980 of 981, not green.

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-03*
