---
phase: 03-multi-map-and-global-ba-hardening
plan: 13
subsystem: relocalization
tags: [mlpnp, p3p, pnp, relocalization, d-15, corridor1, study, blackout]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "MLPnP as a PnP option and the timed relocalization debug lines (03-12), the --drop_frames blackout flag (03-11)"
provides:
  - "--pnp_solver=p3p|mlpnp in both apps (sets RelocalizationOptions::pnp_solver only when given)"
  - "the D-15 comparison of MLPnP with Lambda Twist P3P on corridor1 blackouts (DESIGN 'MLPnP study (Phase 3, M6)')"
  - "the user's decision: P3P stays the default, MLPnP stays as an opt-in option; the TODO MLPnP item is closed"
affects: [03-14, 03-15]

actuals:
  tokens: 3600
  tasks: 3
  commits: 3
plan_head_before: 940fbba848b591ff30f81a9681d1d88fe70db8da
plan_head_after: a9a62c6a8c3a054198c766471ee3338bbad76eab

tech-stack:
  added: []
  patterns:
    - "an optional app flag that touches the library option only when given, so a run without it keeps the library's default"
    - "per-blackout extraction from the app logs by a script kept with the plan logs (loss episode, attempts, ms per attempt)"

key-files:
  created: []
  modified:
    - examples/full_slam/full_slam_common.h
    - examples/full_slam/monocular_full_slam.cpp
    - examples/full_slam/binocular_full_slam.cpp
    - README.md
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "[USER DECISION] 2026-12-02: keep P3P. Lambda Twist P3P stays the default; MLPnP stays in the library as an opt-in option (RelocalizationOptions::pnp_solver, the apps' --pnp_solver)"
  - "No plan for the unrecovered blackouts: it stays the TODO item 'Relocalization after a short blackout fails about half the time on corridor1'"

patterns-established:
  - "A study that may change nothing ends with a recorded no-change decision (DESIGN decisions log, TODO item closed)"

requirements-completed: [ATLAS-01]

coverage:
  - id: D1
    description: "--pnp_solver=p3p|mlpnp in both apps; either solver relocalizes and is timed on corridor1"
    requirement: ATLAS-01
    verification:
      - kind: integration
        ref: "tools/corridor1_runs.sh stereo pnp_smoke_p3p 1 --max-frames=700 --drop_frames 400:430 --pnp_solver=p3p (and pnp_smoke_mlpnp with mlpnp): exit 0, timed relocalization line in app.log"
        status: pass
    human_judgment: false
  - id: D2
    description: "Eight corridor1 runs (mono and stereo, P3P and MLPnP, 2 runs each, ten 1.5 s blackouts per run) and the DESIGN comparison with its conclusion"
    requirement: ATLAS-01
    verification:
      - kind: integration
        ref: "m6_{mono,stereo}_{p3p,mlpnp}: every summary.tsv has two rows of exit 0 (ATE numeric in 5 of 8 rows, see Deviations); per-blackout extraction in logs/03-13-m6-extract2.txt"
        status: pass
    human_judgment: false
  - id: D3
    description: "The user's decision on MLPnP (D-15) recorded in DESIGN and TODO"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "A decision, not a behaviour: the user's own words are quoted below; there is nothing a test can assert"

duration: 181 min wall from the plan start to this file (the eight runs took about 104 min of it, 20:38 to 22:22 local; the time the checkpoint waited for the user is included)
completed: 2026-12-02
status: complete
---

# Phase 03 Plan 13: MLPnP against P3P on corridor1 blackouts Summary

**On corridor1 MLPnP relocalizes no more often than Lambda Twist P3P (22 against 20 of 37 blackouts, inside the run-to-run spread) and costs about 3 ms (30 percent) more per failing RANSAC attempt, so the user kept P3P as the default and MLPnP as an opt-in option (`--pnp_solver=mlpnp`).**

## Performance

- **Duration:** about 181 min wall, including the wait at the decision checkpoint
- **Started:** 2026-12-02T16:30:42Z
- **Completed:** 2026-12-02T19:35Z
- **Tasks:** 3 (one tracer, one auto, one decision checkpoint)
- **Files modified:** 6 (no source file other than the two apps and their shared header; no library change)

## Accomplishments

- `Options::pnp_solver` (`std::optional<geometry::PnpSolver>`) parsed from `--pnp_solver=p3p|mlpnp` (anything else prints the usage), applied to `tracker_options.relocalization.pnp_solver` only when given; usage text in the shared header and the README.
- Tracer, stereo, 700 frames, blackout 400:430, one run per solver: both recover at the first real attempt after the 30 featureless attempts (those cost 0 ms), P3P into map 1 with 109 inliers in **8.58 ms**, MLPnP with 112 inliers in **9.22 ms**. The log lines are `relocalization: map 1 Frame 0, N inliers (1 candidates, 1 before the cap) in X ms` (the reference Frame is Frame 0 of map 1). Smoke logs: `logs/03-13-smoke-p3p.log`, `logs/03-13-smoke-mlpnp.log`.
- The M6 study: eight full corridor1 runs, one at a time, nothing else on the machine, in the order mono P3P, mono MLPnP, stereo P3P, stereo MLPnP (2026-12-02 20:38 to 22:22 local, AC power, lid open, no suspend overlapped any run). Labels `m6_{mono,stereo}_{p3p,mlpnp}` under `~/data/voyahslam-runs/phase3`, 2 runs each, ten blackouts of 30 frames (1.5 s) at frames 500, 1000, ..., 5000, no loop closing, no `--keep_lost_maps`, Release, code at `b05f539`.
- Measured result (full tables in DESIGN "MLPnP study (Phase 3, M6)"):
  - Blackouts recovered inside the 5 s window: **P3P 20 of 37, MLPnP 22 of 37** (mono 10 of 18 and 11 of 19; stereo 10 of 19 and 11 of 18). Blackouts that began while the Tracker was already `RecentlyLost` (1 or 2 per mode and solver, always frame 4500) are not counted. The same solver disagrees with itself on 7 of 36 blackouts between its two runs; P3P and MLPnP differ on 10 of 72. One more recovery per mode is inside that spread.
  - Why the solver does not decide: of 5653 failed attempts that had a candidate, only 15 to 24 percent had a candidate with at least 15 BoW matches (so the RANSAC ran), 1 to 2 percent produced a hypothesis, the best inlier count of any failed attempt was 49. The young map offers 1 or 2 candidate Frames (mean 1.6) and BoW finds no match among them.
  - Time per failing RANSAC attempt: mono 9.70 ms (P3P, 277 attempts) against 12.46 ms (MLPnP, 451); stereo 9.21 ms (237) against 12.44 ms (184). Attempts where the solver did not run cost the same with both (mono 8.62 and 8.67 ms, stereo 7.32 and 7.52 ms).
  - ATE, per map with `tools/ate.py --map`: first map (start room) mono P3P 0.0313 / 0.0319 m, MLPnP 0.0318 / 0.0315 m; stereo P3P 0.0345 / 0.0346 m, MLPnP 0.0348 / 0.0346 m. Map holding the end room: mono 0.0320 / 0.0320 m (P3P) and 0.0319 / 0.0318 m (MLPnP); stereo 0.0419 / 0.0443 m (P3P) and 0.0456 / 0.0443 m (MLPnP). No difference.
  - Just under half of all 1.5 s blackouts (17 of 37 with P3P, 15 of 37 with MLPnP) are not recovered with either solver, the first three (frames 500, 1000, 1500) nearly always.
- The user's decision recorded in DESIGN (decisions-log row and the study text) and the TODO MLPnP item closed.

## Decisions for plan 03-14

The user decided the D-15 checkpoint on 2026-12-02. The orchestrator recommended `keep-p3p`; the user's words, verbatim: **"Go with your recommendation"**.

- **No default change.** Lambda Twist P3P stays the default; MLPnP stays in the library as an opt-in option (`RelocalizationOptions::pnp_solver`, the apps' `--pnp_solver=mlpnp`). Nothing in Phase 3's code changes on account of the study.
- **Plan 03-14's acceptance runs use P3P** (do not pass `--pnp_solver`; the library default applies). The plan's text "applies the decision and closes the TODO item" is already done by this plan: the item is closed in `docs/TODO.md`, so 03-14 has nothing to apply.
- The user did not ask for a follow-up plan on the unrecovered blackouts. It stays as the TODO item "Relocalization after a short blackout fails about half the time on corridor1" (candidate for 03-14 or later; unmeasured with `--keep_lost_maps`). Do not add a plan for it.
- Reading the corridor1 summary rows: `maps` in `summary.tsv` is the number of maps alive at the end of the run, not the number created (a lost map is discarded). Maps created per run are in DESIGN (mono P3P 8 / 8, MLPnP 9 / 9; stereo P3P 6 / 8, MLPnP 7 / 8).

## Task Commits

1. **Task 1 (tracer): --pnp_solver in the apps and a timed smoke per solver** - `b05f539` (feat)
2. **Task 2: M6 runs and the DESIGN comparison** - `cbbd351` (docs)
3. **Task 3 (decision checkpoint, D-15): keep P3P recorded in DESIGN and TODO** - `a9a62c6` (docs)

**Plan metadata:** the docs commit that follows this file (SUMMARY), then the STATE/ROADMAP commit.

## Files Created/Modified

- `examples/full_slam/full_slam_common.h` - `Options::pnp_solver`, its parsing and the usage text
- `examples/full_slam/monocular_full_slam.cpp`, `examples/full_slam/binocular_full_slam.cpp` - apply the flag to `tracker_options.relocalization`
- `README.md` - the flag in the apps' options
- `docs/DESIGN.md` - "MLPnP study (Phase 3, M6)", the Apps paragraph, the two decisions-log rows (03-12 option, 03-13 user decision)
- `docs/TODO.md` - MLPnP item closed; the unrecovered-blackouts item added
- Outside the repo: run directories under `~/data/voyahslam-runs/phase3/{pnp_smoke_*,m6_*}`; logs and scripts in the session scratchpad `logs/` (`m6_runs.sh`, `m6_extract2.py`, `03-13-m6-extract2.txt`, `03-13-m6-ate-per-map.txt`)

## Decisions Made

- P3P stays the default, MLPnP an opt-in option (user decision, above). Removing MLPnP was the other defensible outcome; the option costs nothing unused and EuRoC (Phase 7) may show failures that reach the solver.
- Only real post-blackout attempts are counted (the first 29 attempts of a 30-frame blackout are on featureless frames and cost 0 ms); a blackout that starts while the Tracker is already `RecentlyLost` is "n/a", because it starts no loss of its own.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 3 - Blocking] The mono `summary.tsv` ATE column is `n/a` in 3 of 4 mono rows (numeric in one: m6_mono_p3p run 1, 0.0320 m)**
- **Found during:** Task 2
- **Issue:** `summary.tsv` scores the largest map only; after a blackout that was not recovered the largest map often holds no mocap pose (mocap exists at the start and end of corridor1 only). The task's automated check expects a numeric ATE in both rows of every label; mono has `n/a` rows (m6_mono_mlpnp both, m6_mono_p3p run 2) and the plan wording "ATE and maps per run" cannot come from the table.
- **Fix:** ATE per map via `tools/ate.py --map` on the first map and on the map holding the end room, recorded in DESIGN; the `summary.tsv` rows are quoted as they are, never edited. Every row has exit 0, so no run is partial.
- **Files modified:** `docs/DESIGN.md`
- **Verification:** `logs/03-13-m6-ate-per-map.txt`
- **Committed in:** `cbbd351`

**2. [Rule 1 - Counting rule] A blackout inside an earlier loss is not a sample**
- **Found during:** Task 2
- **Issue:** the plan counts 20 blackouts per mode and solver; 1 or 2 per cell (blackout 9, frame 4500) began while a natural loss after frame 4428 was still inside its 5 s window and started no loss of its own, so "recovered or not" is undefined for them.
- **Fix:** counted n/a and listed (DESIGN table: 18, 19, 19, 18 blackouts counted of 20); recoveries are quoted as "of 37" per solver, not "of 40".
- **Committed in:** `cbbd351`

**3. [Plan wording] New TODO item**
- The study found that about half of the 1.5 s blackouts are not recovered with either solver; a TODO item records it with its numbers (the plan only asked to close the MLPnP item). No plan is added (user's decision).

---

**Total deviations:** 2 auto-fixed (1 Rule 3, 1 Rule 1) and 1 wording note
**Impact on plan:** none on scope; the comparison is complete and the conclusion does not depend on the n/a blackouts.

## Issues Encountered

- With two runs per cell and runs that are threaded and not bit-reproducible, the study can show a large gain, not a small one; it shows none. The blackouts are not independent samples (an unrecovered blackout discards the map, so later blackouts meet a different map). Stated in DESIGN.
- No build or test run was needed in the continuation (documentation only); the only builds of this plan were the Debug and Release app builds of Task 1 (`logs/03-13-build-debug.log`, `logs/03-13-build-release.log`).

## Authentication Gates

None.

## Known Stubs

None. (`git diff 940fbba HEAD` over the C++ and README files adds a flag only; no placeholder text or empty data source.)

## Threat Flags

None (a command-line flag of two example apps; an unknown value prints the usage and exits).

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Plan 03-14 runs its acceptance on the default (P3P); the unrecovered-blackout finding is a measured baseline for its candidate-count re-derivation (`max_candidates`, currently 10: mean 1.6 candidates per attempt on corridor1 blackouts, so the cap never binds there).
- Open for later: the half-failed 1.5 s blackouts (TODO), whether `--keep_lost_maps` changes them (unmeasured).

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-02*

## Self-Check: PASSED

- Commits `b05f539`, `cbbd351`, `a9a62c6` are ancestors of HEAD; `git rev-list --count 940fbba..HEAD` = 3 at write time.
- The six modified files exist; `docs/DESIGN.md` contains "MLPnP study (Phase 3, M6)" and the "[USER DECISION] 2026-12-02" row; `docs/TODO.md` MLPnP item is `[x]`.
- The eight M6 run directories and the two smoke directories exist under `~/data/voyahslam-runs/phase3`.
