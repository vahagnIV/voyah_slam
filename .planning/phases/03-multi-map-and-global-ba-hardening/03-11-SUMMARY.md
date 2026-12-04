---
phase: 03-multi-map-and-global-ba-hardening
plan: 11
subsystem: testing
tags: [atlas, relocalization, integration-test, apps, corridor1, tsan]

requires:
  - phase: 03-multi-map-and-global-ba-hardening
    provides: "plans 03-07..03-10: kept maps and the old-map cap, RelocalizedInMap, the Mapper's reactivation, the multi-map Relocalize, the Tracker's request and handshake, the D-16 young-map entry rule"
provides:
  - "SlamTest.MonoRelocalizesIntoInactiveMap and SlamTest.StereoRelocalizesIntoInactiveMap: ROADMAP criterion 4 through a real threaded Slam, no loop closer (one RelocalizedInMap, one reactivation, map 2 kept inactive, tracking to the end in map 1)"
  - "RunSetup::second_blackout; ProtocolRecorder::reactivation_requests; RunCounts::reactivations / reactivation_requests; a lock-step wait for the Mapper's answer to a request"
  - "App flags --keep_lost_maps, --max_old_maps=N, --reloc_max_candidates=N and a repeatable --drop_frames (Options::drop_frames is a vector, Options::Drops); the apps print 'Map reactivations: N' and 'Reactivation requests: N'"
  - "tools/corridor1_runs.sh: 21st summary column reactivations"
  - "DESIGN subsection (scenario, measured position of the second blackout, flags, smoke), one decisions-log row, TODO update"
affects: [03-12, 03-13, 03-14, 03-15, apps, tools, tracker]

actuals:
  tokens: 11258
  tasks: 3
  commits: 4
plan_head_before: 9f995ffcea5905945cb40009dedb33ebe42c25c1
plan_head_after: e6feca223c02951c11542661119b58bd3797783f

tech-stack:
  added: []
  patterns:
    - "A Slam-level scenario is placed from measured outcomes: every second-blackout start tried is recorded in the test comment, because the position decides which map wins the relocalization"
    - "Lock step waits for the Mapper's answer to a RelocalizedInMap (the replica's active map becomes the target) before the next frame is fed"

key-files:
  created: []
  modified:
    - libs/slam/tests/integration/slam_test.cpp
    - examples/full_slam/full_slam_common.h
    - examples/full_slam/monocular_full_slam.cpp
    - examples/full_slam/binocular_full_slam.cpp
    - tools/corridor1_runs.sh
    - README.md
    - docs/DESIGN.md
    - docs/TODO.md

key-decisions:
  - "Mono second blackout is frames 300-307 (plan: try from 242): a short blackout that starts before about frame 276 ends in map 2, the active map, which has the higher-scoring recent Frames; this is the designed behaviour, so the position was chosen from measurements, not the code changed"
  - "Stereo second blackout is frames 242-249; every start tried (242-340) relocalizes straight into map 1"
  - "Bounds are 1.5x the largest of three runs: mono 1.5 x 0.1454 m, stereo 1.5 x 0.0148 m (three runs identical each)"

patterns-established:
  - "Apps apply an Atlas or relocalization option only when its flag is given; the library rejects a zero cap and the app reports it and exits 1"

requirements-completed: []

coverage:
  - id: D1
    description: "A real mono Slam without loop closing rejoins its inactive first map after a second blackout: one RelocalizedInMap (map 2 for map 1), one reactivation, map 2 kept inactive, first frame after the blackout in map 1 at stage Relocalization, tracking to the last frame in map 1"
    requirement: ATLAS-01
    verification:
      - kind: integration
        ref: "libs/slam/tests/integration/slam_test.cpp#SlamTest.MonoRelocalizesIntoInactiveMap (passes three times in a row, also under ThreadSanitizer)"
        status: pass
    human_judgment: false
  - id: D2
    description: "The same behaviour in a real stereo Slam"
    requirement: ATLAS-01
    verification:
      - kind: integration
        ref: "libs/slam/tests/integration/slam_test.cpp#SlamTest.StereoRelocalizesIntoInactiveMap (passes three times in a row, also under ThreadSanitizer)"
        status: pass
    human_judgment: false
  - id: D3
    description: "Existing blackout and kept-map tests are unchanged and pass: LostMapsDiscardedWithoutLoopClosing, LostMapsKeptWithKeepLostMapsOption, Mono/StereoRelocalizesAfterBlackout, the merge tests (check_all)"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "cmake --build cmake-build-debug/build/Debug --target check_all (973 tests, 0 failed, 1 skipped: VocabularyEquivalenceTest, needs the dbow2 reference)"
        status: pass
    human_judgment: false
  - id: D4
    description: "App flags --keep_lost_maps, --max_old_maps=N, --reloc_max_candidates=N and a repeatable --drop_frames; zero caps rejected with exit 1, non-numbers and signs a usage error; the two new output lines"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "binocular_full_slam --max_old_maps=0 / --reloc_max_candidates=0 exit 1 'Error: ... must be at least 1'; --max_old_maps=-1 / abc / empty exit 1 usage; both Debug apps print 'Map reactivations:' and 'Reactivation requests:' (logs/03-11-smoke40-*.log)"
        status: pass
    human_judgment: false
  - id: D5
    description: "tools/corridor1_runs.sh has 21 tab-separated columns ending in reactivations"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "bash -n tools/corridor1_runs.sh; atlas_smoke_stereo/summary.tsv row with exit 0 and 21 columns"
        status: pass
    human_judgment: false
  - id: D6
    description: "The new integration tests are race-free under ThreadSanitizer"
    requirement: ATLAS-01
    verification:
      - kind: other
        ref: "cmake-build-tsan voyah_integration_tests SlamTest.*RelocalizesIntoInactiveMap:SlamTest.LostMaps* (4 tests, 0 ThreadSanitizer warnings; logs/03-11-tsan-integration.log)"
        status: pass
    human_judgment: false
  - id: D7
    description: "On real corridor1 data a second blackout relocalizes into an old map (the app-level behaviour)"
    requirement: ATLAS-01
    verification: []
    human_judgment: true
    rationale: "The one smoke run (stereo, two blackouts) had a first map of only 8 Frames at the first loss, so it was discarded and no old map existed; the second blackout relocalized into the active map. A smoke, not a gate; the corridor1 gates are plan 03-14."

duration: 53 min
completed: 2026-12-02
status: complete
---

# Phase 3 Plan 11: Slam-level relocalization into an inactive map Summary

**A real threaded Slam, mono and stereo, without loop closing, now loses map 1 for good, grows map 2, and after a second short blackout relocalizes into map 1: one `RelocalizedInMap`, one reactivation, map 2 kept inactive, tracking to the last frame in map 1; the apps got `--keep_lost_maps`, `--max_old_maps`, `--reloc_max_candidates` and a repeatable `--drop_frames`.**

## Performance

- **Duration:** 53 min (about 20 of them the ThreadSanitizer runs, 2.6 min `check_all`, 1.4 min the corridor1 smoke, the rest second-blackout position sweeps of 8-15 s per run)
- **Started:** 2026-12-02T06:01:22Z
- **Completed:** 2026-12-02T06:54:23Z
- **Tasks:** 3
- **Files modified:** 8

## Accomplishments

- **ATLAS-01 end to end (ROADMAP criterion 4).** The merge scene with `keep_lost_maps` and no loop closer: maps created {1, 2}; `TrackingLost` (map 1 non-final, map 1 final, map 2 non-final); one request from map 2 for map 1; `Mapper::num_reactivations()` 1; no merge; the Mapper's active map 1 at the end with map 2 live and inactive; the first `FrameTracked` after the blackout in map 1 at stage `Relocalization`; every later frame in map 1 to the last.
- **The second blackout is placed from measurements, not from the plan's first guess.** The plan said to start where the camera re-enters map 1's area (frame 240 on) and to move later in steps of 5 if map 2 won. In mono every start from 226 to about 268 ends in map 2: the active map is searched first and ranks on group score, and map 1 holds only its two initial Frames (30 frames apart) for the first lap's first 30 frames, whose views score below map 2's own recent Frames (group score 1.9 against 3.2 at start 244; the candidate scores are in `logs/03-11-dbg2-244-18.log`). Map 2 is then the correct winner; after it the Mapper creates no Frame for 1 s, the camera outruns map 2 and 20-30 frames later a second loss relocalizes into map 1. From a start of 284 on, map 1 has dense Frames and wins directly. Stereo has metric Frames from its first one: every start tried (242-340) works.
- **Apps and run tool.** `--keep_lost_maps`, `--max_old_maps=N`, `--reloc_max_candidates=N`, repeated `--drop_frames`; zero caps reach the library's `std::invalid_argument` (the app reports it, exit 1), non-numbers and signs are a usage error; `Map reactivations: N` and `Reactivation requests: N` after `Stop()`; `tools/corridor1_runs.sh` gains the `reactivations` column (21 columns, the first twenty unchanged).
- **ThreadSanitizer clean** on both new tests and the two LostMaps tests (4 tests, 0 warnings); `check_all` 973 tests, 0 failed.

## Task Commits

1. **Task 1 (tracer): mono Slam rejoins its inactive first map** - `8445e6f` (test)
2. **Task 2: stereo scenario; apps' Atlas flags and repeated --drop_frames; run tool column** - `95a221c` (feat)
3. **Task 2 follow-up: correct the mono position text in the test comment** - `bc62bcc` (test)
4. **Task 3: DESIGN, TODO, smokes, TSan, check_all** - `e6feca2` (docs)

**Plan metadata:** the commit that carries this SUMMARY (docs: complete plan).

## The numbers the acceptance criteria ask for

- **Chosen second blackouts:** mono frames 300-307 (8 frames, 0.4 s of the 1 s window); stereo frames 242-249.
- **Recovery frames:** mono 309 (the request is published at frame 308, the first frame after the blackout, which carries no pose; frame 309 is `Relocalization` in map 1); stereo 251 (request at 250).
- **Centre errors (map 1, from the recovery on), three runs each:** mono 0.145445 / 0.145445 / 0.145445 m; stereo 0.014787 / 0.014787 / 0.014787 m. Bounds `1.5 * 0.1454` and `1.5 * 0.0148`.
- **Three passes in a row:** `--gtest_repeat=3` of both tests (`logs/03-11-task2-tests.log`), plus three single runs of each for the errors above; the mono test also three times together with `LostMaps*` and `*RelocalizesAfterBlackout`.
- **Test option lines (default relocalization map-size threshold kept):** the tests build their Tracker options with `MergeTrackerOptions()`, which is `options.relocalization.recently_lost_seconds = 1.0;` and nothing else, so `min_map_frames_to_relocalize` keeps its default of 10 (RESEARCH Pitfall 6). The Mapper side is `MergeMapperOptions()` plus `WithoutVerificationBars` and `atlas.keep_lost_maps = true`; no loop closer runs.

## App smokes

- **Phase 1 40-frame smoke, both Debug apps:** both exit 0 and print `tracker state:`, `Map reactivations: 0` and `Reactivation requests: 0`. Binocular: `tracker state: Tracking`, `map: 3 Frames, 777 points`. Monocular: `tracker state: WaitingForMap`, `map: 0 Frames` (mono does not initialize within 40 frames of corridor1; the plan's check only asks for the `tracker state:` line).
- **atlas_smoke_stereo** (Release, `tools/corridor1_runs.sh stereo atlas_smoke_stereo 1 --keep_lost_maps --max-frames=600 --drop_frames 200:330 --drop_frames 420:425`), one row: `atlas_smoke_stereo 1 0 81.09 157664 0.2041 199 262 1 0 0 0 0 0 0 0 0 0 n/a 122.5 0` (exit 0, 21 columns, wall 81.09 s, 157664 kB, ATE 0.2041 m on 199 of 262 poses, 1 map, `reactivations` 0). The first blackout (131 frames, over the 5 s window) came when map 1 held **8 Frames**, below `min_frames_to_keep` (10): "Map 1 set aside with 8 Frames: discarded". Map 2 started at about frame 331 and held 51 Frames at frame 600. The second blackout (6 frames) put the Tracker `RecentlyLost` in map 2 and it relocalized in map 2 (Frame 22, 113 inliers, one candidate). **Reactivation outcome: none** (requests 0, reactivations 0): no old map existed. A miss recorded, not fixed here, as the plan says; the outputs are in `~/data/voyahslam-runs/phase3/atlas_smoke_stereo/`.
- No suspend overlapped any run (`journalctl` for the window shows no entries).

## RED evidence and the one-off exploration

The behaviour under test was implemented by plans 03-07..03-10, so there is no failing-then-implement cycle for this plan; the RED is the test failing at the plan's first candidate position, and the sweeps that followed. Logs (scratchpad `logs/`):

- `03-11-explore-242.log`: the new mono test at start 242 fails: the first frame after the blackout is in map 2 (Relocalization), seven later frames in map 2, two non-final losses of map 2; request and reactivation come 19 frames later.
- `03-11-sweep1.log` (starts 226-258, 8 frames), `03-11-sweep2.log` (240 and 244, 10-18 frames), `03-11-sweep3.log` (256-268), `03-11-sweep-seeds.log` (seeds 2-5 at 244): map 2 wins every time.
- `03-11-sweep4.log` (276-296, 14/16/19 frames) and `03-11-sweep5.log` (288/300/312, 8/10/12 frames): map 1 wins from 284 on (at 276 and 280 only the longer blackouts).
- `03-11-sweep6-stereo.log`, `03-11-sweep7-stereo.log`: stereo works at 242, 246, 250, 254, 260, 280, 300, 320, 340.
- `03-11-dbg2-244-18.log`: the per-map candidate groups and scores from a temporary debug print in the relocalizer (reverted; not committed).
- Other: `03-11-tsan-integration.log`, `03-11-tsan-build.log`, `03-11-check_all.log`, `03-11-smoke-run.log`, `03-11-release-build.log`.

## Files Created/Modified

- `libs/slam/tests/integration/slam_test.cpp` - `RunSetup::second_blackout`, recorder and `RunCounts` fields, the lock-step wait for the Mapper's answer, `ExpectRelocalizesIntoInactiveMap` and the mono and stereo tests with their measured comments
- `examples/full_slam/full_slam_common.h` - `drop_frames` vector and `Options::Drops`, `ParseCount`, the three flags, usage text
- `examples/full_slam/monocular_full_slam.cpp`, `examples/full_slam/binocular_full_slam.cpp` - options applied only when given, the two output lines, one startup line per dropped range
- `tools/corridor1_runs.sh` - `reactivations` column
- `README.md` - the new flags and the repeatable `--drop_frames`
- `docs/DESIGN.md`, `docs/TODO.md` - scenario, positions measured, flags, smoke, decisions-log row, TODO

## Decisions Made

- The second-blackout position is a measured test parameter, recorded with every start tried in the test comment and in DESIGN. The code was not changed: relocalizing in the active map when it holds the best-scoring Frames is the designed behaviour (D-11).
- `ParseCount` accepts decimal digits only (no sign, no blank) so a negative number cannot wrap to a huge cap; a zero reaches the library, which rejects it.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug in the plan's scene] The plan's first candidate (start 242-246) does not relocalize into map 1 in mono**
- **Found during:** Task 1
- **Issue:** at 242-268 map 2 wins the relocalization, so the plan's truths (first frame after the blackout in map 1, one non-final loss of map 2) cannot hold there. The plan's own fallback ("later starts in steps of 5") found the working region; this is not "a defect of plans 03-09/03-10" (the plan's stop condition), because map 1 does win from a start of 284 on and the winner at earlier starts is the correct one.
- **Fix:** chose 300-307 from the sweeps; wrote the sweeps' outcomes into the test comment and DESIGN.
- **Files modified:** `libs/slam/tests/integration/slam_test.cpp`, `docs/DESIGN.md`
- **Verification:** three identical runs, `--gtest_repeat=3`, TSan
- **Committed in:** `8445e6f`, `bc62bcc` (comment correction), `e6feca2`

**2. [Rule 3 - Blocking] The lock step could feed the next frame before the Mapper answered a request**
- **Found during:** Task 1
- **Issue:** the Tracker waits for the answer to its `RelocalizedInMap` and makes no attempt meanwhile, so a frame fed before the answer reaches the Tracker gets no pose and the run depends on thread timing.
- **Fix:** after a request appears, the lock step waits until the recorder's Atlas replica shows the target as the active map (30 s limit; a refused request fails the test there).
- **Files modified:** `libs/slam/tests/integration/slam_test.cpp`
- **Committed in:** `8445e6f`

**3. [Rule 1 - Bug in my own work] A comment-only correction after Task 2**
- **Found during:** Task 3 (writing DESIGN)
- **Issue:** the test comment said every start from 276 works; the sweeps show 284 (276 and 280 only for the longer blackouts).
- **Fix:** corrected in a separate commit `bc62bcc`.

---

**Total deviations:** 3 auto-fixed (2 Rule 1, 1 Rule 3)
**Impact on plan:** none on scope. The mono second blackout is later than the plan's first guess, as the plan itself anticipated.

## Issues Encountered

- `SlamTest.MonoRelocalizesAfterBlackout` and the other blackout tests passed on every run in this plan (3 repeats, `check_all`); the timing flake recorded in 03-08 did not occur.
- The mono Phase 1 40-frame smoke ends in `WaitingForMap` (not a regression: mono needs more frames to initialize).

## User Setup Required

None - no external service configuration required.

## Known Stubs

None.

## Threat Flags

None. The new command-line values reach library options through `ParseCount` (digits only) and the library's own checks (T-03-27); the new tests ran under ThreadSanitizer with no warning (T-03-28).

## Next Phase Readiness

- Plan 03-12 and later can use the flags; plan 03-14's corridor1 gates need a first loss that leaves an old map of at least 10 Frames (the smoke discarded an 8-Frame map 1), so a later first blackout (for example `--drop_frames` after frame 400) is the likely setup there.
- `ATLAS-01` is not marked complete: later plans of this phase declare it too (`requirements.ready-ids` reported 0 of 1 ready).

---
*Phase: 03-multi-map-and-global-ba-hardening*
*Completed: 2026-12-02*

## Self-Check: PASSED

- Files: slam_test.cpp, full_slam_common.h, both apps, corridor1_runs.sh, README.md, DESIGN.md, TODO.md found on disk.
- Commits 8445e6f, 95a221c, bc62bcc, e6feca2 are ancestors of HEAD.
- `atlas_smoke_stereo/summary.tsv` has the row (exit 0, 21 columns).
