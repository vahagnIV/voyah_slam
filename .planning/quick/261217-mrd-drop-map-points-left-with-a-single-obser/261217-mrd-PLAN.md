---
phase: quick-261217-mrd
plan: 01
type: execute
wave: 1
depends_on: []
files_modified:
  - libs/slam/include/voyahslam/mapping/mapper.h
  - libs/slam/src/mapping/mapper_quality.cpp
  - libs/slam/src/mapping/mapper_merge.cpp
  - libs/slam/tests/test_access.h
  - libs/slam/tests/mapping/mapper_test.cpp
  - CMakeLists.txt
  - conanfile.py
  - README.md
  - CLAUDE.md
  - docs/DESIGN.md
  - docs/TODO.md
autonomous: true
requirements: [TODO-MAPQ-SINGLE-OBS]

estimate:
  tokens: 140000
  raw_tokens: 140000
  tasks: 3
  confidence: low

must_haves:
  truths:
    - "One point-removal rule in one place: after a local-BA outlier removal, a merge-weld outlier removal or a Frame cull, the Mapper removes a point iff WeightedObservations(point) < 2 (a stereo-matched observation counts 2, ORB-SLAM3 nObs); the stricter ORB-SLAM3 '<= 2' rule is NOT implemented"
    - "A mono point left with one observation by an outlier removal is removed, listed in removed_points, and dead on the Mapper and on every replica (MapperQualityTest.OutlierRemovalDropsPointLeftWithOneObservation, RED before the fix)"
    - "A point left with a single stereo-matched observation is kept, after an outlier removal (its reference moves to the remaining observation, distance sent) and after Frame culling (MapperGraphTest.CullingKeepsSingleStereoObservation, RED before the fix)"
    - "After every Mapper transaction in the Mapper tests, every alive point has WeightedObservations >= 2 and replicas stay consistent (ExpectReplicaConsistent, MapReplica::CheckConsistency in the capture harness)"
    - "corridor1 mono and stereo with loop closing show no ATE regression beyond run-to-run noise against fresh 0.12.1 baselines, with final map point counts reported, or the executor stopped and reported the numbers"
    - "Package version 0.12.2 (SOVERSION stays 0.12); check_all passes, SlamTest included; DESIGN decision and package rows, map-quality and contract text, TODO items and CLAUDE.md counts updated"
  artifacts:
    - path: "libs/slam/include/voyahslam/mapping/mapper.h"
      provides: "kMinWeightedObservations, DropIfUnderObserved, RemoveOutlierObservation declarations"
      contains: "DropIfUnderObserved"
    - path: "libs/slam/src/mapping/mapper_quality.cpp"
      provides: "the rule's definition; LocalBundleAdjust and RemoveFrame call it"
      contains: "RemoveOutlierObservation"
    - path: "libs/slam/src/mapping/mapper_merge.cpp"
      provides: "WeldWindows removes its outliers through RemoveOutlierObservation"
      contains: "RemoveOutlierObservation"
    - path: "libs/slam/tests/test_access.h"
      provides: "MapperTestAccess::RemoveOutlierObservation (publishes one transaction) and MapperTestAccess::WeightedObservations"
      contains: "WeightedObservations"
    - path: "libs/slam/tests/mapping/mapper_test.cpp"
      provides: "three new tests and the weighted-observation invariant in ExpectReplicaConsistent"
      contains: "CullingKeepsSingleStereoObservation"
  key_links:
    - from: "Mapper::LocalBundleAdjust and Mapper::WeldWindows outlier loops"
      to: "Mapper::RemoveOutlierObservation -> Mapper::DropIfUnderObserved"
      via: "both outlier loops call the one helper"
      pattern: "RemoveOutlierObservation\\("
    - from: "Mapper::RemoveFrame"
      to: "Mapper::DropIfUnderObserved"
      via: "each point of the culled Frame is judged by the shared rule"
      pattern: "DropIfUnderObserved\\("
    - from: "Mapper::DropIfUnderObserved"
      to: "MapTransaction::removed_points"
      via: "Mapper::RemovePoint lists every removed point (DESIGN contract, ruling C)"
      pattern: "removed_points.push_back"
---

<objective>
Drop map points left with a single observation, by one shared rule (docs/TODO.md "Map-quality
final-review follow-ups (2026-10-07)", sub-item "BA outlier removal keeps a point with 1
observation (removes only at 0); Frame culling removes below 2. Align"). Today local-BA outlier
removal (`libs/slam/src/mapping/mapper_quality.cpp`, `LocalBundleAdjust` ~line 461) and the merge
weld outlier removal (`libs/slam/src/mapping/mapper_merge.cpp`, `WeldWindows` ~line 426) remove a
point only when no observation is left, while `Mapper::RemoveFrame` (mapper_quality.cpp ~line
529) removes it when fewer than 2 Frames observe it, which also drops a stereo point observed by
one stereo-matched keyframe. After this plan all three sites remove a point iff
`WeightedObservations(point) < 2` (`libs/slam/src/mapping/mapper.cpp` ~line 575: a stereo-matched
observation counts 2, as ORB-SLAM3 nObs): a lone mono observation is dropped, a single
stereo-matched observation is kept. Every removed point is listed in `removed_points` (DESIGN
"Map Quality" contract, ruling C) and replicas stay consistent.

Out of scope (user decision): the stricter ORB-SLAM3 rule "remove at <= 2 weighted observations"
(separate parked TODO item "Drop points left with <= 2 observations (ORB-SLAM3 rule,
2026-12-16)"); this plan only updates that item's text.

Purpose: one consistent removal rule. A point that BA left with one mono observation is
unconstrained in depth and lingers in the Tracker's local map; a stereo point with one
stereo-matched observation is well constrained and should not be dropped by Frame culling.

Output: the shared rule in the Mapper, three new tests plus an invariant in the Mapper test
harness, corridor1 before/after numbers with point counts, release 0.12.2 (patch: behaviour
change, no ABI or layout change, SOVERSION stays 0.12).
</objective>

<execution_context>
@~/.claude/gsd-core/workflows/execute-plan.md
@~/.claude/gsd-core/templates/summary.md
</execution_context>

<context>
@.planning/STATE.md
@CLAUDE.md
@docs/TODO.md

Hard rules for every task (from CLAUDE.md, the user's memory and the orchestrator):
- NEVER run `systemd-inhibit` or any other sleep, suspend or idle blocker: not around the
  corridor1 runs (about 3 hours in total), not around `check_all` (about 150 s), not around
  `conan create`. If the machine sleeps, that is the user's business; do not prevent it.
- Stay on branch `fix/single-observation-points`: no branch switch, no merge, no push, no rebase.
  The baseline build in Task 2 uses a detached `git worktree`, which does not switch this checkout.
- Stage by explicit path only (never `git add -A`, `git add .` or `git add -u`). The untracked
  `.planning/config.json`, `.planning/debug/`, `.planning/state.json` and
  `.planning/milestone.lock` are never touched or staged. Every commit message ends with the line
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Mapper is the only map writer; replicas never compute map data; no locks.
- Google style: `PascalCase` types/functions, `snake_case` variables, `snake_case_` members,
  `out_` prefix for non-const reference parameters, `kPascalCase` constants.
- `LOGS` = the executor's scratchpad directory (build, test, run and conan logs go there, not into
  the repository).
- Real world first: no measurement beyond the runs Task 2 prescribes; open questions go to
  `docs/TODO.md`.
- `cmake-build-debug/build/Debug` is a with_grpc tree: 1103 `unit` / 1153 total tests at 0.12.1.
  The with_grpc-only tests are 146 `unit` + 5 `integration` (DESIGN section 10), so a default
  tree has 957 / 1002 at 0.12.1.

Site audit (the orchestrator asked to apply the rule or justify why not; planner decisions, made
executable by the harness invariant in Task 1):

| Site | Decision | Why |
|------|----------|-----|
| Local-BA outlier removal (`LocalBundleAdjust`) | apply | removes single observations |
| Merge weld outlier removal (`WeldWindows`) | apply | removes single observations |
| Frame culling (`RemoveFrame`, via `CullFrames`) | apply (weighted instead of a Frame count) | removes all of a Frame's observations |
| Fusion `Replace` (mapper_quality.cpp ~176-199; used by `FuseInto` in transaction 1, by the loop correction's and the merge's seam fusion `FuseLoopPoints`) | not needed | the loser is always removed whole (`RemovePoint`, listed in `removed_points` and `replaced_points`); the winner only gains observations (a loser observation is dropped only where that Frame already observes the winner), so no surviving point loses weight |
| Recent-point culling (`CullRecentPoints`) | not needed | removes whole points by the ORB-SLAM3 MapPointCulling rule; removes no single observation |
| Global-BA merge (`MergeGlobalBa`, mapper_global_ba.cpp) | not needed | moves poses and points only; the file removes no observation |
| Loop correction (`CorrectWindow`, `OptimizeGraph`, `FinishCorrection`, mapper_loop.cpp) | not needed | moves poses and points; its fusion is `Replace` (row above) |
| Merge apart from the weld (`AbsorbMap`, `MoveRestOfMap`) | not needed | moves points with all their observations |
| Point creation (mono initialization and triangulation: 2 observations; stereo initialization and close points: one stereo-matched observation, weight 2) and Tracker-reported observations | not needed | the rule holds from birth; the Tracker only adds observations |

<interfaces>
Current shapes (read the code for the full text):
- `Mapper::WeightedObservations(map::MapPointId) const -> size_t` (mapper.h ~616, mapper.cpp
  ~575): sums 2 per observation whose keyframe is binocular with `right_indices()(feature) >= 0`,
  else 1; asserts each observing keyframe exists (`FindKeyFrame`).
- `Mapper::RemovePoint(point, out_event)` (mapper.cpp ~801): removes the point with all its
  observations and pushes it to `out_event.removed_points`.
- `LocalBundleAdjust` (mapper_quality.cpp ~451-463): per outlier `(observer, point)`, skipped if
  the point is already dead: `covisibility.Remove`, push to `removed_observations`,
  `++last_local_ba_.num_outliers`, then today's rule (the point goes only when nothing is left).
  Every BA point is already in `out_changed`.
- `WeldWindows` (mapper_merge.cpp ~417-430): the same loop with its own `num_outliers`; a
  surviving point is appended to `out_changed`.
- `RemoveFrame` (mapper_quality.cpp ~520-535): removes the Frame's observations
  (`covisibility.RemoveFrame`) and its slot first, then per former point: removed when fewer than
  2 Frames observe it, else appended to `out_changed`. `FinishRefinement` moves a reference whose
  observation is gone and writes the changed points (with distances) to the updated set.
- Merge step 8 (mapper_merge.cpp ~199-211) skips dead points of `changed`; `FinishCorrection`
  writes only alive points; `ResolveObservationRecords` (mapper_quality.cpp ~266-295) pushes
  `{loser, Resolve(loser)}` for every fusion loser.
- `MapperTestAccess` (libs/slam/tests/test_access.h) is a friend of the Mapper; `CullFrame(mapper,
  frame)` drives `RemoveFrame` + `FinishRefinement` and publishes one transaction (the pattern for
  the new hook).
- Test fixtures (libs/slam/tests/mapping/mapper_test.cpp): `MapperQualityTest` (~1689) with
  `SetUpMonoMap()` (`first_`, `second_`: every initial point observed by exactly these two mono
  Frames); `MapperGraphTest` (~3255, fusion off) with `SetUpStereoMap()` (every point of a stereo
  initialization is stereo-matched) and `CreateStereoFrame(timestamp, pairs, reference)`;
  `PairsOf(frame)`; `ExpectReplicaConsistent()` (~924, 46 call sites incl. loop, global-BA and
  merge tests); `ExpectNoDeadIds` (every `replaced_points` winner alive once applied);
  `TakeCaptured()`; every captured transaction is applied to `atlas_` and checked with
  `CheckConsistency()`.

New shapes this plan introduces (names fixed):
- mapper.h, private, next to `RemovePoint`: `static constexpr size_t kMinWeightedObservations = 2;`
  `bool DropIfUnderObserved(map::MapPointId point, events::MapTransaction<TFeatureExtractor>& out_event);`
  (removes the point through `RemovePoint` iff `WeightedObservations(point) <
  kMinWeightedObservations`; returns true if removed) and
  `bool RemoveOutlierObservation(map::FrameId frame, map::MapPointId point, events::MapTransaction<TFeatureExtractor>& out_event);`
  (removes `frame`'s observation of `point`, lists it in `removed_observations`, then
  `DropIfUnderObserved`; returns true if the point is still alive).
- test_access.h: `MapperTestAccess::RemoveOutlierObservation(Mapper& out_mapper, map::FrameId
  frame, map::MapPointId point)` and `MapperTestAccess::WeightedObservations(const Mapper& mapper,
  map::MapPointId point) -> size_t`.
</interfaces>
</context>

<tasks>

<task type="tracer" tdd="true">
  <name>Task 1: One point-removal rule (weighted observations < 2) at BA outliers, weld outliers and Frame culling (tracer, end to end)</name>
  <files>libs/slam/include/voyahslam/mapping/mapper.h, libs/slam/src/mapping/mapper_quality.cpp, libs/slam/src/mapping/mapper_merge.cpp, libs/slam/tests/test_access.h, libs/slam/tests/mapping/mapper_test.cpp</files>
  <read_first>
    - docs/TODO.md lines 45-56 (the item) and 1293-1306 (the parked "<= 2" item: do not implement it)
    - docs/DESIGN.md lines 2735-2770 (MapTransaction apply order and contract) and 2817-2840 (Frame culling, Local BA)
    - libs/slam/src/mapping/mapper.cpp lines 574-588 (WeightedObservations) and 800-807 (RemovePoint)
    - libs/slam/src/mapping/mapper_quality.cpp lines 176-199 (Replace), 266-295 (ResolveObservationRecords), 440-465 (LocalBundleAdjust outliers), 519-535 (RemoveFrame), 572-598 (FinishRefinement), 609-636 (INSTANTIATE_MAPPER_QUALITY)
    - libs/slam/src/mapping/mapper_merge.cpp lines 405-433 (WeldWindows outliers) and 192-211 (merge step 8)
    - libs/slam/include/voyahslam/mapping/mapper.h lines 612-616, 674-676, 755-775, 930-940 (the declarations and comments to update)
    - libs/slam/tests/test_access.h lines 30-100 (CullFrame is the hook pattern) and 170-190
    - libs/slam/tests/mapping/mapper_test.cpp lines 875-960 (InitializeStereoMap, ExpectReplicaConsistent, ExpectNoDeadIds), 2368-2392 (RemovesBaOutliers), 3255-3320 (MapperGraphTest, SetUpStereoMap, CreateStereoFrame), 3390-3400 (stereo setup to reuse)
    - libs/slam/src/tracking/tracker.cpp lines 249-266 (the Tracker already drops a winner removed in the same transaction)
  </read_first>
  <behavior>
    - MapperQualityTest.OutlierRemovalDropsPointLeftWithOneObservation (new, mono, RED before the fix): SetUpMonoMap(); P = second_.observed_points[0]; ASSERT Covisibility NumObservations(P) == 2 and MapperTestAccess::WeightedObservations(mapper_, P) == 2. MapperTestAccess::RemoveOutlierObservation(mapper_, second_.frame_id, P); TakeCaptured() has exactly 1 transaction; it lists (second_, P) in removed_observations and P in removed_points; MapperTestAccess::Reference(mapper_, P) is nullopt, NumObservations(P) == 0, replica().IsAlive(P) is false; ExpectReplicaConsistent(). This is the helper both LocalBundleAdjust and WeldWindows call, so it covers BA and weld outlier removal.
    - MapperGraphTest.OutlierRemovalKeepsSingleStereoObservation (new, stereo; a guard, passes before and after): SetUpStereoMap(); pairs = PairsOf(first_) resized to half; A = CreateStereoFrame(1.0, pairs, first_.frame_id)[0].frame(); P = the first point of A's observed points that first_ also observes with WeightedObservations(P) == 4 (ASSERT one exists: stereo-matched in both Frames). Remove first_'s observation (P's reference) through the hook: P alive on both sides, NumObservations 1, WeightedObservations 2, Reference(P)->keyframe == A on the Mapper and the replica, P in the transaction's updated_ids (distance sent), P not in removed_points; ExpectReplicaConsistent().
    - MapperGraphTest.CullingKeepsSingleStereoObservation (new, stereo, RED before the fix): the same setup; tracked = A's observed points that first_ also observes (each NumObservations == 2, ASSERT non-empty); own = A's other observed points (its close points, observed by A only). MapperTestAccess::CullFrame(mapper_, A); TakeCaptured() has 1 transaction with removed_frames == {A}; every tracked point is alive on the Mapper and the replica with NumObservations 1, WeightedObservations 2, reference keyframe first_, and is not in removed_points; every own point is dead and listed in removed_points; ExpectReplicaConsistent().
    - ExpectReplicaConsistent (harness, all 46 call sites): for every alive point (after the existing `if (!expected) continue;`), EXPECT_GE(MapperTestAccess::WeightedObservations(mapper_, point), 2u) with the point id in the message. This makes the site audit executable on the real paths (local BA, fusion, loop, global BA, merge). Before the fix, record which existing tests (if any) fail this check: they are real-path evidence of the old gap.
    - MapperQualityTest.RemovesBaOutliers keeps passing unchanged (its outlier point keeps 2 observations).
  </behavior>
  <action>
Step 1, refactor with no behaviour change: declare `RemoveOutlierObservation` in mapper.h (signature in the interfaces block) and define it in mapper_quality.cpp next to `RemoveFrame`, with today's BA and weld rule (the point goes only when no observation is left), and add it to `INSTANTIATE_MAPPER_QUALITY` (mapper_merge.cpp links against that instantiation). Replace the inline outlier bodies in `LocalBundleAdjust` and `WeldWindows` with calls to it: both keep their dead-point skip and their outlier counters; `WeldWindows` appends the point to `out_changed` iff the helper returns true; `LocalBundleAdjust` ignores the return value (its points are already in `out_changed`). Add the two hooks to `MapperTestAccess` in test_access.h: `WeightedObservations` (returns the Mapper's private value) and `RemoveOutlierObservation`, which mirrors `CullFrame`: create a transaction, call the Mapper's helper, pass `{point}` to `FinishRefinement` iff the point survived (else an empty list), store `num_map_points_` as `CullFrame` does, then `Notify`. Build and run `check`: it must pass unchanged. Commit by explicit path (mapper.h, mapper_quality.cpp, mapper_merge.cpp, test_access.h) as `refactor: one Mapper helper for local-BA and weld outlier removal`.

Step 2, RED: add the three tests and the harness check from the behavior block to mapper_test.cpp. Build, run `ctest --test-dir cmake-build-debug/build/Debug -R 'MapperQualityTest\.|MapperGraphTest\.|MapperMergeTest\.|MapperLoopTest\.|MapperGlobalBa' --output-on-failure` and save the output to `$LOGS/mrd-red.log`. Expected: OutlierRemovalDropsPointLeftWithOneObservation and CullingKeepsSingleStereoObservation fail; OutlierRemovalKeepsSingleStereoObservation passes. Note in the SUMMARY which existing tests the harness check failed before the fix (real-path evidence), or that none did.

Step 3, GREEN (the user's rule; not the ORB-SLAM3 "<= 2" rule): add `kMinWeightedObservations` (value 2) and `DropIfUnderObserved` to mapper.h with a comment naming the rule: a point whose weighted observations (WeightedObservations: a stereo-matched observation counts 2, ORB-SLAM3 nObs) fall below 2 is removed through `RemovePoint`, so it is listed in `removed_points`; the one place every observation removal of BA outliers, weld outliers and Frame culling goes through; ORB-SLAM3 `EraseObservation` removes at 2 or fewer (TODO, parked). Define it in mapper_quality.cpp and instantiate it. `RemoveOutlierObservation` calls it instead of its own rule. `RemoveFrame` calls it per former point and appends the point to `out_changed` iff it returns false (`WeightedObservations` only meets the remaining observations' live keyframes, because the Frame's observations and slot are gone first). Update the comments of `LocalBundleAdjust`, `RemoveFrame` and `WeldWindows` in mapper.h to name the shared rule. Confirm by grep that no non-comment line in libs/slam/src/mapping/*.cpp tests a raw Frame count for removal any more (the verify command checks both old forms).

Consequences to handle while GREEN, without weakening any check:
- A merge transaction now drops more weld outliers, so a fusion winner can be removed in the same transaction. If `ExpectNoDeadIds` then fails on a `replaced_points` winner: in `ResolveObservationRecords` list a (loser, winner) pair only when the resolved winner is alive, with a comment why (the loser is in `removed_points` already, because `Replace` calls `RemovePoint`; the Tracker already treats a dead winner as removed, tracker.cpp ~263). Check that `AtlasReplica`'s use of `replaced_points` (atlas_replica.h ~115) then treats such a loser as removed, and name the failing test in the SUMMARY. If no test fails this way, change nothing there.
- An existing test that encodes an old rule (a point with one mono observation kept after a BA outlier, or a single stereo-matched point removed by culling): update its expectation to the new rule, and list each such test with the reason in the SUMMARY. Any other failure is a bug in the change: fix the code, never the test.
- If the harness invariant fails on some path, that path leaves a point under-observed: find it, route it through `DropIfUnderObserved`, and name it in the SUMMARY (it is a site the audit missed).

Then run `check`, and then `cmake --build cmake-build-debug/build/Debug --target check_all` (log `$LOGS/mrd-check-all.log`; about 150 s; no sleep blocker) because the synthetic SlamTest suite is part of it. If an integration test fails: a test listed in docs/TODO.md "Pre-existing flaky integration tests" may be re-run once alone (`ctest -R <name>`); a pass on re-run is noted in the SUMMARY. Any other integration failure (for example a `SlamTest.*GlobalBaRefinesLoop` bar): STOP, do not change a test bar or a tolerance, do not start Task 2, and report the test, the numbers and the failing assertion to the user. Commit by explicit path (mapper.h, mapper_quality.cpp, mapper_merge.cpp, test_access.h, mapper_test.cpp) as `fix: drop map points left with fewer than 2 weighted observations (one rule for BA and weld outliers and Frame culling)`.
  </action>
  <verify>
    <automated>set -o pipefail; cmake --build cmake-build-debug/build/Debug -j8 2>&1 | tail -3 && ctest --test-dir cmake-build-debug/build/Debug -R 'OutlierRemovalDropsPointLeftWithOneObservation|OutlierRemovalKeepsSingleStereoObservation|CullingKeepsSingleStereoObservation|MapperQualityTest\.RemovesBaOutliers' --output-on-failure 2>&1 | tail -5 && cmake --build cmake-build-debug/build/Debug --target check 2>&1 | tail -3 && test "$(grep -h -v '^\s*//' libs/slam/src/mapping/*.cpp | grep -c -E 'NumObservations\(point\) (== 0|< 2)')" -eq 0 && grep -q 'RemoveOutlierObservation(' libs/slam/src/mapping/mapper_merge.cpp && test "$(grep -c 'DropIfUnderObserved(' libs/slam/src/mapping/mapper_quality.cpp)" -ge 3 && grep -q 'WeightedObservations(mapper_' libs/slam/tests/mapping/mapper_test.cpp</automated>
  </verify>
  <done>The three new tests pass (two were RED first, log in `$LOGS/mrd-red.log`); `check` and `check_all` pass; local BA, the merge weld and Frame culling remove a point only through `DropIfUnderObserved` (weighted observations < 2); `ExpectReplicaConsistent` checks the invariant at every call site; two commits on `fix/single-observation-points` (refactor, fix).</done>
</task>

<task type="auto">
  <name>Task 2: corridor1 before/after runs (mono and stereo, loop closing) against fresh 0.12.1 baselines, with point counts</name>
  <files>(no repository file; run outputs under $HOME/data/voyahslam-runs/0.12.2; the numbers go into the SUMMARY and, in Task 3, into the DESIGN 0.12.2 row)</files>
  <precondition>`$HOME/Downloads/dataset-corridor1_1024_16/mav0/mocap0/data.csv` and `$HOME/data/vocabulary/ORBvoc.bin` exist (the defaults of tools/corridor1_runs.sh); Task 1's fix commit exists and its `check_all` passed. If the dataset or the vocabulary is missing, stop and report.</precondition>
  <read_first>
    - tools/corridor1_runs.sh lines 1-55 (usage, environment, output columns, the busy check: runs must not overlap and no build or test may run beside them)
    - .planning/quick/261214-dpk-refresh-pointreference-distance-with-the/261214-dpk-SUMMARY.md section "corridor1 before/after" (the precedent table and verdict)
  </read_first>
  <action>
Why fresh baselines and this configuration (planner decision, the 0.12.0 precedent): the user asked to compare against 0.12.1, and run-to-run spread depends on the machine state, so both sides run now on the same machine. `--loop_closing` exercises local BA, Frame culling, loop correction and global BA, as real use does; merges (the weld) do not occur on corridor1, the weld is covered by Task 1's tests. Three runs per side per mode give a spread. Nothing else is run (real world first). Context only: the 0.12.0 "dist" runs in `$HOME/data/voyahslam-runs/0.11.2` (revision 1490f69) ran the same library code as 0.12.1 (`git diff 1490f69 master` touches no file under libs/slam, libs/algs, libs/common or libs/events/include); mention in one sentence whether the fresh baselines look like them.

Builds, all before the first run (never build during the runs):
1. After-build: `git status --short --untracked-files=no` is clean, then `cmake --build build/build/Release -j8 --target monocular_full_slam binocular_full_slam 2>&1 | tail -3` on this checkout.
2. Baseline: `git worktree add --detach ../voyah_slam-0.12.1-baseline master` (this checkout stays on `fix/single-observation-points`; master is 0.12.1). In `../voyah_slam-0.12.1-baseline` run `conan install . --output-folder=build --build=missing -pr profiles/linux-gcc13 -o with_examples=True`, then `cmake --preset conan-release`, then `cmake --build build/build/Release -j8 --target monocular_full_slam binocular_full_slam`. Log to `$LOGS/mrd-baseline-build.log`.

Runs, strictly one at a time, each set started only after the previous one exited (run each set as a background command and wait for its exit notification; run nothing else meanwhile, no build, no test; NEVER run systemd-inhibit or any sleep blocker), all with `VOYAHSLAM_RUNS=$HOME/data/voyahslam-runs/0.12.2`:
- `../voyah_slam-0.12.1-baseline/tools/corridor1_runs.sh mono base_mono_lc 3 --loop_closing` (the worktree's own copy of the tool, so cmd.txt records master's revision and the default Release tree is the worktree's)
- `tools/corridor1_runs.sh mono drop_mono_lc 3 --loop_closing`
- `../voyah_slam-0.12.1-baseline/tools/corridor1_runs.sh stereo base_stereo_lc 3 --loop_closing`
- `tools/corridor1_runs.sh stereo drop_stereo_lc 3 --loop_closing`
Expected durations: about 9 min per mono run and 19-20 min per stereo run (about 3 hours in total).

Collect per run: exit, ATE RMSE (summary column 6), matched/total poses, maps, loops_corrected, merges, gba_runs; tracking losses from each `app.log`: `grep -c 'Tracking -> RecentlyLost'` (losses) and `grep -c -- '-> Lost '` (final losses); point counts: the final map's points from the app's last line `map: N Frames, P points`, and the sum of the Mapper's per-Frame `N points removed after BA` numbers (`grep -o '[0-9]* points removed after BA' app.log`, summed). Check that every base run's cmd.txt "git revision" is master's HEAD (805e1cd) and every drop run's is Task 1's fix commit.

Verdict per mode (baseline ATE range [min_b, max_b]): no regression iff (a) every run of both sides exited 0, (b) the median after-ATE is at most max_b, (c) every after-ATE is at most max_b + (max_b - min_b), (d) every after run's loss count is at most the largest baseline loss count, and final losses and maps do not exceed the baseline's. Point counts are reported, not judged. Write a table (mode, side, run, ATE, matched/total, maps, loops, merges, gba runs, losses, final losses, final points, points removed after BA) with the verdict into the SUMMARY, and say in plain words what the runs show: the rule itself is proven by Task 1's tests; the runs show whether tracking got worse and how the map's size changed (mono is expected to lose some points, stereo may keep more).

If the verdict is a regression: STOP. Do not tune, do not run extra sets on your own, do not start Task 3; report the table and the verdict to the user and wait. If no regression, remove the worktree (`git worktree remove --force ../voyah_slam-0.12.1-baseline`; keep the run outputs) and continue.
  </action>
  <verify>
    <automated>set -o pipefail; R=$HOME/data/voyahslam-runs/0.12.2; for l in base_mono_lc drop_mono_lc base_stereo_lc drop_stereo_lc; do test "$(tail -n +2 "$R/$l/summary.tsv" | wc -l)" -eq 3 || { echo "missing runs in $l"; exit 1; }; for d in "$R/$l"/run*; do grep -q '^map: .* points' "$d/app.log" || { echo "no final map line in $d"; exit 1; }; done; done; awk -F'\t' 'FNR > 1 && $3 != 0 { print FILENAME ": run " $2 " exit " $3; bad = 1 } END { exit bad }' "$R"/*/summary.tsv && cut -f1,2,3,6,7,8,9,10,12,16 "$R"/*/summary.tsv && grep -H '^map: ' "$R"/*/run*/app.log</automated>
  </verify>
  <done>Twelve runs exist (3 per side per mode), each exited 0 and printed its final map line; the table with losses and point counts and the verdict are in the SUMMARY; on "no regression" the worktree is removed, on a regression the executor stopped and reported.</done>
</task>

<task type="auto">
  <name>Task 3: Release 0.12.2 (version, docs, TODO, test counts) and full check_all</name>
  <files>CMakeLists.txt, conanfile.py, README.md, CLAUDE.md, docs/DESIGN.md, docs/TODO.md</files>
  <read_first>
    - `git show d432971 280a250 --stat` (how the 0.12.0 fix release was documented: version files, README references, DESIGN rows, test counts)
    - docs/DESIGN.md lines 2750-2760 (contract), 2817-2840 (Frame culling, Local BA), the merge weld text around 4064-4070, the decisions-log rows of 2026-10-07 "Every point the Mapper removes ... (ruling C)" (~5862), "Package version 0.12.0" (~6045) and "Package version 0.12.1" (~6059), the last row (~6065), section 10 entries ~6360-6380
    - docs/TODO.md lines 45-56 and 1293-1306
    - README.md lines 138-158 and 215-219
  </read_first>
  <action>
Version (orchestrator decision: own patch release 0.12.2, a behaviour change with no ABI or layout change, so SOVERSION stays 0.12 through `project()`): `CMakeLists.txt` line 2 `project(voyah_slam VERSION 0.12.2)`; `conanfile.py` `version = "0.12.2"`; README's three package references (lines ~140, ~156, ~217) become `voyahslam/0.12.2`. Historical mentions stay as they are ("Since 0.12.1 an optional library", the soname text `libvoyah_slam.so.0.12`, which does not change). No new README section (internal behaviour fix). Commit `CMakeLists.txt conanfile.py README.md` as `chore: version 0.12.2 (single-observation point rule)`, then run the static Linux package gate `conan create . --build=missing -pr profiles/linux-gcc13` into `$LOGS/mrd-conan-static.log` and confirm it exits 0 and names `voyahslam/0.12.2` (no sleep blocker).

DESIGN (CLAUDE.md: the decisions log plus the relevant sections, same change):
- Map Quality contract (~2755): the implicit removals are points left with fewer than 2 weighted observations (a stereo-matched observation counts 2) after a BA or weld outlier removal or a Frame cull, by one rule (`Mapper::DropIfUnderObserved`); every such point is still listed in `removed_points`.
- Frame culling (~2822): "removes points left with < 2" becomes: removes points left with fewer than 2 weighted observations (the shared rule; a point with one stereo-matched observation is kept).
- Local BA (~2838): "points left without observations are removed" becomes the shared rule.
- The merge weld text where it removes its outliers (around 4067): one sentence that it removes them by the same rule.
- Append "(implicit removal rule refined 2026-12-17, below)" to the decision text of the 2026-10-07 ruling-C row.
- Append a decisions-log row dated 2026-12-17: "One point-removal rule: a point goes when fewer than 2 weighted observations are left (local-BA and weld outliers, Frame culling)". Content: `kMinWeightedObservations`, `DropIfUnderObserved`, `RemoveOutlierObservation`; before: BA and weld removed only at 0 observations, Frame culling below 2 Frames (dropping a stereo point with one stereo-matched observation); the site audit from this plan's context in one sentence per "not needed" group (fusion Replace, recent-point culling, global-BA merge, loop correction, merge moves, point creation), and the harness invariant that checks it; tests (the three new test names and the `ExpectReplicaConsistent` check; any existing test whose expectation changed, from Task 1's SUMMARY notes; whether `ResolveObservationRecords` changed). Rationale: one rule, ORB-SLAM3's weighting (nObs). Alternatives rejected: the ORB-SLAM3 "<= 2" rule (parked TODO: a trial removed 15-20% of the synthetic points, needs its own corridor1 evaluation); counting Frames (drops well-constrained stereo points).
- Append a "Package version 0.12.2" row dated 2026-12-17 following the 0.12.1 row's structure: patch by the orchestrator's decision; behaviour change only (mono maps lose points that BA left with one observation; stereo maps keep points with one stereo-matched observation after Frame culling); no option, default, event type or layout change, soname `libvoyah_slam.so.0.12` unchanged, so voyah_jni keeps loading it; the Task 2 table in the 0.12.0 row's prose form (ATE, matched poses, maps, loops, global-BA runs, losses, final points, points removed after BA per run, both sides, both modes, run directory `$HOME/data/voyahslam-runs/0.12.2`, revisions) and the verdict in plain words; built on branch `fix/single-observation-points`, the merge waits for the user's "merge and push".
- Section 10: a status bullet for 0.12.2 (one point-removal rule, see the rows) and a "Test suite (0.12.2)" entry with the counts measured below (with_grpc tree measured; default tree derived by subtracting 146 `unit` and 151 total, as the existing entries do) and the new test names.

TODO (docs/TODO.md): strike the sub-item "BA outlier removal keeps a point with 1 observation ... Align (...)" in "Map-quality final-review follow-ups (2026-10-07)" in the file's inline form (`~~...~~ (done 2026-12-17, 0.12.2, branch fix/single-observation-points): ...`, one sentence on how: one rule, weighted observations < 2, at BA and weld outliers and Frame culling); leave the other sub-items open. Rewrite the first sentence of the parked item "Drop points left with <= 2 observations (ORB-SLAM3 rule, 2026-12-16)" to the current state: since 0.12.2 the Mapper removes a point when fewer than 2 weighted observations are left (a stereo-matched observation counts 2), after BA and weld outliers and Frame culling (`Mapper::DropIfUnderObserved`); the ORB-SLAM3 rule would also remove points with exactly 2 weighted observations. Keep its evidence and "Parked" text. If Task 1 or Task 2 found something deferred, add it as a new open item.

Counts and final gate: run `cmake --build cmake-build-debug/build/Debug --target check_all` (log `$LOGS/mrd-check-all-final.log`; no sleep blocker); it must pass. Count with `ctest --test-dir cmake-build-debug/build/Debug -N -L unit | tail -1` (U) and `ctest --test-dir cmake-build-debug/build/Debug -N | tail -1` (T). Update CLAUDE.md's two lines: "Fast loop (U-146 unit tests in a default tree, U in a with_grpc tree; ..." and "(T-151 tests in a default tree, T in a with_grpc tree; ...", and the DESIGN test-suite entry with the same numbers. Commit `docs/DESIGN.md docs/TODO.md CLAUDE.md` as `docs: 0.12.2 release notes, single-observation point rule`.
  </action>
  <verify>
    <automated>set -o pipefail; grep -n 'VERSION 0.12.2' CMakeLists.txt && grep -n 'version = "0.12.2"' conanfile.py && test "$(grep -c 'voyahslam/0.12.2' README.md)" -ge 3 && test -z "$(grep -n 'voyahslam/0.12.1' README.md)" && grep -n 'Package version 0.12.2' docs/DESIGN.md && grep -n 'DropIfUnderObserved' docs/DESIGN.md && grep -n '~~BA outlier removal keeps a point with 1 observation' docs/TODO.md && grep -A14 'Drop points left with <= 2 observations' docs/TODO.md | grep -q '0.12.2' && cmake --build cmake-build-debug/build/Debug --target check_all 2>&1 | tail -3 && U=$(ctest --test-dir cmake-build-debug/build/Debug -N -L unit | sed -n 's/^Total Tests: //p') && T=$(ctest --test-dir cmake-build-debug/build/Debug -N | sed -n 's/^Total Tests: //p') && grep -n "$((U-146)) unit tests in a default tree, $U in a with_grpc tree" CLAUDE.md && grep -n "($((T-151)) tests in a default tree, $T in a with_grpc tree" CLAUDE.md</automated>
  </verify>
  <done>Version 0.12.2 in CMakeLists.txt, conanfile.py and the README package references; static conan create green; DESIGN has the decision row, the 0.12.2 package row with the run table and point counts, the updated contract, Frame culling, Local BA and weld text, and the test-suite entry; the TODO sub-item struck and the parked "<= 2" item updated; CLAUDE.md counts match ctest; check_all passes; two more commits on `fix/single-observation-points`, nothing pushed or merged.</done>
</task>

</tasks>

<threat_model>
## Trust Boundaries

| Boundary | Description |
|----------|-------------|
| Mapper thread -> replica threads (events) | `MapTransaction` is the only channel; replicas (Tracker, LoopCloser, viewer, gRPC mirror) remove exactly what `removed_points` and `removed_observations` list |
| measurement -> release decision | corridor1 numbers decide "no regression"; wrong binaries would make the verdict meaningless |

## STRIDE Threat Register

| Threat ID | Category | Component | Severity | Disposition | Mitigation Plan |
|-----------|----------|-----------|----------|-------------|-----------------|
| T-mrd-01 | Tampering (integrity) | implicit point removals (a consumer without observation data keeps a ghost point if one is not listed) | medium | mitigate | Every removal goes through `DropIfUnderObserved` -> `RemovePoint`, which pushes to `removed_points`; the capture harness runs `CheckConsistency()` on every transaction and `ExpectReplicaConsistent` compares alive points and checks weighted observations >= 2 |
| T-mrd-02 | Tampering (integrity) | a fusion winner dropped by the weld in the same merge transaction | low | mitigate | `ExpectNoDeadIds` detects it; Task 1 then lists a replaced pair only with an alive winner (the loser is in `removed_points` already); the Tracker already treats a dead winner as removed |
| T-mrd-03 | Denial of service (accuracy) | fewer mono points could weaken tracking | medium | mitigate | Task 2 gates on corridor1 ATE, losses and maps against fresh 0.12.1 baselines and stops on a regression; point counts reported |
| T-mrd-04 | Repudiation (evidence) | Task 2 baseline vs after binaries | medium | mitigate | Baseline runs use the worktree's own tool so cmd.txt records master's revision (805e1cd); after runs record Task 1's fix commit; the executor checks both before the verdict |
| T-mrd-SC | Tampering | npm/pip/cargo installs | low | accept | No package installs in this plan (conan uses the existing cache and recipes) |
</threat_model>

<verification>
- Task 1: the new tests pass (two RED first); `check` and `check_all` pass (SlamTest included); no raw Frame-count removal left in libs/slam/src/mapping; BA, weld and culling go through `DropIfUnderObserved`.
- Task 2: twelve corridor1 runs, all exit 0, verdict "no regression" by the stated rule (or a stop-and-report), point counts in the table.
- Task 3: `check_all` passes; version 0.12.2 everywhere it is the current version; static conan create green; docs and counts updated.
- `git log --oneline master..HEAD` shows the four implementation commits (refactor, fix, chore, docs) on `fix/single-observation-points`; `git status --short` shows only the untracked `.planning` paths named in the context.
</verification>

<success_criteria>
- The user's symptom is fixed: a point left with one mono observation by a BA or weld outlier removal is dropped (it used to linger), and a point with one stereo-matched observation survives Frame culling (it used to be dropped), by one rule in one place, proven by RED-first tests and the harness invariant.
- Every removed point is listed in `removed_points`; replicas stay consistent.
- corridor1 mono and stereo with loop closing: no ATE regression beyond run-to-run noise against fresh 0.12.1 baselines; final point counts reported.
- Release 0.12.2 documented (DESIGN decision and package rows, map-quality sections, TODO, CLAUDE.md counts) and `check_all` green.
</success_criteria>

<output>
Create `.planning/quick/261217-mrd-drop-map-points-left-with-a-single-obser/261217-mrd-SUMMARY.md` when done: commits; the RED evidence (which new tests failed, which existing tests failed the harness check before the fix); any existing test whose expectation changed and why; whether `ResolveObservationRecords` changed; the Task 2 table with point counts and the verdict in plain words; the test counts; the conan gate result.
</output>
