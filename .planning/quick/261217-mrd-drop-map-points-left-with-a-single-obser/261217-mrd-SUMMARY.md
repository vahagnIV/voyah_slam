---
phase: quick-261217-mrd
plan: 01
subsystem: mapping
tags: [map-quality, mapper, point-removal, corridor1]
status: complete
user_decision: "B: accept the mono corridor1 result as run-to-run noise (2026-12-17)"
requires: []
provides:
  - "Mapper::DropIfUnderObserved / kMinWeightedObservations / RemoveOutlierObservation"
  - "MapperTestAccess::RemoveOutlierObservation, MapperTestAccess::WeightedObservations"
affects: [libs/slam mapping, MapTransaction removed_points content]
tech-stack:
  added: []
  patterns: ["one point-removal rule shared by local-BA outliers, merge-weld outliers and Frame culling"]
key-files:
  created: []
  modified:
    - CMakeLists.txt
    - conanfile.py
    - README.md
    - CLAUDE.md
    - docs/DESIGN.md
    - docs/TODO.md
    - libs/slam/include/voyahslam/mapping/mapper.h
    - libs/slam/src/mapping/mapper_quality.cpp
    - libs/slam/src/mapping/mapper_merge.cpp
    - libs/slam/tests/test_access.h
    - libs/slam/tests/mapping/mapper_test.cpp
decisions:
  - "Point-removal rule: a point goes when fewer than 2 weighted observations remain (stereo-matched counts 2); DESIGN decisions log 2026-12-17"
  - "Package version 0.12.2 (patch, SOVERSION 0.12), includes the Android gRPC build fix merged from fix/android-grpc"
metrics:
  duration: "about 3.5 h active (16:35-19:32 Tasks 1-2, of which about 2 h 35 min corridor1 runs; Task 3 after the user decision)"
  completed: 2026-12-17
actuals:
  tokens: 14000
  tasks: 3
  commits: 4  # own commits (refactor, fix, chore, docs); git rev-list 81a9c0a..2dfea02 counts 6 incl. the coordinator's merge of fix/android-grpc (1059957, ac2a06f)
plan_head_before: 81a9c0a
plan_head_after: 2dfea02
---

# Quick 261217-mrd: Drop map points left with a single observation, release 0.12.2

One point-removal rule in the Mapper: after a local-BA outlier, a merge-weld outlier or a Frame cull, a point is removed iff `WeightedObservations(point) < 2` (a stereo-matched observation counts 2). It is implemented, tested and `check_all` passes. The corridor1 gate passed for stereo and missed rule (b) for mono by 1.5 mm. The executor stopped and reported. The user then decided **B: accept the mono result as within run-to-run noise** and asked to finish Task 3. Release 0.12.2 also ships the Android gRPC build fix, which the coordinator merged in from `fix/android-grpc` (1059957, merge ac2a06f).

## Commits

| Task | Commit | Message |
|------|--------|---------|
| 1 (step 1) | 3cd5b54 | refactor: one Mapper helper for local-BA and weld outlier removal |
| 1 (steps 2-3) | b58846a | fix: drop map points left with fewer than 2 weighted observations (one rule for BA and weld outliers and Frame culling) |
| (coordinator) | ac2a06f | Merge branch 'fix/android-grpc' (1059957, AtomicSharedPtr for libc++) |
| 3 | cd831d9 | chore: version 0.12.2 (single-observation point rule, Android gRPC build fix) |
| 3 | 2dfea02 | docs: 0.12.2 release notes, single-observation point rule |

## Task 1: the rule (done)

- `Mapper::kMinWeightedObservations = 2` and `Mapper::DropIfUnderObserved(point, out_event)` (mapper.h, defined in mapper_quality.cpp, instantiated in `INSTANTIATE_MAPPER_QUALITY`). It removes the point through `RemovePoint`, so the point is listed in `removed_points`.
- `Mapper::RemoveOutlierObservation(frame, point, out_event)` removes and lists the observation, then calls `DropIfUnderObserved`. `LocalBundleAdjust` and `WeldWindows` both call it. `WeldWindows` appends a surviving point to `out_changed`.
- `RemoveFrame` calls `DropIfUnderObserved` for each point of the culled Frame.
- No raw Frame-count removal (`NumObservations(point) == 0` / `< 2`) is left in `libs/slam/src/mapping/*.cpp`. The plan's grep checks pass.

### RED evidence (log: /tmp/claude-1000/s/619300842148/scratchpad/mrd-red.log)

Before the fix, the filter `MapperQualityTest.|MapperGraphTest.|MapperMergeTest.|MapperLoopTest.|MapperGlobalBa` ran 51 tests and 2 failed:

```
The following tests FAILED:
	701 - MapperQualityTest.OutlierRemovalDropsPointLeftWithOneObservation (Failed) unit
	734 - MapperGraphTest.CullingKeepsSingleStereoObservation (Failed) unit
```

- OutlierRemovalDropsPointLeftWithOneObservation: the point was not in `removed_points`, `Reference` still had a value, `NumObservations` was 1 (expected 0), the replica kept it alive, and the harness reported `WeightedObservations >= 2, actual: 1 vs 2`.
- CullingKeepsSingleStereoObservation: the tracked points were dead (`IsAlive` false, `NumObservations` 0, `WeightedObservations` 0, no reference).
- OutlierRemovalKeepsSingleStereoObservation (guard) passed before and after.
- Harness check on existing tests before the fix: none failed. A full `-L unit` run before the fix gave 1104 of 1106 passing, with only the two new RED tests failing. So no real path in the unit suite left a point under-observed in a way that `ExpectReplicaConsistent` sees.

### GREEN

- No existing test had to change its expectation.
- `ResolveObservationRecords` did not change: no `ExpectNoDeadIds` winner failure occurred.
- No path failed the harness invariant, so the audit found no missed site.
- `check`: 1106 of 1106 unit tests passed (with_grpc tree).
- `check_all`: 1156 tests (1106 unit, 49 integration, 1 vocabulary skipped as usual without ORBvoc in the test env), 100% passed, 150 s. Log: /tmp/claude-1000/s/619300842148/scratchpad/mrd-check-all.log. No integration failure and no re-run was needed.

## corridor1 before/after (`--loop_closing`, 3 runs per side, all exit 0)

Baseline: detached worktree `../voyah_slam-0.12.1-baseline` at master `805e1cd` (0.12.1), run with the worktree's own tool. After: `b58846a`. Every cmd.txt records the expected revision with a clean tracked-file status. Runs are in `$HOME/data/voyahslam-runs/0.12.2`. "Points removed after BA" is the Mapper's per-Frame count of transaction 2's `removed_points` (local-BA outliers plus Frame culling), summed over the run.

| mode | side | run | ATE (m) | matched/total | maps | loops | merges | gba runs | losses | final losses | final points | removed after BA |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| mono | base | 1 | 0.1063 | 918/5835 | 1 | 3 | 0 | 2 | 2 | 0 | 85501 | 3485 |
| mono | base | 2 | 0.0956 | 918/5836 | 1 | 2 | 0 | 2 | 2 | 0 | 84546 | 3484 |
| mono | base | 3 | 0.0824 | 917/5835 | 1 | 3 | 0 | 2 | 2 | 0 | 85192 | 3418 |
| mono | drop | 1 | 0.1078 | 917/5831 | 1 | 3 | 0 | 2 | 2 | 0 | 83398 | 3988 |
| mono | drop | 2 | 0.0904 | 917/5837 | 1 | 4 | 0 | 4 | 2 | 0 | 61692 | 2848 |
| mono | drop | 3 | 0.1227 | 917/5827 | 1 | 3 | 0 | 2 | 2 | 0 | 79447 | 3569 |
| stereo | base | 1 | 0.0729 | 1038/5951 | 1 | 3 | 0 | 3 | 2 | 0 | 95125 | 7048 |
| stereo | base | 2 | 0.1083 | 1038/5955 | 1 | 3 | 0 | 3 | 2 | 0 | 95008 | 7179 |
| stereo | base | 3 | 0.1018 | 1038/5957 | 1 | 4 | 0 | 4 | 2 | 0 | 95104 | 6895 |
| stereo | drop | 1 | 0.1094 | 1038/5950 | 1 | 4 | 0 | 4 | 2 | 0 | 95192 | 5180 |
| stereo | drop | 2 | 0.0723 | 1038/5950 | 1 | 2 | 0 | 2 | 2 | 0 | 94059 | 5273 |
| stereo | drop | 3 | 0.0891 | 1038/5951 | 1 | 4 | 0 | 4 | 2 | 0 | 94547 | 4921 |

Final Frames (from the app's last `map:` line): mono base 1442, 1428, 1430; mono drop 1399, 1137, 1364; stereo base 1566, 1550, 1562; stereo drop 1558, 1540, 1555.

### Verdict by the stated rule

- **Mono: REGRESSION by rule (b).** Baseline range is [0.0824, 0.1063]. The drop median is 0.1078 against a limit of 0.1063, so it is 1.5 mm over. Rule (c) passes: the worst drop run is 0.1227 against 0.1063 + 0.0239 = 0.1302. Losses (2), final losses (0) and maps (1) equal the baseline. Mean ATE: base 0.0948, drop 0.1070.
- **Stereo: no regression.** Baseline range is [0.0729, 0.1083]. The drop median is 0.0891, at most 0.1083. The worst drop run is 0.1094, at most 0.1437. Losses, final losses and maps are equal.

In plain words: Task 1's tests prove the rule. The runs check whether tracking got worse and how the map size changed.
- **Stereo:** tracking is no worse. Maps are the same size (about 94-95k points). Mapping removes about 27% fewer points (about 5.1k against 7.0k), because Frame culling now keeps points with one stereo-matched observation.
- **Mono:** tracking never got lost more often and every run stayed in one map. The ATE spread overlaps the baseline (drop run 2, 0.0904, beats two baseline runs). But the median is 1.5 mm above the worst baseline run, so the agreed rule calls it a regression.
- **Mono map size:** mono maps lost points as expected: 83.4k and 79.4k against about 85k. Drop run 2 ended much smaller (61.7k points, 1137 Frames). That run made 4 loops and 4 global BAs, against at most 3 and 2 in any baseline run. Whether that is noise or an effect of the rule is not known from three runs.

Context: the fresh baselines are in the same range as the 0.12.0 "dist" runs in `$HOME/data/voyahslam-runs/0.11.2`, which ran the same library code (mono 0.092-0.117, stereo 0.100-0.110 there; mono 0.082-0.106, stereo 0.073-0.108 now).

The plan says to stop on a regression: no tuning, no extra sets, no Task 3. The baseline worktree `../voyah_slam-0.12.1-baseline` is kept, because the plan removes it only on "no regression". The stereo sets were run after the mono verdict, because they are part of the prescribed twelve runs (not extra sets) and give the user the whole picture.

## Task 3: release 0.12.2 (after the user's decision B)

- **Version:** 0.12.2 in `CMakeLists.txt`, `conanfile.py` and the README's three package references. The historical "Since 0.12.1" README text is kept. SOVERSION stays 0.12.
- **Static conan gate:** `conan create . --build=missing -pr profiles/linux-gcc13` exited 0, named `voyahslam/0.12.2`, and test_package ran. Log: /tmp/claude-1000/s/619300842148/scratchpad/mrd-conan-static.log. Nothing was uploaded. The full package set is the coordinator's job.
- **DESIGN:**
  - The map-quality contract, Frame culling, local BA and the merge weld (section 7 merge steps) now name the shared rule.
  - The 2026-10-07 ruling-C row has "(implicit removal rule refined 2026-12-17, below)".
  - Two new rows dated 2026-12-17: the rule (with the site audit, the harness, the tests and the rejected alternatives), and "Package version 0.12.2". The package row has the full corridor1 numbers, mono "failed rule (b)" with drop run 2 noted as run on a busy machine, the user's acceptance, and the Android gRPC fix.
  - Section 10 has a status bullet and "Test suite (0.12.2)".
- **TODO:**
  - The single-observation sub-item is struck (done 2026-12-17).
  - The parked "<= 2" item now describes the < 2 rule and its corridor1 numbers.
  - The `RegistrationRacingProcessPending` item records today's failures.
- **Test counts (with_grpc Debug tree, measured after the rebuild with the merge):**
  - 1166 tests: 1116 `unit`, 49 `integration`, 1 `vocabulary`.
  - `voyah_grpc_tests` has 156 cases (+10 `AtomicSharedPtrTest`); `voyah_grpc_integration_tests` has 5.
  - Default tree, derived: 960 `unit` (1116 - 156) and 1005 total (1166 - 161).
  - CLAUDE.md updated. The plan's "U-146 / T-151" offsets are now 156 / 161 because of the merge.
- **Final `check_all` (with_grpc tree):**
  - First run: 1165 of 1166. `SessionFanOutTest.RegistrationRacingProcessPending` failed with "joined_at.size() > 1, actual 1 vs 1". It is the load-sensitive gRPC unit test already on record in docs/TODO.md, and this change does not touch its code. A `ctest -R` re-run alone right after also failed once.
  - Then it passed 40 of 40 runs alone, and the second full `check_all` passed **1166 of 1166** (100%, 1 vocabulary test skipped as always, 153 s). Log: /tmp/claude-1000/s/619300842148/scratchpad/mrd-check-all-final2.log.
- **Cleanup:** the baseline worktree `../voyah_slam-0.12.1-baseline` was removed. The run outputs are kept in `$HOME/data/voyahslam-runs/0.12.2`.

## Deviations from Plan

- After the mono verdict was a regression, the two prescribed stereo sets were still run before stopping, so the table is complete. Nothing beyond the prescribed twelve runs was run.
- The plan's `$LOGS` is /tmp/claude-1000/s/619300842148/scratchpad. Logs there: mrd-step1-check.log, mrd-red.log, mrd-red-all-unit.log, mrd-green-check.log, mrd-check-all.log, mrd-after-build.log, mrd-baseline-build.log, mrd-run-*.log.
- Otherwise, Task 1 was executed as written.

- Task 3 started after a stop for the user's decision on the mono verdict (B, accept). The coordinator merged `fix/android-grpc` before Task 3, so 0.12.2 ships both fixes, and the CLAUDE.md offsets became 156 / 161 instead of 146 / 151.
- The final `check_all` needed a second run because of the known flaky `SessionFanOutTest.RegistrationRacingProcessPending` (see Task 3).
- The coordinator noted that mono drop run 2 ran while a low-priority package build used 3 of 22 cores. This is recorded in DESIGN.

## Self-Check: PASSED

- 3cd5b54, b58846a, cd831d9 and 2dfea02 are on HEAD.
- The plan's Task 3 verify checks pass with the 156 / 161 offsets.
- No merge or push was done.
