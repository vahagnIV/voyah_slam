---
phase: quick-261214-dpk
plan: 01
type: execute
wave: 1
depends_on: []
files_modified:
  - libs/events/include/voyahslam/events/map_transaction.h
  - libs/common/include/voyahslam/map/point_reference.h
  - libs/slam/include/voyahslam/tracking/map_replica.h
  - libs/slam/include/voyahslam/mapping/mapper.h
  - libs/slam/src/mapping/mapper.cpp
  - libs/slam/src/mapping/mapper_quality.cpp
  - libs/slam/src/mapping/mapper_loop.cpp
  - libs/slam/src/mapping/mapper_global_ba.cpp
  - libs/slam/tests/tracking/map_replica_test.cpp
  - libs/slam/tests/mapping/mapper_test.cpp
  - libs/slam/tests/mapping/map_follower_test.cpp
  - libs/slam/tests/tracking/tracker_test.cpp
  - libs/slam/tests/tracking/local_map_test.cpp
  - libs/slam/tests/features/projection_matcher_test.cpp
  - libs/slam/tests/global_ba/global_ba_test.cpp
  - libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp
  - libs/slam/tests/loop_closing/loop_closer_test.cpp
  - libs/events/tests/events/event_system_test.cpp
  - CMakeLists.txt
  - conanfile.py
  - README.md
  - CLAUDE.md
  - docs/DESIGN.md
  - docs/ROADMAP.md
  - docs/TODO.md
autonomous: true
requirements: [D-18]

estimate:
  tokens: 150000
  raw_tokens: 150000
  tasks: 3
  confidence: low

must_haves:
  truths:
    - "After any Mapper step that moves a point or a keyframe (local BA, loop correction, global-BA merge, map merge), each such point's reference distance on the Mapper equals ||X - C_ref|| at the final position and reference pose (D-18, ORB-SLAM3 UpdateNormalAndDepth)"
    - "Every replica (Tracker, LoopCloser, any MapReplica) holds exactly the distance the Mapper sent (bit-equal), never one it computed itself; a pose-only transaction leaves a replica's distance unchanged"
    - "When a point's reference moves to another keyframe, the Mapper sends the distance to the new reference in the same transaction and the replica takes it"
    - "MapTransaction carries new_distances (with new points) and updated_distances (with updated points) as ColumnBuffer columns resized together with the normals, so Phase 3.2's codec can mirror them (D-18)"
    - "corridor1 mono and stereo runs with loop closing show no regression against fresh 0.11.1 baseline runs (ATE and tracking losses within the baseline spread, rule in Task 2), or the executor stopped and reported the numbers"
    - "Package version 0.12.0 everywhere 0.11.1 is the current version; check_all passes; TODO items checked off; DESIGN decisions log, ROADMAP and CLAUDE.md test counts updated"
  artifacts:
    - path: "libs/events/include/voyahslam/events/map_transaction.h"
      provides: "new_distances and updated_distances columns, resized in ResizeNewPoints / ResizeUpdatedPoints"
      contains: "updated_distances"
    - path: "libs/slam/src/mapping/mapper.cpp"
      provides: "Mapper::UpdateNormalAndDistance (normal + reference distance, one place) and new_distances in PublishNewMap"
      contains: "UpdateNormalAndDistance"
    - path: "libs/slam/include/voyahslam/tracking/map_replica.h"
      provides: "replica takes sent distances (distances_ per point), never computes one"
      contains: "distances_"
    - path: "libs/slam/tests/tracking/map_replica_test.cpp"
      provides: "MapReplicaTest.TakesSentReferenceDistance, reworked ReferenceReassignedOnFrameRemoval"
      contains: "TakesSentReferenceDistance"
    - path: "libs/slam/tests/mapping/mapper_test.cpp"
      provides: "exact distance equality and freshness in ExpectReplicaConsistent; RefinementRefreshesReferenceDistances; CorrectionRefreshesReferenceDistances"
      contains: "RefreshesReferenceDistances"
  key_links:
    - from: "Mapper::WriteUpdatedPoints / FinishTransaction / PublishNewMap"
      to: "MapTransaction::updated_distances / new_distances"
      via: "column i = Active().references[point]->distance"
      pattern: "updated_distances\\.col|new_distances\\.col"
    - from: "MapReplica::ApplyTransaction (steps 3 and 5)"
      to: "MapReplica::SetReference"
      via: "distances_[point] holds the last sent value; SetReference copies it instead of computing a norm"
      pattern: "distances_\\["
    - from: "UpdatePointStatistics, global-BA merge loop, FinishCorrection loop"
      to: "Mapper::UpdateNormalAndDistance"
      via: "every normal recompute site calls the one helper"
      pattern: "UpdateNormalAndDistance\\("
---

<objective>
Refresh `PointReference::distance` (||X - C_ref||, used for level prediction in the Tracker, the
fuse matcher and the LoopCloser) wherever the Mapper recomputes a point's normal and when a
point's reference moves to another keyframe, and send it in `MapTransaction` so every replica
takes the Mapper's value and never computes its own (D-18 of
`.planning/phases/03.2-grpc-event-observer/03.2-CONTEXT.md`; `docs/TODO.md` "Reference distance
is never refreshed"). Validate the behaviour change on corridor1 (mono and stereo, loop closing)
against fresh 0.11.1 baselines, then release it as 0.12.0.

Purpose: today the distance is set once in `MapReplica::SetReference` / `Mapper::SetReference`
and goes stale after local BA, loop correction, merges and global BA (ORB-SLAM3 recomputes it in
`MapPoint::UpdateNormalAndDepth()`). Phase 3.2 (gRPC observer) needs this before it executes: its
snapshot carries the distance and its remote Atlas equality is exact, distance included, so the
distance must be data the Mapper sends, not something each replica derives from history.

Output: two new `MapTransaction` columns, a Mapper helper `UpdateNormalAndDistance`, a replica
that takes sent distances, tests, corridor1 numbers before/after, release 0.12.0 docs.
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
- NEVER run `systemd-inhibit` or any other sleep, suspend or idle blocker, not around the
  corridor1 runs (about 3 hours in total), not around `check_all` (about 140 s), not around
  `conan create`. If the machine sleeps, that is the user's business; do not prevent it.
- Stay on branch `fix/reference-distance`: no branch switch, no merge, no push, no rebase. The
  baseline build in Task 2 uses a detached `git worktree`, which does not switch this checkout.
- Stage by explicit path only (never `git add -A`, `git add .` or `git add -u`);
  `.planning/config.json`, `.planning/debug/` and `.planning/state.json` stay untracked. Every
  commit message ends with the line `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Mapper is the only map writer; replicas never compute map data the Mapper owns. No locks.
- Google style: `PascalCase` types/functions, `snake_case` variables, `snake_case_` members,
  `out_` prefix for non-const reference parameters.
- `LOGS` = the executor's scratchpad directory (logs of builds, tests and conan go there, not
  into the repository).
- Real world first: no measurement studies beyond the runs Task 2 prescribes; open questions go
  to `docs/TODO.md`.

<interfaces>
Current shapes (read the headers for the full text):
- `libs/events/include/voyahslam/events/map_transaction.h`: `MapTransaction<TFE>` carries new
  points as `memory::ColumnBuffer<precision_t, 3> new_positions; new_normals;` plus
  `ColumnBuffer<TDescriptorScalar, kDescriptorSize> new_descriptors;` over the id range
  `[new_points_start_id, new_points_start_id + num_new_points())`, and updated points as
  `std::vector<map::MapPointId> updated_ids;` with `updated_positions`, `updated_normals`,
  `updated_descriptors` (column i belongs to `updated_ids[i]`). `ResizeNewPoints(count)` and
  `ResizeUpdatedPoints(count)` resize every column together. `precision_t` is `double`
  (`libs/common/include/voyahslam/defs.h`), so a `precision_t` column carries a `double`
  distance bit-exactly.
- `memory::ColumnBuffer<TScalar, Rows>` (`libs/common/include/voyahslam/memory/column_buffer.h`):
  grow-only storage, NOT zero-initialised; `col(i)` returns an Eigen column block, so a 1-row
  buffer's element is `col(i)(0)`.
- `map::PointReference{FrameId keyframe; Eigen::Index feature; int level; double distance;}`
  (`libs/common/include/voyahslam/map/point_reference.h`).
- Mapper: `SetReference(point, frame, feature)` (mapper.cpp ~789) computes the distance from the
  current pose and position; `UpdatePointStatistics(point)` (mapper.cpp ~957) recomputes normal
  and descriptor; inline normal recomputes in `MergeGlobalBa` (mapper_global_ba.cpp ~114-122)
  and `FinishCorrection` (mapper_loop.cpp ~575-594, also used by merges via mapper_merge.cpp);
  `WriteUpdatedPoints` (mapper_quality.cpp ~296); new-point columns in `FinishTransaction`
  (mapper_quality.cpp ~250-258) and `PublishNewMap` (mapper.cpp ~1052-1061);
  `FinishRefinement` (mapper_quality.cpp ~573) and the merge (mapper_merge.cpp ~199-211) move a
  reference whose observation was removed and put that point in the updated set.
- Replica: `MapReplica::ApplyTransaction` order: new map, Frames, parents, loop edges, (3) new
  points, (4) observations (first observation sets the reference via `SetReference`), (5)
  updated points (`UpdatePoints`), (6) poses, (7-10) removals, where a removed reference
  observation moves the reference (`OnObservationRemoved` -> `SetReference`, which today
  computes `(positions_[p] - centre).norm()` from the keyframe's current pose).

New shapes this plan introduces (names are fixed: Phase 3.2 plans expect them):
- `memory::ColumnBuffer<precision_t, 1> new_distances;` declared directly after `new_normals`;
  `memory::ColumnBuffer<precision_t, 1> updated_distances;` directly after `updated_normals`;
  both resized in `ResizeNewPoints` / `ResizeUpdatedPoints`.
- Mapper (private, defined in mapper.cpp next to `UpdatePointStatistics`):
  `void UpdateNormalAndDistance(map::MapPointId point);`
- MapReplica (private member): `std::vector<precision_t> distances_;` the last distance the
  Mapper sent per point id.
</interfaces>
</context>

<tasks>

<task type="tracer" tdd="true">
  <name>Task 1: Mapper refreshes and sends the reference distance; replicas take it (tracer, end to end)</name>
  <files>libs/events/include/voyahslam/events/map_transaction.h, libs/common/include/voyahslam/map/point_reference.h, libs/slam/include/voyahslam/tracking/map_replica.h, libs/slam/include/voyahslam/mapping/mapper.h, libs/slam/src/mapping/mapper.cpp, libs/slam/src/mapping/mapper_quality.cpp, libs/slam/src/mapping/mapper_loop.cpp, libs/slam/src/mapping/mapper_global_ba.cpp, libs/slam/tests/tracking/map_replica_test.cpp, libs/slam/tests/mapping/mapper_test.cpp, libs/slam/tests/mapping/map_follower_test.cpp, libs/slam/tests/tracking/tracker_test.cpp, libs/slam/tests/tracking/local_map_test.cpp, libs/slam/tests/features/projection_matcher_test.cpp, libs/slam/tests/global_ba/global_ba_test.cpp, libs/slam/tests/global_ba/global_bundle_adjuster_test.cpp, libs/slam/tests/loop_closing/loop_closer_test.cpp, libs/events/tests/events/event_system_test.cpp</files>
  <read_first>
    - docs/TODO.md lines 259-272 (the item) and 1291-1297 (the older duplicate "Reference distance goes stale after BA")
    - .planning/phases/03.2-grpc-event-observer/03.2-CONTEXT.md D-18 (lines 106-113)
    - libs/events/include/voyahslam/events/map_transaction.h (whole)
    - libs/slam/include/voyahslam/tracking/map_replica.h (whole: class comment "Point references", ApplyTransaction, Absorb, UpdatePoints, SetReference, Clear)
    - libs/slam/src/mapping/mapper.cpp lines 740-800 (AddObservation, SetReference), 955-1062 (UpdatePointStatistics, AddInitialMapPoints, PublishNewMap)
    - libs/slam/src/mapping/mapper_quality.cpp lines 230-305 (FinishTransaction, WriteUpdatedPoints) and 572-598 (FinishRefinement)
    - libs/slam/src/mapping/mapper_loop.cpp lines 567-596 (FinishCorrection); libs/slam/src/mapping/mapper_global_ba.cpp lines 99-123
    - libs/slam/tests/mapping/mapper_test.cpp lines 914-960 (ExpectReplicaConsistent) and the tests LocalBaReducesReprojectionError (~2287) and MapperLoopTest.MonoWindowFoldsScale (~4457) as setups to reuse
    - libs/slam/tests/tracking/map_replica_test.cpp lines 1-107 (helpers) and 445-472 (ReferenceReassignedOnFrameRemoval)
  </read_first>
  <behavior>
    - MapReplicaTest.TakesSentReferenceDistance (new): a new point whose new_distances value is deliberately NOT ||X - C_first|| (for example 7.25) has Reference(p)->distance == 7.25 exactly (EXPECT_EQ); a later transaction with the point in updated_ids and updated_distances 9.5 gives exactly 9.5; a transaction with only updated_poses (the reference keyframe moved) leaves 9.5 unchanged. This proves replicas never recompute.
    - MapReplicaTest.ReferenceReassignedOnFrameRemoval (reworked): Frame 3 removed and Frame 5 moved in one transaction that also lists point 0 in updated_ids with updated_distances = a sent value (for example 4.5, not the geometric one); the reference moves to Frame 5 feature 2 level 4 and the distance equals 4.5 exactly. Replaces today's expectation that the replica recomputes the norm from the new pose.
    - MapReplica Absorb keeps distances: covered by the merge tests through the Mapper harness below (no separate test needed); Absorb must copy distances_.
    - ExpectReplicaConsistent (mapper_test.cpp, used by 43 call sites incl. loop, global BA and merge tests): (a) replica distance == Mapper distance exactly (EXPECT_EQ, was EXPECT_NEAR 1e-9); (b) freshness: for every alive point, the Mapper's reference distance equals (replica Position(p) - replica keyframe(ref)->T_cw.Inverse().translation()).norm() within 1e-9.
    - MapperQualityTest.RefinementRefreshesReferenceDistances (new): after a refinement (local BA) whose transaction moves points, every point in that transaction's updated_ids has updated_distances(i) == ||updated_positions(i) - C_ref|| with C_ref the replica's reference keyframe pose after the transaction (1e-9), and at least one sent distance differs from that point's distance before the step by more than 1e-6 (the refresh happened).
    - MapperLoopTest.CorrectionRefreshesReferenceDistances (new, mono scale fold setup as in MonoWindowFoldsScale): after the correction, every updated point's sent distance matches the corrected geometry (1e-9) and the replica holds the sent value exactly; at least one window point's distance changed by more than 1e-3 relative to before the correction.
    - EventSystemTest.MapTransactionResizesPointColumnsTogether: also expects new_distances.cols() == 7 and updated_distances.cols() == 3.
  </behavior>
  <action>
RED first (per D-18): write the behaviour tests above, build, and confirm the new and reworked ones fail (save the failing run to `$LOGS/dpk-red.log`); the transaction fields do not exist yet, so add only the two declarations to `map_transaction.h` (next step) before the RED build if needed to compile.

Transaction (D-18; shapes mirror the normals so Phase 3.2's codec can copy them): in `map_transaction.h` declare `memory::ColumnBuffer<precision_t, 1> new_distances;` directly after `new_normals` and `memory::ColumnBuffer<precision_t, 1> updated_distances;` directly after `updated_normals`, each with a short comment: the reference distance ||X - C_ref|| of each point (`map::PointReference::distance`) as the Mapper computed it; replicas take it as is; a new id that is already dead (merged away in the same step) carries 0. Resize them in `ResizeNewPoints` and `ResizeUpdatedPoints`. Update the `point_reference.h` comment of `distance`: ||X - C_kf|| at the current position and reference pose, refreshed by the Mapper whenever it recomputes the normal (ORB-SLAM3 UpdateNormalAndDepth) and when the reference moves; replicas hold the value the Mapper sent.

Mapper (the only writer): add the private helper `UpdateNormalAndDistance(map::MapPointId point)` in mapper.h (comment: ORB-SLAM3 UpdateNormalAndDepth) and define it in mapper.cpp next to `UpdatePointStatistics`: compute the normal exactly as today (`map::MeanViewingDirection` over the observing keyframes' centres) and set `Active().references[point.value]->distance` to `static_cast<double>((position - centre).norm())` with the reference keyframe's current pose, the same expression `SetReference` uses so values are reproducible. Call it from `UpdatePointStatistics` (replacing its normal line, keeping the descriptor), from the `MergeGlobalBa` moved-points loop in mapper_global_ba.cpp and from the non-touched branch of `FinishCorrection` in mapper_loop.cpp (both replacing their inline normal code). `SetReference` keeps computing the distance when it assigns a reference. In `WriteUpdatedPoints` write `updated_distances.col(col)(0)` from the point's reference (assert it has one: written points are valid). In `FinishTransaction` and `PublishNewMap` write `new_distances.col(i)(0)` from the reference, 0 when the id has none (merged away). Confirm by grep that no normal assignment remains outside the helper (today three non-comment lines in libs/slam/src/mapping/*.cpp assign `Normal(point)`; afterwards only the helper's line does) and that every reference move (FinishRefinement, the merge) puts its point in the set passed to `WriteUpdatedPoints` or `FinishCorrection` (it does today; do not change that).

Replica (takes the sent value, never computes, per D-18): add `std::vector<precision_t> distances_;` sized and cleared with the other per-point vectors (resize in step 3 and in `Absorb`, copy in `Absorb`, clear in `Clear`). Step 3: `distances_[id]` = the sent new distance. Step 5: extend `UpdatePoints` with the distances column; set `distances_[id]` and, if the point has a reference, `references_[id]->distance`. `SetReference` sets keyframe, feature and level as today and takes `distances_[point]` as the distance; it no longer reads the keyframe pose or the position. Assert each applied distance is finite and non-negative (`std::isfinite`, include `<cmath>`): ColumnBuffer storage is not zeroed, so a producer that forgot the column shows up in Debug tests. Rewrite the class comment's "Point references" paragraph: the reference rule is unchanged; its distance is the value the Mapper sent last (new_distances, updated_distances); when the reference moves, the Mapper sends the distance to the new reference in the same transaction (updated points apply before removals), so the replica never derives it from poses.

Every other producer of transactions must fill the columns (garbage otherwise): in each test file listed under files that calls `ResizeNewPoints` or `ResizeUpdatedPoints` (grep them), fill the distance the Mapper would send, ||X - C_ref|| with the reference keyframe (the point's first observation in that transaction, or the existing reference for updated points) at its pose after the transaction, so the tests' level predictions stay as before. Where a test truly has no reference geometry, fill a positive constant and say why in a one-line comment.

GREEN: implement until every test passes, then run the fast loop. If the freshness check (b) fails for some path, that path moves a point or a keyframe without refreshing: find it and call `UpdateNormalAndDistance` there (it is a missed ORB-SLAM3 UpdateNormalAndDepth site); never weaken the check, and name the site in the SUMMARY. Commit by explicit path as `fix: refresh PointReference::distance with the normal and send it in MapTransaction (D-18)`.
  </action>
  <verify>
    <automated>set -o pipefail; cmake --build cmake-build-debug/build/Debug -j8 2>&1 | tail -3 && ctest --test-dir cmake-build-debug/build/Debug -R 'MapReplicaTest\.|ReferenceDistances|EventSystemTest\.MapTransactionResizes|AtlasReplicaTest\.' --output-on-failure 2>&1 | tail -5 && cmake --build cmake-build-debug/build/Debug --target check 2>&1 | tail -3 && grep -n 'updated_distances' libs/events/include/voyahslam/events/map_transaction.h && test "$(grep -h -v '^\s*//' libs/slam/src/mapping/*.cpp | grep -c 'Normal(point) =')" -le 1</automated>
  </verify>
  <done>New and reworked tests pass; `check` passes; the Mapper writes the distance at every normal recompute site through one helper and fills both columns; replicas hold exactly the sent value (no norm computed in `MapReplica::SetReference`); every transaction-building test fills the columns; one commit on `fix/reference-distance`.</done>
</task>

<task type="auto">
  <name>Task 2: corridor1 before/after runs (mono and stereo, loop closing) against fresh 0.11.1 baselines</name>
  <files>(no repository file; run outputs under $HOME/data/voyahslam-runs/0.11.2, numbers go into the SUMMARY and, in Task 3, the DESIGN release row)</files>
  <precondition>`$HOME/Downloads/dataset-corridor1_1024_16/mav0/mocap0/data.csv` and `$HOME/data/vocabulary/ORBvoc.bin` exist (the defaults of tools/corridor1_runs.sh); Task 1 is committed. If the dataset or vocabulary is missing, stop and report.</precondition>
  <read_first>
    - tools/corridor1_runs.sh (header: usage, environment, output, the busy check; runs must not overlap and no build or test may run beside them)
    - tools/ate.py (only the output lines the tool parses)
    - $HOME/data/voyahslam-runs/phase3/m4_mono/summary.tsv and m4_stereo/summary.tsv (older Phase 3 loop-closing runs at 58b16b1, context only: they predate the Phase 3 review fixes IN-01 and CR-01, so they are not the 0.11.1 baseline)
  </read_first>
  <action>
Why fresh baselines (planner decision): the existing loop-closing runs (m4, revision 58b16b1) predate Mapper and Tracker changes that are in 0.11.1 (IN-01 inbox supersede, CR-01 re-announced loss, max_old_maps default), so they are not a like-for-like baseline. Build 0.11.1 separately and run both builds on the same machine state.

Why this configuration: `--loop_closing` exercises every refresh site real use hits (local BA, loop correction, global BA); the default no-loop configuration only exercises local BA, which is a subset. Three runs per side per mode give a spread. No other configuration is run (real world first).

Builds, all before the first run (never build during runs):
1. After-build: `cmake --build build/build/Release -j8 2>&1 | tail -3` on this checkout (Task 1 committed; `git status --short --untracked-files=no` clean).
2. Baseline: `git worktree add --detach ../voyah_slam-0.11.1-baseline master` (this checkout stays on `fix/reference-distance`; master's library code is 0.11.1). In `../voyah_slam-0.11.1-baseline` run `conan install . --output-folder=build --build=missing -pr profiles/linux-gcc13 -o with_examples=True`, then `cmake --preset conan-release`, then `cmake --build build/build/Release -j8 --target monocular_full_slam binocular_full_slam`. Logs to `$LOGS/dpk-baseline-build.log`.

Runs, strictly one at a time, each set started only after the previous one exited (run each set as a background command and wait for its exit notification; do not poll in a loop that starts other work, and run nothing else meanwhile), with `VOYAHSLAM_RUNS=$HOME/data/voyahslam-runs/0.11.2`:
- `../voyah_slam-0.11.1-baseline/tools/corridor1_runs.sh mono base_mono_lc 3 --loop_closing` (the worktree's own copy of the tool, so cmd.txt records master's revision and the default Release tree is the worktree's)
- `tools/corridor1_runs.sh mono dist_mono_lc 3 --loop_closing`
- `../voyah_slam-0.11.1-baseline/tools/corridor1_runs.sh stereo base_stereo_lc 3 --loop_closing`
- `tools/corridor1_runs.sh stereo dist_stereo_lc 3 --loop_closing`
Expected durations: about 9 min per mono run and 19-20 min per stereo run (about 3 hours in total). No systemd-inhibit or any sleep blocker.

Collect per run: exit, ATE RMSE (summary column 6), matched/total poses, maps, loops_corrected, merges, gba_runs, and tracking losses counted in each `app.log`: `grep -c 'Tracking -> RecentlyLost'` (losses) and `grep -c -- '-> Lost '` (final losses). Check that each base run's cmd.txt "git revision" is master's HEAD and each dist run's is the Task 1 commit.

Verdict per mode (baseline ATE range [min_b, max_b]): no regression iff (a) every run of both sides exited 0, (b) the median after-ATE is at most max_b, (c) every after-ATE is at most max_b + (max_b - min_b), (d) every after run's loss count is at most the largest baseline loss count and final losses and maps do not exceed the baseline's. Write a table (mode, side, run, ATE, matched/total, maps, loops, merges, losses, final losses) with the verdict into the SUMMARY, and say in plain words what the runs show: the refresh itself is proven by Task 1's exact tests; the runs only show whether tracking got worse.

If the verdict is a regression: STOP. Do not tune, do not run extra sets on your own, do not start Task 3; report the table and the verdict to the user and wait. If no regression, remove the worktree (`git worktree remove --force ../voyah_slam-0.11.1-baseline`; keep the run outputs) and continue.
  </action>
  <verify>
    <automated>set -o pipefail; R=$HOME/data/voyahslam-runs/0.11.2; for l in base_mono_lc dist_mono_lc base_stereo_lc dist_stereo_lc; do test "$(tail -n +2 "$R/$l/summary.tsv" | wc -l)" -eq 3 || { echo "missing runs in $l"; exit 1; }; done; awk -F'\t' 'FNR > 1 && $3 != 0 { print FILENAME ": run " $2 " exit " $3; bad = 1 } END { exit bad }' "$R"/*/summary.tsv && cut -f1,2,3,6,7,8,9,10,12 "$R"/*/summary.tsv</automated>
  </verify>
  <done>Twelve runs exist (3 per side per mode), each exited 0; the table, the loss counts and the verdict are in the SUMMARY; on "no regression" the worktree is removed, on a regression the executor stopped and reported.</done>
</task>

<task type="auto">
  <name>Task 3: Release 0.12.0 (version, docs, TODO, test counts) and full check_all</name>
  <files>CMakeLists.txt, conanfile.py, README.md, CLAUDE.md, docs/DESIGN.md, docs/ROADMAP.md, docs/TODO.md</files>
  <read_first>
    - `git show 2907016 4c623dc fc8c2d7` (how 0.11.1 was released: version files, README references, DESIGN rows, ROADMAP, test counts)
    - docs/DESIGN.md lines 1685-1692 (MapReplica and PointReference), 3184-3189 (loop correction step 3, "Reference distances are not rescaled ... TODO"), the decisions-log row dated 2026-10-09 "Mono correction: point reference distances are not rescaled" (~5091), the 0.11.1 package row (~5234), section 10 status bullets (~5512-5523)
    - docs/ROADMAP.md lines 259-268 (Feature mask section)
    - docs/TODO.md lines 259-272 and 1291-1297; existing checked items for the format (for example line 278: `- [x] ~~...~~ (done <date>, <version>, ...): ...`)
  </read_first>
  <action>
Version (USER'S DECISION 2026-12-14: 0.12.0, minor, because MapTransaction's layout changes; SOVERSION follows automatically to 0.12 via libs/CMakeLists.txt): `CMakeLists.txt` line 2 `project(voyah_slam VERSION 0.12.0)`; `conanfile.py` `version = "0.12.0"`; README's three package references (lines 126, 142, 203) name `voyahslam/0.12.0`. Leave historical mentions ("Since 0.11.1 a caller can pass a mask", "Since 0.11.0 a global BA", the soname text, which must change) as they are, except: README's soname text `libvoyah_slam.so.0.11` (line ~140) becomes `libvoyah_slam.so.0.12`. No new README section: this is an internal behaviour fix. Commit `CMakeLists.txt conanfile.py README.md` as `chore: version 0.12.0 (reference distance refresh, D-18)`, then run the static linux package gate `conan create . --build=missing -pr profiles/linux-gcc13` into `$LOGS/dpk-conan-static.log` and confirm it exits 0 and names `voyahslam/0.12.0`.

DESIGN (CLAUDE.md: decisions log plus the relevant sections, same change):
- Tracking section (~1691): the replica's `PointReference` distance is the value the Mapper sends (`new_distances`, `updated_distances`), refreshed with the normal; the replica never computes it.
- Loop correction step 3 (~3188): replace "Reference distances are not rescaled (ORB `UpdateNormalAndDepth`; TODO)" with: every moved point's normal and reference distance are recomputed (ORB `UpdateNormalAndDepth`) and sent.
- Mark the 2026-10-09 row "Mono correction: point reference distances are not rescaled" as superseded (append "(superseded 2026-12-14, below)" in its decision text, the convention used for `LoopCloserOptions::enabled`).
- Append a decisions-log row dated 2026-12-14: "The Mapper refreshes `PointReference::distance` with the normal and sends it; replicas take the sent value (D-18)". Content: the helper `UpdateNormalAndDistance` at every normal recompute site (local BA via UpdatePointStatistics, FinishRefinement, FinishTransaction, loop correction, merge via FinishCorrection, global-BA merge) and on a reference move; the two `ColumnBuffer<precision_t, 1>` columns next to the normals; the replica keeps the last sent value per point and copies it when its reference moves (updated points apply before removals); cost one 3D norm per moved point; supersedes the 2026-10-09 row; tests (the new test names). Rationale: ORB-SLAM3 parity in level prediction and the scale gates; Phase 3.2 needs the distance as transmitted data so a remote Atlas equals the Tracker's exactly (D-18). Alternative rejected: replicas recompute from poses (their result depends on transaction history and order, which a snapshot cannot reproduce).
- Append a "Package version 0.12.0" row dated 2026-12-14 following the 0.11.1 row's structure: minor by the user's decision (the layout change breaks the binary interface); behaviour change: refreshed reference distances change level prediction in the Tracker, the fuse matcher and the LoopCloser; the Task 2 table (mono and stereo ATE per run before/after, losses, maps) and verdict; ABI note stated plainly: `MapTransaction` gains two members, so its layout changes and a binding compiled against 0.11.1 headers (voyah_jni) must be rebuilt; the soname moves to `libvoyah_slam.so.0.12` so an old build cannot load it by mistake; any code that fills a `MapTransaction` must fill both columns. Built on branch `fix/reference-distance`; merge waits for the user's "merge and push".
- Section 10: a status bullet for 0.12.0 (reference distance refresh, before Phase 3.2) and a "Test suite (0.12.0)" entry with the counts measured below and the new tests.

ROADMAP: in docs/ROADMAP.md add a short section after "Feature mask (Phase 3.1, real-world projects)": "Reference distance refresh (0.12.0, before Phase 3.2)": done on branch `fix/reference-distance`; what changed in two sentences; the run verdict in one sentence; see DESIGN.

TODO: check off both items with the date and version, in the file's format: line 259 item and line 1291 item become `- [x] ~~...~~ (done 2026-12-14, 0.12.0): ...` with one sentence on how (Mapper sends `new_distances` / `updated_distances`, replicas take them). If Task 2 or Task 1 found something deferred, add it as a new open item.

Counts and final gate: run `cmake --build cmake-build-debug/build/Debug --target check_all` (log `$LOGS/dpk-check-all.log`); it must pass. Then count: `ctest --test-dir cmake-build-debug/build/Debug -N -L unit | tail -1` (unit) and `ctest --test-dir cmake-build-debug/build/Debug -N | tail -1` (all). Update CLAUDE.md's two numbers ("Fast loop (N unit tests ..." and "(M tests, labels ...") and the DESIGN test-suite entry with them. Commit `docs/DESIGN.md docs/ROADMAP.md docs/TODO.md CLAUDE.md` as `docs: 0.12.0 release notes, reference distance refresh (D-18)`.
  </action>
  <verify>
    <automated>set -o pipefail; grep -n 'VERSION 0.12.0' CMakeLists.txt && grep -n 'version = "0.12.0"' conanfile.py && test "$(grep -c 'voyahslam/0.12.0' README.md)" -ge 3 && test -z "$(grep -n 'voyahslam/0.11.1' README.md)" && grep -n 'Package version 0.12.0' docs/DESIGN.md && grep -n 'updated_distances' docs/DESIGN.md && test -z "$(grep -n '^- \[ \] \*\*Reference distance is never refreshed' docs/TODO.md)" && test -z "$(grep -n '^- \[ \] \*\*Reference distance goes stale' docs/TODO.md)" && grep -n 'Reference distance refresh' docs/ROADMAP.md && cmake --build cmake-build-debug/build/Debug --target check_all 2>&1 | tail -3 && grep -n "$(ctest --test-dir cmake-build-debug/build/Debug -N -L unit | sed -n 's/^Total Tests: //p') unit tests" CLAUDE.md && grep -n "($(ctest --test-dir cmake-build-debug/build/Debug -N | sed -n 's/^Total Tests: //p') tests" CLAUDE.md</automated>
  </verify>
  <done>Version 0.12.0 in CMakeLists.txt, conanfile.py and README package references; static conan create green; DESIGN has the decision row, the 0.12.0 package row with the run table and the ABI note, the updated sections and the test-suite entry; ROADMAP note; both TODO items checked with date and version; CLAUDE.md counts match ctest; check_all passes; two commits on `fix/reference-distance`, nothing pushed or merged.</done>
</task>

</tasks>

<threat_model>
## Trust Boundaries

| Boundary | Description |
|----------|-------------|
| Mapper thread -> replica threads (events) | `MapTransaction` is the only channel; replicas trust its columns as given |
| library -> consumer binary (ABI) | voyah_jni and other consumers compile `MapTransaction`'s layout from the headers they built against |
| measurement -> release decision | corridor1 numbers decide "no regression"; wrong binaries would make the verdict meaningless |

## STRIDE Threat Register

| Threat ID | Category | Component | Severity | Disposition | Mitigation Plan |
|-----------|----------|-----------|----------|-------------|-----------------|
| T-dpk-01 | Tampering (integrity) | `MapTransaction` distance columns (ColumnBuffer storage is not zeroed) | medium | mitigate | Every producer fills both columns (Mapper: WriteUpdatedPoints, FinishTransaction, PublishNewMap; every test builder in Task 1); replica asserts each applied distance is finite and non-negative; ExpectReplicaConsistent compares Mapper and replica distances exactly |
| T-dpk-02 | Tampering (ABI) | consumers compiled against 0.11.1 reading a 0.12.0 `MapTransaction` (soname moves to .so.0.12) | medium | mitigate | DESIGN 0.12.0 row states plainly that the layout changed and bindings must be rebuilt; the planner flags the version/SOVERSION choice to the orchestrator (user chose 0.12.0, SOVERSION 0.12) |
| T-dpk-03 | Repudiation (evidence) | Task 2 baseline vs after binaries | medium | mitigate | Baseline runs use the worktree's own tool so cmd.txt records master's revision; after runs record the Task 1 commit; the executor checks both before the verdict |
| T-dpk-04 | Denial of service (accuracy) | a replica reference move without a sent distance | low | accept | The Mapper puts every point whose reference moves in the updated set (FinishRefinement, merge), unchanged by this plan; the exact-equality harness over loop, global-BA and merge tests would show a miss; worst case is a stale distance, never a crash |
| T-dpk-SC | Tampering | npm/pip/cargo installs | low | accept | No package installs in this plan (conan uses the existing cache and recipes) |
</threat_model>

<verification>
- Task 1: new and reworked tests pass; `check` passes; no normal assignment outside `UpdateNormalAndDistance`; `MapReplica::SetReference` computes no norm.
- Task 2: twelve corridor1 runs, all exit 0, verdict "no regression" by the stated rule (or a stop-and-report).
- Task 3: `check_all` passes; version 0.12.0 everywhere it is the current version; static conan create green; docs and counts updated.
- `git log --oneline master..HEAD` shows the three implementation commits on `fix/reference-distance`; `git status --short` shows only the three untracked `.planning` paths.
</verification>

<success_criteria>
- A point or keyframe moved by local BA, loop correction, merge or global BA gets a refreshed reference distance on the Mapper and, bit-equal, on every replica (the user's symptom: stale distances), proven by the exact tests.
- Replicas never compute a distance; the transaction carries `new_distances` and `updated_distances` as Phase 3.2 expects (D-18).
- corridor1 mono and stereo with loop closing: no regression against fresh 0.11.1 baselines, numbers recorded.
- Release 0.12.0 documented (DESIGN decision and package rows, ROADMAP, TODO, CLAUDE.md counts) and `check_all` green.
</success_criteria>

<output>
Create `.planning/quick/261214-dpk-refresh-pointreference-distance-with-the/261214-dpk-SUMMARY.md` when done: commits, any missed refresh site found by the freshness check, the Task 2 table and verdict in plain words, the test counts, the conan gate result, and the version decision (0.12.0).
</output>
