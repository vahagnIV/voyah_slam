# Phase 3: Multi-Map and Global BA Hardening - Context

**Gathered:** 2026-11-06
**Status:** Ready for planning

<domain>
## Phase Boundary

With look-alikes rejected (Phase 2, 0.10.0), make the global BA and Atlas stack bounded in time and
memory, and let a Tracker that is lost relocalize into an older (inactive) map instead of only the
active one. Requirements: GBA-01 (global BA time and memory bounded, `Slam::Stop()` fast, map loss after
loop corrections re-measured) and ATLAS-01 (relocalization into inactive Atlas maps, plus the scale-
distance gate and an MLPnP comparison). ROADMAP success criterion 3 (dropped `GlobalBAFinished`) is moot
since Phase 1 D-25.

Measured starting point (Phase 2 acceptance runs, corridor1 1024, Release, `--loop_closing`, global BA
on): stereo global BA 47-67 s per run at about 1500 Frames (10 LM iterations, about 5-7 s each), mono up
to 36 s and often interrupted; peak RSS mono 2.4 GB vs 0.9 GB without loop closing, stereo 3.0 GB vs
1.5 GB (split between global BA and the verification work copies unknown); `Stop()` waits up to one LM
iteration (about 6 s).

</domain>

<decisions>
## Implementation Decisions

### Global BA time limit
- **D-01:** A run is bounded by a **time budget** (a `GlobalBaOptions` field, user-settable), not an
  iteration cap by map size.
- **D-02:** When the budget expires, the run **keeps its partial result**: the poses and points after the
  last finished LM iteration are published as a normal `GlobalBAFinished` and merged by the Mapper as
  today. The log and a counter mark the run as "budget reached" (distinct from interrupted runs, which
  still publish nothing).
- **D-03:** The **default budget is chosen from data**, as in Phase 2: the phase logs the error
  (chi2) after each iteration and the time per iteration on corridor1, mono and stereo, and the user picks
  the default at a checkpoint.
- **D-04:** The budget expiring **mid-iteration cuts the iteration off** (same mechanism as D-06) and the
  result after the last finished iteration is published.
- **D-05:** **At least one iteration always completes** under the budget (the budget may overshoot by
  one iteration on huge maps). This applies to the budget only; a stop request still cuts immediately.

### Fast stop
- **D-06:** The stop request and the time budget are wired into **g2o's force-stop flag**, so they are
  checked between LM trial steps, not only between iterations. The remaining `Slam::Stop()` wait while a
  run is active is **measured on corridor1 and recorded**; no hard latency number is promised up front.
  `Stop()` keeps its Phase 1 semantics (returning means no component thread runs; D-10/D-11 of Phase 1).

### Memory
- **D-07:** **Measure the split first:** attribute the extra peak memory of loop closing to global BA's
  replica, the g2o problem during a run, the Phase 2 verification work copies and the duplicated
  BowVectors (FrameDatabase keeps a second copy, about 22 KB per Frame). Record the numbers (DESIGN), then
  the user sets the memory budget from them.
- **D-08:** If the split shows a clear win from **easy reductions within current rules** (for example
  the duplicated BowVector, freeing optimizer data right after a run) or from **read-only sharing of
  immutable data between replicas** (descriptors, BoW vectors; keeps the "each component owns its
  replica" rule, as shared measurements already do), a **user checkpoint** decides whether to do it in
  Phase 3; otherwise it is recorded for Phase 5 (Android memory).
- **D-09:** The **undo journal** instead of the work copy is **not** in this phase (user did not pick it;
  the 2026-11-03 decision to keep the work copy stands).

### Relocalization into old maps
- **D-10:** Old maps are searched **during the existing "recently lost" window** (5 s), together with the
  active map, before the Tracker gives up. No search after a new map has started.
- **D-11:** **All maps are queried together**; candidates from every map are ranked by place-recognition
  score and **only the top N are verified** (a `RelocalizationOptions` cap, default chosen by the
  planner from data). This also covers the TODO "cap the relocalization candidates".
- **D-12:** On a match in an old map, **that map becomes active again**. The map the Tracker was lost in
  is set aside by **today's rule** (kept inactive if it has at least `min_frames_to_keep` Frames,
  discarded otherwise); the loop closer can later merge it. Reactivating a kept map needs a new
  Mapper-side path (today there is no event or transaction for it; the active map comes only from
  `active_map`, DEC-2026-10-10-6). — **Reversibility:** costly — a new event type or transaction field
  changes the event ABI read by the voyah_jni binding (minor version bump and a binding note, as 0.10.0).
- **D-13:** The feature **also works without loop closing** through a **new opt-in option** (keep lost
  maps; off by default). With it off and loop closing off, behaviour and memory are unchanged (lost maps
  discarded, as today).
- **D-14:** **One cap on the number of old maps**, applied in **both** modes (with and without loop
  closing). The **first map of the session (the base station) is never discarded** by the cap; when the
  first map is merged with another, the merged map inherits the protection. When the cap is reached, the
  **smallest (fewest Frames) of the other old maps** is discarded.
- **D-15:** In scope: the **scale-distance gate** in `SearchFromFrame` (reject matches at implausible
  viewing distances, as ORB-SLAM3) and an **MLPnP comparison** against the current P3P (success rate and
  time on blackout runs; a study that may change nothing).

### Decided at plan time (2026-11-07, answers to the research's open questions)
- **D-16:** The "recently lost" window **also opens when the active map is young** (at most
  `min_map_frames_to_relocalize` Frames) **if any old map is large enough to search**; the young active
  map is then skipped as a search target. Without this, a Tracker lost right after a blackout never
  searches old maps.
- **D-17:** The Tracker asks the Mapper to reactivate an old map with a **new plain-data event**,
  enumerator placed before `TrackingLost`. This is an ABI change: release **0.11.0**, SOVERSION bump and a
  voyah_jni note, as 0.10.0 did for `LoopRejected`.
- **D-18:** Under the old-map cap, the **map just set aside is an eviction candidate** like any other
  non-base map. If the base map was discarded by the 10-Frame rule, **no map is protected**.
- **D-19:** The global BA time budget clock **starts at the start of `Run()`**, so it includes building
  the problem.

### Claude's Discretion
- Exact option names and defaults other than those the user picks from data (budget D-03, memory budget
  D-07): the relocalization candidate cap (D-11) and the old-map cap (D-14) default from measurement.
- How the Mapper reactivates a kept map (event vs transaction field), within the event-only and
  Mapper-only-writer rules (the Tracker-to-Mapper request is fixed by D-17).
- Synthetic test scenario for relocalization into an inactive map (ROADMAP criterion 4) and the
  corridor1 `--drop_frames` checks.

</decisions>

<canonical_refs>
## Canonical References

**Downstream agents MUST read these before planning or implementing.**

### Requirements and roadmap
- `.planning/REQUIREMENTS.md` — GBA-01, ATLAS-01 (budgets "to be specced", now decided above)
- `.planning/ROADMAP.md` §"Phase 3: Multi-Map and Global BA Hardening" — goal and success criteria
- `docs/ROADMAP.md` — step 6 and the regression guard (ATE no worse than baselines, check_all green, TSan after GBA changes)

### Design and decisions
- `docs/DESIGN.md` — architecture, conventions, decisions log; "Global BA" sections, the 2026-10-10 smoke table (GBA 4.8-85.2 s, 4.23 GB), "Smoke, look-alike rejection (Phase 2, 0.10.0)" (peak RSS with loop closing), "Relocalization and Reference-Frame Tracking"
- `.planning/PROJECT.md` Key Decisions — DEC-2026-10-10-1 (loop closing off by default), -6 (replica rule), -8 (GlobalBA owns a replica fed from the start), -9 (plain-data events), -23 (keep lost maps >= 10 Frames inactive; relocalization active-map-only until ATLAS-01); DEC-2026-10-02-2 (Mapper makes all corrections)
- `.planning/phases/01-api-ownership-and-lifetime-contracts/01-CONTEXT.md` — D-10/D-11 Stop semantics, D-13 MapFollower replica, D-25 GlobalBAFinished unbounded
- `.planning/phases/02-loop-closing-false-positive-rejection/02-CONTEXT.md` — D-06 work copy, D-19 versioning and binding notes
- `docs/superpowers/specs/2026-10-07-relocalization-design.md` — relocalization design

### Pending work
- `docs/TODO.md` — Global BA section (memory about 1 MB per Frame, iteration or size cap, more maps with global BA on corridor1, snapshot contract), relocalization items (inactive maps, MLPnP, candidate cap, scale-distance gate, time per attempt, BowVector duplicate, load-sensitive `StereoRelocalizesAfterBlackout`), Tracker MapCreated / multi-map items

### Tools and data
- `tools/corridor1_runs.sh` (time.txt max RSS, summary.tsv), `tools/ate.py`; Phase 2 runs under `~/data/voyahslam-runs/phase2/{accept,merge}_{mono,stereo}` (app.log "Global BA of map ... in X ms" lines)

</canonical_refs>

<code_context>
## Existing Code Insights

### Reusable Assets
- `global_ba::GlobalBundleAdjuster` (`libs/slam/include/voyahslam/global_ba/global_bundle_adjuster.h`, `src/global_ba/global_bundle_adjuster.cpp`) and `RunGlobalBa` (`src/global_ba/global_ba.cpp`): `should_stop` polled between LM iterations; interrupted runs publish nothing; `GlobalBaOptions` (`iterations` 10, `enabled`).
- `Mapper::MergeGlobalBa` (`src/mapping/mapper_global_ba.cpp`): merges a result at epoch N, propagates Frames and points added since; works unchanged for a partial result.
- `AtlasReplica` (`libs/slam/include/voyahslam/tracking/atlas_replica.h`): every consumer already holds all maps, including inactive ones.
- Relocalizer (`src/tracking/relocalizer.cpp`, `RelocalizationOptions` in `tracking/relocalizer.h`): BoW query on one replica, candidate grouping (no cap), SearchByBoW, P3P RANSAC, OptimizePose, SearchFromFrame.
- Logs and counters: "Global BA of map ... in X ms", "interrupted after", `num_runs_started/interrupted`, `num_global_ba_merges/rejected`, Mapper "Map N lost with M Frames: kept inactive|discarded".

### Established Patterns
- Data-driven defaults with a user checkpoint (Phase 2 plans 02-09/02-10).
- Lock-free replicas, events only, Mapper the only writer; event or option changes bump the minor version with a voyah_jni note.

### Integration Points
- `Tracker::map_replica()` returns the active map only (`tracker.h:225`); relocalization call at `tracker.cpp:506`; RecentlyLost/Lost states at `tracker.cpp:310-350`.
- `Mapper::OnTrackingLost` (`mapper.cpp:213-235`): keep or discard a lost map; the new opt-in option and the cap (D-13, D-14) go here.
- `Slam::Stop()` order (`src/slam/slam.cpp:81-84`): tracker, loop closer, global BA, mapper.
- Tests: `global_ba_test.cpp`, `global_bundle_adjuster_test.cpp`, `mapper_test.cpp` (`MapperGlobalBa*`), `relocalization_test.cpp`, `slam_test.cpp` (`*RelocalizesAfterBlackout`, `*GlobalBaRefinesLoop`, `*MergesMaps`, `LostMapsDiscardedWithoutLoopClosing`). No test covers relocalization into an inactive map or GBA time or memory on a large map.

</code_context>

<specifics>
## Specific Ideas

- The first map is the "base station": the place the user returns to (dock, start room). It must survive the old-map cap and merges.
- Phase 2 per-run global BA durations (from app.log): stereo max 47.8 / 67.4 / 60.6 s (accept), 58.1 / 47.1 s (merge); mono max 36.0 s, several runs mostly interrupted.

</specifics>

<deferred>
## Deferred Ideas

- Undo journal instead of the verification work copy (not picked; fallback stays in `docs/TODO.md`).
- Memory reductions not approved at the D-08 checkpoint go to Phase 5 (Android memory).
- Turning loop closing on by default stays a separate user decision (DEC-2026-10-10-1).

</deferred>

---

*Phase: 03-multi-map-and-global-ba-hardening*
