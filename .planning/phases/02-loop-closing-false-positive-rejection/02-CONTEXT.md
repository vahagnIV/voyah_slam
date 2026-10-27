# Phase 2: Loop-Closing False-Positive Rejection - Context

**Gathered:** 2026-10-27
**Status:** Ready for planning

<domain>
## Phase Boundary

The phase ends when loop closing and map merging can be enabled on TUM-VI corridor1 (`--vocabulary --loop_closing`, full sequence, mono and stereo) without making the result worse. Two things must hold:
- same-heading look-alike loops and false merges are rejected;
- true returns are still corrected, above all the return to the start room at the end of the run.

Requirements: LOOP-01 (outcome), LOOP-03, LOOP-04, MERGE-01. LOOP-02 is dropped; D-02 below explains why.

Not in this phase:
- flipping the loop-closing default, which stays opt-in (DEC-2026-10-10-1);
- general TUM-VI tuning (Phase 7);
- bounding the cost of global BA (Phase 3, GBA-01).

</domain>

<decisions>
## Implementation Decisions

### Loop rejection mechanism
- **D-01:** Build **both** the drift-consistency check (LOOP-04) and verify-before-publish (LOOP-03). This is option 3 of `docs/TODO.md` "TUM-VI tuning". The drift check catches the diagnosed look-alikes cheaply. Verify-before-publish catches whatever the drift check lets through, and merges need it anyway (D-09), so most of its code is shared. — **Reversibility:** reversible — both are gates with options.
- **D-02:** LOOP-04 **replaces** LOOP-02. LOOP-04 compares the Sim3 with the map's own relative pose, which covers LOOP-02's distance-against-drift bound and also catches rotation mismatches. Move LOOP-02 to Out of Scope in `.planning/REQUIREMENTS.md`, giving that reason.
- **D-03:** The drift check runs **on every candidate**: right after its Sim3 is optimized, next to the normal-consistency gate, and again on every covisible confirmation and every later query's confirmation. A look-alike must never collect confirmations or hold the pending slot. Count rejections in the LoopCloser stats (`CommonRegionStats`) the same way normal-gate rejections are counted.
- **D-04:** Keep the normal-consistency gate (`max_normal_disagreement`) **unchanged**. Retest it on corridor1 after the fix, as success criterion 4 requires. Any decision to remove it belongs to a later phase and must rest on numbers.
- **D-05:** LOOP-03 reopens an option rejected for the first round on 2026-10-09 (DEC-2026-10-09-15). The user re-chose it here. Record this in the DESIGN decisions log as `[USER DECISION] 2026-10-27`.

### Where verify-before-publish runs
- **D-06:** Verification runs **in the Mapper, on the scratch correction state**: after `CorrectWindow` / `FuseLoopPoints` / `OptimizeGraph` and before `FinishCorrection` publishes the `MapTransaction`. On failure the scratch state is dropped, nothing is committed, and no replica ever sees the bad correction. No undo or rollback transaction is needed. Cost: the Mapper stays paused while it verifies. The Mapper remains the only writer (PRINCIPLE-3).
- **D-07:** On a rejection the Mapper publishes a new **plain-data rejection event**, for example `LoopRejected { map_id, query, match, kind (loop | merge), reason, measured value }`. The header follows the "one event type per header" rule in `libs/events/include/voyahslam/events/`. The LoopCloser consumes it and drops that region, so it does not publish the same look-alike again. The event must stay plain data (DEC-2026-10-10-9, gRPC-pluggable). — **Reversibility:** costly — a new event type in the public API (version bump, voyah_jni sees it).
- **D-08:** Metric: the **share of outlier observations**. Count the observations in the corrected query window and the match window that fail the local BA's chi² test (raw distorted pixels, sigma = `sigma_px * level_scale^level`, DEC-2026-10-05-9). Reject above a bar measured on corridor1 (true loops against look-alikes, see D-14). This metric does not depend on scale or point count, so loops and merges share it. Context: bad corrections left the next local BA starting at 10⁷–10⁸ with 25–60 % outliers.
- **D-09:** MERGE-01 uses **the same check**. `MergeLocal` (`libs/slam/src/mapping/mapper_merge.cpp`) runs it on its scratch state after the welding step and before commit. It shares one bar with loops and publishes the same rejection event with `kind = merge`.

### Drift bounds and mono scale
- **D-10:** Bound shape: **floor + rate · path length**, applied separately to rotation and translation. These are new `LoopCloserOptions` fields, documented in the same comment style as the existing ones.
- **D-11:** Path length: the **trajectory length in Frame order**, the sum of distances between consecutive surviving Frames (by `FrameId`) from the match to the query, taken from the LoopCloser's replica poses.
- **D-12:** Mono: bound translation **relative to the path length** (unitless). Add a scale bound `|log s| ≤ floor + rate · path length`. Stereo uses the same formula with s = 1, so the code path is shared and only the options differ.
- **D-13:** Defaults are **measured on corridor1 and given a margin**. Log every candidate's drift residuals (rotation, translation, scale against path length) in mono and stereo. Set each default between the true returns and the look-alikes with a documented margin, and record the table in `docs/DESIGN.md`. Phase 7 may refine the defaults.
- **Acceptance anchor (from LOOP-04):** the diagnosed 2262→1587 must be rejected. The map puts the two Frames 9.2 m and 176° apart, the Sim3 claims 0.2 m and 6°, and stereo drift is about 0.1 m.

### Acceptance protocol
- **D-14:** **Re-measure the no-loop-closing baselines on current master (0.9.2) first**, before any change: full corridor1, mono and stereo, Release, `--vocabulary`. Record them next to the 2026-10-10 numbers (mono Sim3 0.341 / 0.500 m, stereo SE3 0.098 / 0.138 m). A shift in the baseline must not be read as an effect of the fix.
- **D-15:** "No worse" means running each configuration N times (about 3). **Every run with loop closing must be ≤ the worst baseline run** of the same mode. No run may lose a map to a false correction. The look-alikes listed in success criterion 1 must not be corrected, and the true return to the start room must still be corrected.
- **D-16:** Merge margins in the synthetic integration tests (`SlamTest.*MergesMaps`):
  - Change the scenario (blackout placement or a longer first segment) so that map 1 holds **≥ 2 × `atlas.min_frames_to_keep`** Frames at the loss.
  - The error ratio must be **≤ 1.25**, which is at least 20 % below the 1.5 bar, across several seeds.
  - If the one-seam structure (TODO "One merge seam leaves the absorbed map's drift open") prevents that ratio, record it in `docs/TODO.md`. Do not loosen the bar.
  - The corridor1 `--drop_frames` merge smoke must show no false merge.
- **D-17:** Rebuild the lost diagnosis with tooling:
  - The LoopCloser exposes **per-candidate records as plain data**: query, match, outcome of each gate, drift residuals, path length.
  - The Mapper exposes the outlier share of each correction it attempts.
  - The example apps (`examples/full_slam/`) write the records to CSV behind an optional flag.
  - The resulting diagnosis document is **committed under `docs/`**. The old one in `.superpowers/` was excluded from git and is lost.

### Process rules carried forward (locked)
- Loop closing stays opt-in. Flipping the default needs the user's explicit approval.
- Re-run ThreadSanitizer after every loop-closing change.
- Record each new decision in the DESIGN decisions log in the same change.
- Bump the package version for the API addition (D-07, D-17) and tell the voyah_jni side.
- Nothing is merged without the user's literal "merge and push".

### Decisions added at plan time (2026-10-27, after research)
- **D-18:** Accepted corrections report their outlier share in the existing "Loop corrected" / "merged" info log lines. `LoopRejected` (D-07) stays a rejection-only event; no verdict event for accepted attempts.
- **D-19:** Version **0.10.0** with a SOVERSION bump. The new event type, enum value and option fields change ABI, so this uses the reserved minor rather than a patch.
- **D-20:** Verify-before-publish **fails closed**. If the BA evaluation fails, or the windows have fewer observations than a minimum (an option measured in the dry run), the correction is rejected and logged.
- **D-21:** Per-candidate LoopCloser records (D-17) leave the thread as **one opt-in plain-data event per query** carrying the records. It is published only when a `LoopCloserOptions` flag is set, and is off by default.
- **D-06 note (research finding):** the Mapper has no droppable scratch state today; `CorrectWindow` / `FuseLoopPoints` / `OptimizeGraph` write the live `MapState`, and merges move the absorbed map. D-06's intent (verify before publish, drop on failure, nothing committed, no rollback transaction) is met by working on a copy of the MapState(s) and swapping on accept. Time the copy on a full corridor1 map first; an undo journal is the fallback.

### Claude's Discretion
- The exact names and fields of the rejection event and the candidate record.
- How the LoopCloser remembers rejected regions (by Frame pair or by window), and for how long.
- The exact CSV columns and the app flag name.

</decisions>

<canonical_refs>
## Canonical References

**Downstream agents MUST read these before planning or implementing.**

### Requirements and roadmap
- `.planning/ROADMAP.md` "Phase 2" — goal, the four success criteria, the open-decision note (now resolved by D-01/D-02)
- `.planning/REQUIREMENTS.md` LOOP-01..04, MERGE-01 — requirement text; update traceability for LOOP-02 (Out of Scope)
- `docs/ROADMAP.md` step 6 — must stay in sync with `.planning/ROADMAP.md`
- `docs/TODO.md` "TUM-VI tuning (roadmap step 6)" — look-alike examples, candidate fixes, drift-consistency item, ORB-SLAM3 VI "BAD LOOP" guard, literature (HuMemSLAM, ROVER)
- `docs/TODO.md` merge items: "Thin margins in the merge integration tests", "Thin mono merge scale margin", "One merge seam leaves the absorbed map's drift open", "`LoopDetected` has no epoch", false-merge protection item

### Design
- `docs/DESIGN.md` §"Loop Closing (roadmap step 4a+4b)" (from line ~2435) — status, smoke numbers, normal-gate weakness, map graph
- `docs/DESIGN.md` §"LoopCloser" (~line 455), Mapper merge sections, §2 principles, §6 pointer rule, §8 decisions log
- `docs/superpowers/specs/2026-10-09-loop-closing-design.md` — loop-closing spec (smoke Musts, ORB-SLAM3 parity of thresholds)
- `docs/superpowers/specs/2026-10-10-map-merging-design.md` — map-merging spec (MergeLocal, welding, Atlas)

</canonical_refs>

<code_context>
## Existing Code Insights

### Reusable Assets
- `libs/slam/include/voyahslam/loop_closing/loop_closer.h` — the `LoopCloserOptions` comment style for new bounds; `max_normal_disagreement` is the model for a gate option.
- `libs/slam/src/loop_closing/common_region.cpp` + `common_region.h` (`CommonRegionStats`) — where candidate gates and their rejection counts live; the drift check goes next to the normal gate.
- `libs/slam/src/loop_closing/loop_closer.cpp` — `DetectRegions`, `ConfirmPending`, `DetectPending`, `LogNormalRejections`, `PublishLoop`.
- `libs/slam/src/mapping/mapper_loop.cpp` — `OnLoopDetected`, then `CorrectWindow` → `FuseLoopPoints` → `LoopConnections` → `OptimizeGraph` → `FinishCorrection`, already on a scratch state built for one transaction. The verification hook sits before `FinishCorrection`.
- `libs/slam/src/mapping/mapper_merge.cpp` — `MergeLocal` and the weld; same hook point for merges.
- The local BA's chi² outlier test in the Mapper — reuse it for the outlier share, so the threshold is the same.

### Established Patterns
- One event type per header in `libs/events/include/voyahslam/events/` (`loop_detected.h` and `global_ba_finished.h` are the models). Events carry plain data only.
- Since Phase 1, LoopDetected and GlobalBAFinished are published unbounded and are never dropped.
- Component internals stay private behind `*TestAccess` in `tests/test_access.h` (D-14 of Phase 1).
- A test that takes over 1 s goes in `libs/slam/tests/integration/`.

### Integration Points
- The Mapper publishes the rejection event, and the LoopCloser subscribes to it. Check whether GlobalBA or the Tracker need to see it (probably not: nothing was committed).
- `examples/full_slam/{monocular,binocular}_full_slam.cpp` + `full_slam_common.h` — the CSV flag and the corridor1 runs.
- `SlamTest.{Mono,Stereo}ClosesLoop` / `*MergesMaps` must still pass; the merge-test scenarios change under D-16.

</code_context>

<specifics>
## Specific Ideas

- Look-alikes that must not be corrected on corridor1: 2215–2236 vs 692–807 (14.9 m), 3210→792 (22 m), 4666→4029 (22 m), 5017→2950 (30 m), and the opposite-facing 2262→1587.
- ORB-SLAM3 VI's guard (roll/pitch ≥ 0.008 rad, yaw ≥ 0.349 rad, "BAD LOOP!!!") is the reference idea; this phase is its visual-only stand-in with path-length scaling.
- Report results against the user's symptom first: are the look-alikes corrected, is the start-room return corrected, ATE with loop closing compared with ATE without. Proxy counts come after.

</specifics>

<deferred>
## Deferred Ideas

- Removing the normal-consistency gate if the drift check makes it redundant: decide in a later phase, on corridor1 numbers (D-04).
- Flipping loop closing on by default: needs the user's explicit approval after this phase (DEC-2026-10-10-1).
- RGB-D / D415 support (raised 2026-10-21): not part of this phase, not yet on the roadmap.

</deferred>

---

*Phase: 02-loop-closing-false-positive-rejection*
*Context gathered: 2026-10-27*
