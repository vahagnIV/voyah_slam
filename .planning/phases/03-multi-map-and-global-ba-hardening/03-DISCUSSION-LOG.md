# Phase 3: Multi-Map and Global BA Hardening - Discussion Log

> Audit trail only. Downstream agents read 03-CONTEXT.md.

**Date:** 2026-11-06
**Phase:** 03-multi-map-and-global-ba-hardening
**Areas discussed:** Global BA time limit, Fast stop, Memory budget, Relocalize into old maps

---

## Global BA time limit

| Option | Description | Selected |
|--------|-------------|----------|
| Time budget | Stop after at most X s regardless of map size | ✓ |
| Iteration cap by map size | Fewer iterations on big maps; reproducible | |
| Both | Cap plus time budget as a safety net | |

| Option | Description | Selected |
|--------|-------------|----------|
| Keep the partial result | Publish poses after the last finished iteration; mark "budget reached" | ✓ |
| Discard it | Like an interrupted run | |
| Keep only if improved enough | Publish if the error dropped by some share | |

| Option | Description | Selected |
|--------|-------------|----------|
| Measure first, then choose | Log error drop per iteration on corridor1; user picks | ✓ |
| 10 s / 20 s / 30 s | Fixed defaults | |

**Notes:** Phase 2 runs: stereo 47-67 s per run (about 5-7 s per iteration), mono up to 36 s.

---

## Fast stop

| Option | Description | Selected |
|--------|-------------|----------|
| Use g2o's force-stop and measure | Check between LM trial steps; record the remaining wait | ✓ |
| Under 1 s guaranteed | May need smaller work units | |
| Under 2 s | Softer hard target | |

| Option | Description | Selected |
|--------|-------------|----------|
| Cut it off, keep the last finished iteration | Budget honoured within about one linear solve | ✓ |
| Let the iteration finish | Overshoot up to one iteration | |

| Option | Description | Selected |
|--------|-------------|----------|
| Always finish at least one iteration | Budget only; Stop() still cuts immediately | ✓ |
| Publish nothing, log it | Strict budget | |

---

## Memory budget

| Option | Description | Selected |
|--------|-------------|----------|
| Measure the split, then set a budget | Attribute the extra 1.5 GB, then the user sets the budget | ✓ |
| Relative cap now | e.g. at most 1.5x the run without loop closing | |
| Absolute cap now | e.g. stereo under 2 GB | |

| Option | Description | Selected |
|--------|-------------|----------|
| Easy wins within current rules | e.g. duplicated BowVector | ✓ |
| Undo journal instead of the work copy | 2026-11-03 fallback | |
| Share map data between copies | Read-only immutable data shared between replicas | ✓ |
| Measure and record only | No reductions in this phase | ✓ |

Clarification (the picks conflicted):

| Option | Description | Selected |
|--------|-------------|----------|
| Measure first, then decide | A checkpoint decides on easy wins / sharing; otherwise Phase 5 | ✓ |
| Do both reductions in this phase | | |
| Easy wins now, sharing later | | |

---

## Relocalize into old maps

| Option | Description | Selected |
|--------|-------------|----------|
| During the 5 s recently-lost window | Search active and old maps before giving up | ✓ |
| Also after a new map has started | Overlaps merging | |
| Only after giving up on the current map | Current map first | |

| Option | Description | Selected |
|--------|-------------|----------|
| All maps, best matches first, capped | Rank candidates across maps, verify top N | ✓ |
| Current map first, then newest old maps | Fixed order | |
| Only the most recent old map | Cheapest | |

| Option | Description | Selected |
|--------|-------------|----------|
| Set it aside, same rule as today | Kept inactive if >= 10 Frames | ✓ |
| Always discard it | | |

| Option | Description | Selected |
|--------|-------------|----------|
| Only with loop closing on | No default change | |
| Also without loop closing | Keep lost maps without loop closing | ✓ |

| Option | Description | Selected |
|--------|-------------|----------|
| Opt-in option, off by default | | ✓ |
| On by default | | |

| Option | Description | Selected |
|--------|-------------|----------|
| Cap the count, drop the oldest | | ✓ (then refined, see below) |
| No cap | | |
| Cap by total frames | | |

**Notes:** The user clarified: discarding the first map (the base station) is not acceptable. Refined
rule:

| Option | Description | Selected |
|--------|-------------|----------|
| Never the first map; drop the oldest of the rest | | |
| Never the first map; drop the smallest of the rest | Keeps the richer maps | ✓ |
| Never the first map; drop the least recently visited | | |

The first map's protection carries over when it is merged (stated, not objected to).

| Option | Description | Selected |
|--------|-------------|----------|
| One cap for both modes | | ✓ |
| Only without loop closing | | |

| Option | Description | Selected |
|--------|-------------|----------|
| Scale-distance gate | | ✓ |
| MLPnP comparison | | ✓ |
| Neither, defer both | | |

---

## Claude's Discretion

- Defaults of the relocalization candidate cap and the old-map cap (from measurement).
- How the Mapper reactivates a kept map (event vs transaction field).
- The synthetic inactive-map relocalization scenario and corridor1 `--drop_frames` checks.

## Deferred Ideas

- Undo journal instead of the verification work copy.
- Memory reductions not approved at the checkpoint go to Phase 5.
