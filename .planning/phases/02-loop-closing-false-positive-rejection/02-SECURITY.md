---
phase: "02"
slug: "loop-closing-false-positive-rejection"
status: verified
# threats_open = count of OPEN threats at or above workflow.security_block_on severity (the blocking gate)
threats_open: 0
asvs_level: 1
block_on: high
register_authored_at_plan_time: true
created: "2026-11-06"
---

# Phase 02 — Security

> Per-phase security contract: threat register, accepted risks, and audit trail.
> Register: the `<threat_model>` blocks of plans 02-01..02-13 (30 unique T-02-xx rows plus one T-02-SC
> row per plan). Verified at ASVS level 1 (grep-level evidence; tests located by name, run green in the
> plan 02-13 `check_all`, 910/910).

---

## Trust Boundaries

| Boundary | Description | Data Crossing |
|----------|-------------|---------------|
| Mapper ↔ LoopCloser (event system) | `LoopDetected` / `MergeDetected` in, `LoopRejected` / `LoopCandidates` back; plain-data events, no pointers into map objects | Frame ids, map ids, Sim3, outlier shares, drift residuals (internal, not sensitive) |
| Mapper live map ↔ work copy | A correction or merge runs on a copy; the live map changes only on `Commit()` | Whole `MapState` (memory cost) |
| Library ↔ bindings (`voyah_jni`) | `EventType` enumerators shift (`TrackingLost` 5 → 7); SOVERSION 0.10 | ABI |
| Apps / tools ↔ filesystem | `--loop_csv` path, `tools/corridor1_runs.sh` output tree, `tools/loop_report.py` input | Developer's own run outputs |

---

## Threat Register

| Threat ID | Category | Component | Severity | Disposition | Mitigation | Status |
|-----------|----------|-----------|----------|-------------|------------|--------|
| T-02-01 | Tampering | `tools/corridor1_runs.sh` output tree | low | mitigate | `set -euo pipefail`, label regex refusing `.`/`..`, quoted paths, no `rm` | closed |
| T-02-02 | Repudiation | baseline numbers in DESIGN | low | mitigate | `cmd.txt` per run: command, revision, tracked-file status, date | closed |
| T-02-06 | Tampering | `LoopRejected` fields | low | accept | plain data; validated on receipt (T-02-07) | closed |
| T-02-30 | Tampering | `EventType::LoopRejected` before `TrackingLost` | medium | mitigate | `static_assert` order pin (`event_system_test.cpp`), SOVERSION 0.10, DESIGN rows | closed |
| T-02-03 | Tampering | `Mapper::OnLoopDetected` half-corrected map | high | mitigate | `WorkingCopy`, commit only on accept; `MapperLoopRejectTest.RejectedCorrectionLeavesMapUnchanged` | closed |
| T-02-04 | Denial of service | work-copy memory | medium | mitigate | copy after cheap guards; cost measured, user kept the copy (journal fallback, TODO) | closed |
| T-02-05 | Denial of service | the same look-alike published repeatedly | medium | accept | loop closing off by default; LoopCloser and Mapper rejection memory | closed |
| T-02-07 | Tampering | `LoopCloser::OnLoopRejected` hostile rejection | medium | mitigate | kind/map/Frame/finite-share validation, DryRun ignored; `InvalidRejectionIgnored`, `DryRunRejectionDoesNotSuppress` | closed |
| T-02-08 | Denial of service | `rejected_regions_` growth | medium | mitigate | FIFO bound `max_rejected_regions` 256; `RejectedRegionMemoryIsBounded` | closed |
| T-02-09 | Denial of service | look-alike re-published every few queries | medium | mitigate | suppressed before RANSAC; `RejectedRegionIsNotPublishedAgain` | closed |
| T-02-10 | Tampering | `Mapper::OnMergeDetected` erasing a map on reject | high | mitigate | `MergeWorkingCopy`, erase/switch only in `Commit()`; `MapperMergeRejectTest.RejectedMergeKeepsBothMaps` | closed |
| T-02-11 | Denial of service | two map copies during a merge | medium | mitigate | copies after guards; RSS recorded (DESIGN, diagnosis 4.6) | closed |
| T-02-12 | Denial of service | queued `LoopDetected` each forcing a copy | medium | mitigate | `RecentlyRejected` before any copy, bounded at 64; `MapperLoopRetryTest` | closed |
| T-02-13 | Elevation of privilege | `dry_run` left on | low | accept | default false, pinned by `MapperOptionsTest.LoopVerificationDefaults`; set only by `--loop_dry_run` | closed |
| T-02-14 | Denial of service | `MeasurePath` id walk | low | mitigate | bounded walk; query timing logged (27.8 ms mean on corridor1) | closed |
| T-02-15 | Tampering | non-finite residuals passing a gate | medium | mitigate | `ExceedsDrift` fails closed on non-finite; acos clamp; `LoopCloserDriftTest.BoundIsInclusive` | closed |
| T-02-16 | Denial of service | `LoopCandidates` piling up | low | mitigate | `publish_candidates = false`; one event per query; `NoCandidateEventsByDefault` | closed |
| T-02-17 | Information disclosure | records expose map-internal ids | low | accept | plain data, no pointers (DEC-2026-10-10-9) | closed |
| T-02-18 | Tampering | `LoopCsvWriter` user-given path | low | mitigate | path only from `--loop_csv`; write-only stream; throws on failure | closed |
| T-02-19 | Denial of service | CSV writer inbox holding transactions | low | mitigate | `Poll()` every frame drains and releases other events | closed |
| T-02-20 | Tampering | `loop_report.py` parsing malformed input | low | accept | developer tool, stdlib only, no eval/exec/subprocess | closed |
| T-02-21 | Repudiation | defaults without evidence | medium | mitigate | `docs/loop-closing-diagnosis.md` (commands, per-run tables, decisions) | closed |
| T-02-22 | Tampering | defaults fitted on a corrupted map | high | mitigate | all dry-run logs: 0 corrections, 0 merges applied | closed |
| T-02-23 | Denial of service | defaults reject every true return | medium | mitigate | drift defaults pinned and exercised; corridor1: no true loop lost to the gates (mono start-room return corrected in 4 of 4 detections). Synthetic runs turn the share bar and observation minimum off by user decision 2026-11-05 | closed |
| T-02-24 | Tampering | defaults let a look-alike through | high | mitigate | `DefaultsRejectDisplacedLookAlike`, `DefaultsRejectOppositeRegionByDrift`; corridor1: no look-alike corrected in 10 runs | closed |
| T-02-25 | Repudiation | a bar loosened to pass a flaky test | low | mitigate | 1.5x bar unchanged; per-seed numbers and the 1.25 miss recorded (user decision 2026-11-06) | closed |
| T-02-26 | Repudiation | acceptance from a subset of runs | medium | mitigate | all 10 runs reported symptom first; stereo start-room non-detection stated (user ruling 2026-11-06) | closed |
| T-02-27 | Tampering | runs disturbed by other load | low | mitigate | `busy_check` before every run; `cmd.txt` | closed |
| T-02-28 | Tampering | 0.9 binding reading `TrackingLost` by value | high | mitigate | version 0.10.0, SOVERSION 0.10, DESIGN row naming the 5 → 7 shift, voyah_jni message in 02-13 SUMMARY | closed |
| T-02-29 | Elevation of privilege | unreviewed merge to master | medium | mitigate | HEAD only on `feat/phase2-loop-rejection`; nothing pushed; merge waits for the user's "merge and push" | closed |
| T-02-SC (×13) | Tampering | npm/pip/cargo/conan installs | low | accept | no dependency added; only the 0.9.2 → 0.10.0 version bump in `conanfile.py` / `CMakeLists.txt` | closed |

*Status: open · closed · open — below high threshold (non-blocking)*
*Severity: critical > high > medium > low — only open threats at or above workflow.security_block_on count toward threats_open*
*Disposition: mitigate (implementation required) · accept (documented risk) · transfer (third-party)*

---

## Accepted Risks Log

| Risk ID | Threat Ref | Rationale | Accepted By | Date |
|---------|------------|-----------|-------------|------|
| AR-02-01 | T-02-06 | Rejection events are plain data inside one process; the receiver validates them | plan 02-02 threat model | 2026-10-27 |
| AR-02-02 | T-02-05 | Loop closing is opt-in; repeated publication is bounded by the rejection memories | plan 02-03 threat model | 2026-10-27 |
| AR-02-03 | T-02-13 | `dry_run` is a measurement flag, off by default and pinned | plan 02-05 threat model | 2026-10-27 |
| AR-02-04 | T-02-17 | Candidate records expose only internal ids and residuals, no pointers | plan 02-07 threat model (DEC-2026-10-10-9) | 2026-10-27 |
| AR-02-05 | T-02-20 | `loop_report.py` reads only the developer's own outputs | plan 02-08 threat model | 2026-10-27 |
| AR-02-06 | T-02-SC | No dependency added in the phase | plans 02-01..02-13 threat models | 2026-10-27 |

*Accepted risks do not resurface in future audit runs.*

---

## Security Audit Trail

| Audit Date | Threats Total | Closed | Open | Run By |
|------------|---------------|--------|------|--------|
| 2026-11-06 | 43 | 43 | 0 | gsd-security-auditor (ASVS L1, HEAD 51f5134) |

Notes: T-02-07 does not check that `query_frame` exists in the query map; a hostile value only keys a
suppression entry bounded by `max_rejected_regions` (no action). The stereo start-room return is never
detected (place recogniser, `docs/TODO.md`): a detection limit, not caused by the gates.

---

## Sign-Off

- [x] All threats have a disposition (mitigate / accept / transfer)
- [x] Accepted risks documented in Accepted Risks Log
- [x] `threats_open: 0` confirmed
- [x] `status: verified` set in frontmatter

**Approval:** verified 2026-11-06
