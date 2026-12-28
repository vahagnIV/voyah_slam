# TODO

Concrete pending work. Reasoning and background live in `docs/DESIGN.md`
(referenced as "OQ n" = Open Question n). Remove items when done; add new ones
as soon as they come up.

## Performance

- [ ] **Stereo feed is still ~3 ms over the period:** load 22 ms (two PNG decodes in
      sequence in `LoadBinocular`) + extract 30 ms (left and right in parallel), so
      `binocular_full_slam --rate=1` feeds 1200 frames in 64 s for 60 s of video (the
      Tracker keeps up since the `Distance` fix, DESIGN "Descriptor distance"). Decode
      left and right in parallel too.
- [ ] Benchmark on TUM-VI **512×512** (`dataset-corridor1_512_16`, being
      downloaded) — the resolution ORB-SLAM3's configs and timings use.
- [ ] Optionally build ORB-SLAM3 against OpenCV 5.1 with `REGISTER_TIMES` and
      run it on the 512 dataset as a reference.
- [ ] `check` / `check_all` build only test binaries, so an app-only build break
      (examples) is not caught before a merge; add the apps as dependencies of
      `check_all` or build `all` before merging (restructure final review,
      2026-10-07). The "Library layout" block sits under DESIGN §7 "Coding
      Conventions"; give it its own section.
- [ ] **Debug-tree apps still replace about 75 library functions with their
      `-O0` copies** (found 2026-10-14 with the `MapFollower` regression,
      DESIGN §4 "Map Follower"; older than R2: after that fix the set is a
      subset of 5079f94's). The apps build at `-O0`, the libraries at `-O2`,
      and the linker takes every inline or template function both
      instantiate from the app object, which is first on the link line
      (Eigen `Matrix3d` products and 3×3 inverse, `RigidTransformation::Inverse()`,
      `shared_ptr` release, `aligned_malloc`, ...). Binocular, 40 frames: no
      measurable effect (39 of 40 tracked, app at `-O0` or `-O2`). Monocular,
      200 frames: 13 and 13 Frames with the app at `-O0` against 16, 16 and 17
      with the same source at `-O2`; the Tracker processes the same frames
      (780 `OptimizePose` lines each), so it is the Mapper. Few runs and
      timing-dependent: measure more before acting. Options:
      `voyah_optimize_target()` on the apps and the dataset reader (stepping
      through app code then needs `VOYAHSLAM_OPTIMIZE_TESTS=OFF`, as for the
      libraries), and keeping the libraries' hot loops off out-of-line
      template helpers (`MatchStereo` copies each right descriptor through
      Eigen's `call_dense_assignment_loop`; it could read the column in
      place). The same mechanism hits any consumer built with less
      optimization than the library (a Debug voyah_jni against a Release
      package); hidden visibility ("Library structure", symbol visibility)
      would help shared builds only.
- [ ] Map-quality final-review follow-ups (2026-10-07):
  - Long runs scale with point ids ever issued, not live points: fusion and
    culling make ids ~6× the live points, the Tracker scans all ids per frame.
    Estimate for 5000 stereo frames: ~140 MB and ~540k ids scanned per frame
    (see OQ 2); compact or index live points.
  - ~~BA outlier removal keeps a point with 1 observation (removes only at 0);
    Frame culling removes below 2. Align (ORB-SLAM3 removes < 2 in culling only).~~
    (done 2026-12-17, 0.12.2, branch `fix/single-observation-points`): one rule,
    `Mapper::DropIfUnderObserved`: a point goes when fewer than 2 weighted
    observations are left (a stereo-matched one counts 2), after local-BA and
    merge-weld outliers and Frame culling (DESIGN decisions log 2026-12-17).
  - An urgent event during T1 stops BA before its first iteration, yet T2 still
    republishes every unchanged pose and point; skip unchanged entries.
  - Test the Mapper's fallback when `reference_frame_id` names a culled Frame.
  - After a merge, `last_frame_` matches can hold one point on two features
    (ORB-SLAM3 too); dedupe.
  - Stale text: older DESIGN sections (initialization publication order,
    "Keyframes and Map Growth" fast pickup / viewer lines) and some TODO items
    still name `KeyFrameCreated` / `MapCreated` as current.
  - `tools/ate.py` ignores the camera–body lever arm (few cm).

## ORB extractor (OQ 21)

- [x] The pyramid is preallocated and reused per `Workspace` (done 2026-10-14,
      0.7.0, ownership audit #7); the blur buffers remain (EXTR-01).
- [ ] **EXTR-01 keeps the mask contract (Phase 3.1).** The rework below (FAST once per level)
      must keep the feature mask contract: the filter runs after the distribution and the
      result is the unmasked result minus the masked keypoints; re-run `OrbMaskTest.*` and
      `OrbExtractorGoldenTest.Corridor1AllZeroMaskEqualsNoMask`.
- [ ] Run FAST once per pyramid level (our bit-exact port of OpenCV's FAST,
      `features/fast.h`, since 2026-10-11, still called per cell); assign
      corners to cells (≥ 20 if any, else ≥ 7). Removes the blind strips at
      cell borders. Changes the extractor's output: re-record the golden
      digests (`VOYAHSLAM_RECORD_ORB_GOLDEN=1`).
- [ ] **Run the FAST NEON path on arm64** (`fast_neon.cpp`): it has only
      been compiled and run on x86-64 through SIMDe's NEON emulation (and,
      since 2026-10-11, cross-compiled by the Android package build). Build
      `voyah_algs_tests` (`FastTest.*`) for arm64 (Android NDK or an arm64
      Linux box), run it, and run `voyah_algs_dataset_tests`
      (`FastCorridor1Test`) there with the corridor1 frames; then time it with
      `fast_benchmark` against `cv::FAST` on the same device. Note: on arm64
      `cv::FAST` may go through `cv_hal_FAST` / `cv_hal_FASTv2` (e.g.
      KleidiCV); if so the live reference is that HAL, not `FAST_t`, and a
      bit-exactness mismatch may be the HAL's.
- [ ] Preallocate blur and pyramid buffers (no per-frame image allocations).
- [ ] Check border handling (ORB-SLAM3 pads levels by 19 px).
- [ ] Parallel left/right extraction for stereo.

## Feature mask (Phase 3.1, 2026-12-04)

- [ ] **Example-app mask input `--mask_dir`** (one PNG per frame, per camera): the apps pass no
      mask today; the library API is done (MASK-01). Deferred by the user on 2026-12-04.
- [ ] **Backfill or pre-filter at mask edges.** A masked best-of-node corner suppresses the
      weaker unmasked corners of its quadtree node, so unmasked area near a mask edge can lose
      its feature (DESIGN "Feature mask (Phase 3.1, MASK-01)"). Revisit if real use shows
      feature starvation at mask edges. Needs a user decision because it changes D-07's rule
      (the user declined budget redistribution).
- [ ] **Margin scaled by pyramid level.** A fixed level-0 `mask_margin` covers the descriptor
      patch of coarse levels only partly (about 15 x 1.2^L level-0 pixels at level L); a
      per-level margin would be a third mask option, so it would also force the options struct
      (DESIGN decisions log, "Mask API").
- [ ] **Early return in `ComputeDescriptors` when a level has no points** (output-neutral): a
      fully masked level still pays its whole-level Gaussian blur.
- [ ] **Image and mask arguments can be swapped silently** (review IN-01): the working image and
      the mask are both `TImageU8Gray`, so `DetectAndExtract(mask, n, image)` compiles. A
      distinct mask type (e.g. a thin `FeatureMask` wrapper) would catch it at compile time but
      changes the 0.11.1 API; revisit if it bites in real use.
- [ ] **Large `mask_margin` cost is unbounded** (review IN-02): the square-window scan reads up to
      (2M+1)^2 mask pixels per keypoint. Fine for margins of a few pixels; if large margins are
      needed, dilate the mask once per frame (app side or an integral image) instead.

## Dataset / preprocessing

- [ ] Contrast equalization (own CLAHE) as an app-side preprocessing step —
      ORB-SLAM3 applies CLAHE(3.0, 8×8) to every TUM-VI image.
- [ ] **Real-data run on EuRoC MH_01** (https://doi.org/10.3929/ethz-b-000690084),
      mono and stereo, with the Brown-Conrady model (added 2026-10-11, unit
      tests only so far; never run on EuRoC images). Check tracking, maps and
      ATE (`tools/ate.py`).

## Geometry

- [ ] Bearing vectors instead of z = 1 normalized points (full fisheye FOV);
      interim 85° cut-off in place. Decide with the Tracker design. (OQ 22)
- [ ] **5-point essential solver** (priority raised: narrow-FOV robustness; the
      8-point solver is ambiguous on narrow FOV and wide-FOV tests are used).
- [ ] Fix refinement inlier-set lock-in: least squares over the hard-thresholded
      (χ² 3.841), self-selected inlier set drops true inliers and keeps 2-3
      outlier levers (translation-direction error 3-10° on about half of the
      seeds; on the worst seeds the true E outscores the returned model). LM
      converges; more rounds or a looser re-collection threshold do not help.
      Remedy: robust-loss local optimization over all correspondences
      (Cauchy/Huber or a truncated-χ² loss matching the score; MSAC/MAGSAC-style
      LO). Bundle adjustment after initialization (done 2026-10-05) polishes the result but not the lock-in.
- [ ] Optional: run the H and E RANSACs in parallel.

## Initialization (monocular, 2026-10-04)

- [ ] Tuning on TUM-VI 512 (`dataset-corridor1_512_16`) after the Pangolin
      viewer, plus a per-frame "dropped by the 85° rule" statistic.
- [ ] Tuning: rescale to median depth 1 *before* the initialization BA (faster
      convergence than the current 5 + 40 iterations on the unscaled problem).
- [ ] Tuning: initialize later / require more parallax. The absolute accuracy of
      the initialization is noise-limited at the first accepted pair (synthetic
      seeds initialize at frame 3, baseline 0.15 vs depth 4-8; the ML optimum is
      0.3-2.7 degrees off), so BA cannot improve on it.

Smoke run note (2026-10-05, after the initialization bundle adjustment, same
dataset/flags, Release): mono still initializes at frame 121 (not at 120) with
73 points; debug line `Initialization BA: cost 25.37 -> 21.06 in 36 iterations,
0 outliers removed, 73 points survive`. Binocular (`--max-frames=20`) unchanged:
355 points. (The debug line needs `Logger::SetLevel(debug)`, which the apps do
not call; a temporary local change was used.)

Smoke run note (2026-10-04, `dataset-corridor1_1024_16`, ORB, Release,
`--rate=0 --max-frames=200`): mono initialized at about frame 121
(`Initializing -> Mapping (map 1, 2 keyframes, 73 points)`; 73 points is low,
tuning deferred). Binocular (`--max-frames=20`) initialized on the first frame
(`Initializing -> Mapping (map 1, 1 keyframes, 355 points)`); median point
depth 1.96 m (quartiles 1.50 / 2.13 m, range 0.25-9.50 m). The viewer run
(`--viewer`) completed without errors; no screenshot (X_GetImage failed on the
root window).

Smoke run note (2026-10-05, tracking, Release, apps at debug level,
`dataset-corridor1_1024_16`): binocular `--rate=0 --max-frames=200`: init on the
first frame (355 points), tracked all frames (198 local-map successes, median
189 inliers, range 38-243), no loss, 1 map. Monocular `--rate=0
--max-frames=400`: init at about frame 120, then repeated loss after 1-11
tracked frames (first loss after 2: `local map failed: 28 matches (11 new), 26
inliers (< 30)`), re-initialization each time, 8 maps (67-94 points each),
median 36 local-map inliers. Cause: the initialization map is small and never
grows (no keyframes yet, sub-project 2). `--viewer` screenshot capture failed
again (xwd/import on the Wayland session).

## Camera model (raw-pixel residuals, 2026-10-05)

See DESIGN "Camera Model and Raw-Pixel Residuals". Smoke run 2026-10-06
(Release, corridor1 1024, `--rate=0`): mono 400 frames 82 tracked / 18
re-initializations (19 maps, 62-109 points), gate 20: 137 / 14; stereo 200
frames, init on frame 1 with 358 points, no loss, median 232 inliers.

- [ ] Fallback note: a calibration-free angle-dependent noise allowance
      (σ · 1.5 · (1 + r²), window · (1 + r²); spike 2: within 0.6 % of the KB
      stretch up to 60°, 85 tracked frames / 99 with gate 20) for lenses
      without a distortion model. Not implemented.
- [ ] Keep features beyond 85° (bearing vectors on the ray side; residuals are
      already in raw pixels). (OQ 22)
- [ ] Tuning: the local-map inlier gate (30; 20 gives 137 vs 82 tracked mono
      frames) and the mono initial map size (62-109 points). Mono misses the
      ≤ 5 re-initializations criterion (18); see the init-acceptance item.
- [ ] Per-model camera classes (approach B, ORB-SLAM3 `GeometricCamera`), only
      if ever needed (e.g. several lens models in one rig).
- [ ] Behind-camera edges: g2o edges call `Camera::Project` before the depth
      check, violating its `z > 0` precondition (finite mirrored value; z == 0
      gives NaN). Check depth first.
- [ ] `Camera::Project` heap-allocates (dynamic 3×1 for `Distort`) per call in
      the hot path (g2o edges, matchers); add an allocation-free path.
      `Unproject` also inverts K per call.
- [ ] Deduplicate the TUM-VI Kannala-Brandt test fixture (copied in 5–9
      test files) into `libs/test_support/support`.
- [ ] Validate K beyond finiteness (fx, fy > 0) in `OptimizePose`,
      `BundleAdjust` and `Camera`.
- [ ] Test that `BundleAdjust` uses each keyframe's own camera (keyframes with
      different focal lengths); today's BA tests share one K.
- [ ] Fisheye test pinning `MapInitializer`'s grid and `last_matched_` on
      `distorted_points()` (map_initializer.cpp); pinhole test helpers build
      the grid on `points()`.
- [ ] Init acceptance in raw pixels: the raw-px init matcher (window 100 px,
      effectively wider in the periphery) accepts many adjacent-frame pairs
      (19 maps vs 6 with the undistorted-px matcher; 11 adjacent-frame inits
      tracked ~2.5 frames). Consider a minimum reference age / parallax or an
      init-quality check before accepting.
- [ ] Instrument first-frame map deaths: three adjacent-frame maps (smoke run
      2026-10-06, ≈ frames 311–318) found 39–47 zero-motion matches but
      `OptimizePose` round 0 kept 0–1 inliers. Log the frame gap to keyframe 2
      and the per-match reprojection error at the predicted pose.
- [ ] Viewer: `ProjectToImage` (`vizualization/include/voyahviz/keypoint_drawing.h`)
      recomputes raw pixels as K·Distort(normalized); draw
      `distorted_points()` directly, drop the separate distortion-model
      argument and the stale "use ProjectToImage()" comment.
- [ ] Test `Camera::ProjectJacobian` exactly on the optical axis
      (Xc = (0, 0, z) → K₂ₓ₂·[1/z, 0, 0; 0, 1/z, 0]).
- [ ] Tests under `libs/common/tests/geometry` for the moved distortion models still use
      namespace `test::features`; rename to `test::geometry`.
- [ ] **`rational_polynomial`** distortion (OpenCV 8 coefficients
      `[k1, k2, p1, p2, k3, k4, k5, k6]`, ROS name): extend Brown-Conrady with
      the radial denominator (1 + k4r² + k5r⁴ + k6r⁶) and accept 8 coefficients
      in the reader.
- [ ] Failed undistortion is silent: `DistortionModel::Undistort` leaves a
      non-invertible point unchanged (Brown-Conrady, Kannala-Brandt) and no
      caller (`MonocularMeasurement`, `Camera::Unproject`) can tell. Consider a
      validity mask and dropping such features in `MonocularMeasurement`.
- [ ] The 85° drop (`MonocularMeasurement::DropFeaturesBeyondMaxRayAngle`)
      assumes the distorted radius grows monotonically with the ray angle.
      Brown-Conrady is not radially symmetric (p1, p2) and folds for some
      coefficients (k1 < 0, small k2): Distort(tan 85°) can land anywhere, so
      the test may keep or drop the wrong features. Harmless for EuRoC (no
      feature is near 85°); a per-model "valid region" would be cleaner.
- [ ] `optimization::StereoCameras` holds the right `Camera` by value, so
      `OptimizeMatchedPose` copies it (one shared_ptr increment / decrement of
      the distortion model) per stereo pose optimization, 2 per tracked frame.
      Unmeasurable today (2026-10-12 decisions row); if it ever shows, pass the
      right camera by reference.

## Stereo (2026-10-04)

- [ ] Epipolar-guided stereo search (optimization of the brute-force matcher).
- [ ] Tuning on TUM-VI 512, including the ~17 m stereo depth cap implied by
      `max_parallax_cos` 0.99998 at the 0.11 m baseline (ORB-SLAM3's KB
      `TriangulateMatches` uses 0.9998, about 1.15 degrees / 5.5 m cap).
- [ ] Tests to add (deferred review findings): stereo observation depth and
      right index are not read back by any test (add when a consumer exists);
      the initializer path for an unmatched measurement.
- [ ] Matcher: the one-to-one drop loses a valid second candidate (ORB-SLAM3
      behaviour); consider second-chance matching.

## Map & events

- [x] ~~**Reference distance is never refreshed** (found 2026-12-13, Phase 3.2
      research)~~ (done 2026-12-14, 0.12.0, branch `fix/reference-distance`): the
      Mapper recomputes `PointReference::distance` wherever it recomputes the
      normal (`Mapper::UpdateNormalAndDistance`) and when a reference moves, and
      sends it in `MapTransaction` (`new_distances`, `updated_distances`);
      replicas take the sent value and never compute it (D-18). corridor1 mono
      and stereo with loop closing: no regression (DESIGN "Package version 0.12.0").

- [ ] `MapPointStorage` growth (OQ 2): ids are append-only (removal only marks
      a point dead), so storage grows with every point ever created in a map;
      decide whether/when to compact (a compaction would need an id remap
      event for the replicas).
- [x] ~~Size event pools per event type (OQ 14)~~ (obsolete 2026-10-13, 0.4.0):
      the pools are deleted by ownership audit #3 (events are `make_shared`).
- [ ] **ASan runs abort in g2o (pre-existing, 2026-10-12):** "attempting
      free on address which was not malloc()-ed" from `g2o::Solver::~Solver`
      (e.g. via `OptimizePose`). An ODR mix: Eigen 3.4 disables
      `EIGEN_GLIBC_MALLOC_ALREADY_ALIGNED` under `__SANITIZE_ADDRESS__`, so our
      ASan-compiled code uses Eigen's `handmade_aligned_malloc` while the
      non-ASan g2o frees with its own `aligned_free` (plain `free`), or vice
      versa. Fix: build g2o with `-fsanitize=address` for ASan runs, or define
      `EIGEN_MALLOC_ALREADY_ALIGNED=0` consistently (ours and g2o) in that
      configuration.
- [ ] **Lossy delivery for display-only observers** (EVT-01, deferred
      2026-10-12, ownership audit item 4). Since 0.4.0 a stuck async observer
      makes its own inbox grow (events are `shared_ptr`s; nothing is dropped;
      the inbox logs a "consumer is behind" warning at 1024 events and at each
      doubling), so a viewer stalled for minutes holds memory proportional to
      the backlog. Give
      observers a delivery mode, e.g. `AddObserver(o, Delivery::Lossy)` with a
      bounded queue that drops (and releases) the oldest events, for consumers
      that only display. Never for `MapTransaction` replicas or the Mapper's
      `FrameTracked` input.
- [x] ~~Ownership audit item 4: pool exhaustion aborts the process~~ (done
      2026-10-12, 0.3.0): `ObjectPool::Create()` grew on overflow (logged,
      counted); Tracker / Mapper pool sizes were options. The pools were then
      deleted by #3 (0.4.0). See DESIGN §6.1 and the decisions log.
- [ ] Immutable shared measurement in events (`shared_ptr<const>`):
      `FrameTracked`, `MapTransaction` and `InitializationMeasurement` copy
      the measurement (about 80 KB per frame).

## Threads

- [ ] Tracker measurement policy (OQ 19).
- [ ] `Tracker::Stop()` leaves still-queued measurements in the queue: they are
      processed after a restart, or destroyed with the Tracker. Decide whether
      Stop() should drain or discard them together with the measurement
      policy. (OQ 19)
- [ ] **Future (not now): mixed mono/stereo sessions.** Mono and stereo
      measurements may arrive in one session; Mapper and Tracker behaviour
      depends on the sequence (mono then mono: today's two-view init; mono
      then stereo, stereo then mono, …: to be designed). Keep both
      observation storages and per-keyframe measurement types to allow it.
- [ ] Derive `TrackerOptions::level_scale` and `ProjectionMatcherOptions`
      `level_scale`/`max_level` from the feature extractor instead of keeping
      them in sync by hand.
- [ ] BoW-less fallback limitation: without a vocabulary a wide-window (x4)
      zero-motion projection search is the only fallback (no
      `TrackReferenceKeyFrame`, no relocalization); it recovers only small
      motion.
- [ ] Local-map search: add ORB-SLAM3's scale-invariance distance check (now
      only the predicted level is clamped).
- [ ] Debug `OptimizePose` costs about 0.5 s per call with about 500 stereo
      edges (Release is fine): profile.
- [ ] Stereo tracking test margin: 1.79 cm error against the 2 cm bound.
- [ ] Tracking test helpers assume 2 (mono) / 1 (stereo) keyframes per map
      (`ExpectPositionsNearTruth` in `slam_test.cpp`); the end-to-end tests
      that use it stop before the Mapper adds a Frame. Use the first keyframes
      for the alignment (as `MaxCentreError` does).
- [ ] A newer `MapCreated` while `Tracking` leaves an empty `last_frame_`
      (unreachable today); handle before multi-map / relocalization.
- [ ] Mono translation accuracy at default init (about 10 % at 1 deg parallax,
      decision T): tuning.

## Keyframes and map growth (sub-project 2, 2026-10-06)

Spec `docs/superpowers/specs/2026-10-06-keyframes-design.md`; DESIGN
"Keyframes and Map Growth" (smoke table there).

- [ ] **Stereo loss at fast rotation (smoke 2026-10-07):** frame ~360 of
      corridor1 (mocap 120-170 deg/s): motion model 17 matches (< 20), zero
      motion 6 inliers. Since 2026-10-08, with a vocabulary, reference-Frame
      tracking runs next and a loss relocalizes into the same map; without a
      vocabulary the rotation is still uncovered by the zero-motion fallback.
- [ ] Faiss vs DBoW2/FBoW spike for place recognition (sub-project 4).
      Roadmap step 2 ported DBoW2 (see "Bag of words" below); revisit only
      if its recall or speed falls short in relocalization / loop detection.
- [ ] ORB-SLAM3's busy-Mapper branch of the Frame rule (interruptible local BA
      is done; a Mapper pass now takes about 250 ms, so drain-to-latest skips
      about 40 % of the `FrameTracked` on corridor1).
- [ ] The 80-Frame local-map cap can drop the only K1 Frame of a matched
      point, hiding it from the local points (`visible ⊇ matched` corner
      case): always include matched points in the mask.
- [ ] The replica feeds a `KeyFrameCreated` Frame's own observations into
      covisibility unvalidated (out-of-range id → huge resize, duplicate →
      index disagreement); added observations are checked against
      `positions_.size()`, not `IsAlive`; a re-sent `frame_id` leaves stale
      covisibility.
- [ ] Triangulation filter tests missing: rotation histogram, one-to-one,
      `th_low`, ratio test, positive depth (no test fails if the z > 0 check
      is removed), stereo fallback with the depth on side b, the
      neighbour-skip rules (deleting either passes), at most one new point per
      new-Frame feature across neighbours; the fisheye test cannot tell the
      Ruling F band from the old one.
- [ ] Slow Mapper tests: about 5 s each in Debug (they start from a mono
      initialization); share a fixture or a pre-built map.
- [ ] Smaller review leftovers: `ShouldCreateFrame` one-sided boundary tests;
      `MeanViewingDirection` returns zero on empty / cancelling input;
      `CreateFrame` feature index check is assert-only and one feature paired
      with two points is not rejected; `LeftOf` / `TimestampOf` duplicated in
      `tracker.cpp` and `mapper.cpp`; `DrainsToLatest` does not assert that the
      newest was evaluated, the reference fallback and covisibility clear are
      untested; `PublishFrameTracked` copies instead of moving vectors; the
      viewer's local-Frame lookup is O(K·L).
- [ ] Replica / covisibility test gaps (Task 1 review): `tracker_test`
      compares only the count of `observed_points`; the atomic-apply test does
      not check updated-before-Frame order or point 3's distance; test helpers
      create featureless carrier Frames (use Frames with real features).
- [ ] Triangulation nits: the `TriangulationView` measurement pointer
      defaults to `nullptr`; `PixelChi2` is reached through `features::detail`
      (make it a public helper); add an early-out before the geometry checks;
      drop the `asin` in the epipolar test (compare sines).
- [ ] `Mapper` constructor: dead copy of the initializer options inside
      `options_` (remove).
- [ ] Map-growth test gaps (Task 5 review): the replica's point reference
      level / distance are not checked; `StereoClosePointsFromDepth` lacks
      `ExpectReplicaConsistent`; the Mapper's storage for new points is not
      checked directly.
- [ ] `Mapper::FeaturesWithPoints` counts features of dead points as taken
      (filter by `IsAlive`).
- [ ] The local-map merge test reuses a new-point start id (violates
      append-only ids inside the test); local-map tests were RED only at
      compile time.
- [ ] `SceneState` test `KeyFrameCreatedAppliesUpdatedPoints` had no RED run.
- [ ] `SlamTest.*MapGrowsWhileLeavingInitialView` do not assert that the last
      frames share no point with the first view; their 120 s waits equal the
      ctest timeout.
- [ ] Final-review follow-ups (2026-10-07):
  - Comments at `tracking/local_map.h` (`ReferenceFrame`) and `tracker.h`
    say the reference Frame is chosen among K1 / local Frames; Ruling L
    chooses among all observing Frames. Fix the comments.
  - No test that the replica and the Mapper agree after a map switch
    (removing either `covisibility_.Clear()` fails nothing).
  - The zero-motion fallback re-centres on the last pose with a 28 px window,
    which cannot cover 6–8° per frame; the stereo loss in fast rotation
    (corridor1 ~frame 360) needs a rotation-aware fallback. Reference-Frame
    tracking exists since 2026-10-08 but only with a vocabulary.

## Bag of words (roadmap step 2, 2026-10-07)

Spec `docs/superpowers/specs/2026-10-07-bow-design.md`; DESIGN "Bag of Words"
(smoke table there). Triangulation matching cost is solved there
(`SearchByBoW`: 26–28× faster per Frame mono, 39× stereo).

- [ ] **`SearchForTriangulation` ratio test:** it applies a 0.6
      best/second-best ratio test that ORB-SLAM3's `SearchForTriangulation`
      does not. Predates the BoW branch; with BoW it often passes trivially
      because only one candidate is left. (The stereo drift it was to be
      evaluated with is fixed: the motion-model gate, 2026-10-08.)
- [ ] **Extra stereo BoW run lost tracking at frame 325** (fast rotation, the
      known weakness below; runs without the vocabulary dip to 38 / 52 inliers
      at frames 325 / 355). The 2026-10-07 spike traced it to 10–29-inlier
      motion-model poses; the motion-model gate (2026-10-08) removed it in
      every run since, and a loss there would now relocalize. Close after a
      few more stereo runs without a loss.

- [ ] **Vocabulary training** (out of scope of step 2): our own k-majority
      tree builder, so we do not depend on ORB-SLAM3's `ORBvoc.txt`, and a
      vocabulary for other extractors.
- [ ] **`ORBvoc.txt` licence** (deferred, user decision): the file is used
      as is on the user's PC and never committed. It comes from the ORB-SLAM3
      repository (GPLv3), which matches the package licence (GPL-3.0-or-later,
      2026-12-03), but its own terms are not stated; settle them before
      shipping it, or train our own (item above). DBoW2's notice is now kept
      in the port (`bow/vocabulary.h`, `vocabulary_io.cpp`).
- [ ] **Licence follow-ups (GPL-3.0-or-later chosen 2026-12-03, DESIGN
      decisions log):**
      - DBoW2's clause 3 ("the original author must be notified of any
        redistribution") is an extra condition on top of the GPL: notify
        Dorian Gálvez-López before the first distribution, or replace the
        port with our own vocabulary code.
      - Audit the SLAM pipeline (tracker, mapper, matchers, loop closing,
        estimators) and the code ported from slamlab2 for code translated from
        ORB-SLAM3 and add its notice where found; so far only the ORB
        extractor carries it.
      - Lambda Twist P3P (`geometry/pnp.cpp`) follows the authors' reference
        for the cubic root: check whether code was taken from it and keep its
        notice if so.
      - Confirm who owns the slamlab2 code that was ported (a second
        contributor has commits there, in the mapper / BA / controllers).
      - Optional: SPDX `GPL-3.0-or-later` lines in the file headers.
- [ ] **Phantom node vs ORB-SLAM3** (ruling D): DBoW2 turns the empty read
      after `ORBvoc.txt`'s trailing newline into a phantom leaf (971 815 words
      vs our 971 814; uninitialised values, UB). A feature DBoW2 drops at that
      node (word weight 0) gets a real sibling's word with us. Ours is the
      correct tree; remember it when comparing word ids or scores with
      ORB-SLAM3 output.
- [ ] ORB `Distance` returns `uint8_t`: a 256-bit difference (all bits
      differ) wraps to 0, so a vocabulary descent or a matcher could take the
      farthest candidate for the closest. Not seen on the DBoW2 fixture (no
      child distance of 256). Widen the return type.
- [ ] Mono smoke with BoW (2026-10-07): triangulation finds fewer matches per
      pair at the start of a map (291 vs 365 new points for the first Frame),
      so `ref_points` grows slower and both runs created no Frame for 27
      frames (dataset 136–163; at most 11 without BoW). Tracking was unaffected
      (inliers 410–450). Watch it; ORB-SLAM3 also triangulates via BoW.
- [ ] Deferred review minors:
  - `LoadBinary` reads through `istreambuf_iterator` (byte-wise; 0.13 s for
    ORBvoc, fine); a bulk read or mmap if it ever matters.
  - No NaN / inf check on float descriptors in the loaders (only ORB has a
    vocabulary today).
  - Vocabulary tests: none for a leaf with depth between `L − levels_up` and
    `L`; two tests do not assert `offsets`.
  - `RotatedOffsetsAreRounded`'s 512-point loop is partly self-referential;
    only the (5, 9) case pins the rounding.
  - The DBoW2 reference programs are described in
    `tools/dbow2_reference/README.md` only, not committed; the fixture is
    144 KB (planned about 100 KB).
  - `SearchByBoW` tests: none pins the ratio test among shared-node
    candidates or the fallback with only one FeatureVector pointer; no debug
    assert that FeatureVector indices are below the feature counts; the
    "subset of brute force" test name overstates (ruling F: holds for its
    scene only).
  - Mapper BoW tests: no stereo BoW test; the FeatureVector and `levels_up`
    are asserted only indirectly; `MapperBowRun` is a hand-driven gtest
    fixture subclass.

## Loop closing (roadmap step 4a+4b, 2026-10-09)

Spec `docs/superpowers/specs/2026-10-09-loop-closing-design.md`; DESIGN
"Loop Closing" (smoke table there).

- [ ] **Loop closing is opt-in and off by default** (user decision
      2026-10-10) until the same-heading look-alikes are rejected: see "TUM-VI
      tuning (roadmap step 6)" below.
- [ ] **The normal gate blocks true loops once the map is rotated.** It
      compares normals in map coordinates. After a same-heading false loop
      is corrected, the two ends of the map are rotated against each other,
      and the gate then rejects the true return: stereo run 1 of the
      2026-10-09 smoke rejected 178 return candidates 0.1–1.0 m apart at
      0.54–1.00, and mono run 1 rejected 70. Before such a correction it
      rejected no true loop in any run. Large mono rotation drift would do
      the same. Comparing the normals through the hypothesized Sim3
      measures something else, so this is not a fix in itself; decide
      together with the same-heading item above.
- [ ] **Re-run ThreadSanitizer after every loop-closing or global-BA
      change.** Last run 2026-10-10, global BA (Tasks 2 and 4):
      `voyah_slam_tests` (217) and `voyah_integration_tests` (18) with no
      warnings.
- [ ] **Mono scale after corrections:** mono loops carry extreme scales after
      wrong corrections (0.314–1.774 in the 2026-10-09 smoke). Revisit once
      wrong loops are rejected.
- [ ] **Single loop connection:** in corridor maps most corrections had only
      the query–match loop connection (other new links share < 100 points,
      ORB's `minFeat`), so the essential graph pulls the loop through one
      edge. ORB-SLAM3 behaves the same and relies on global BA (4c, done
      2026-10-10: DESIGN "Global BA").
- [ ] **Merge weld cost (step 5):** `WeldWindows` optimizes every point the
      two windows observe with up to 50 Frames and cannot be interrupted
      (ORB passes a stop flag that is never set). Corridor1 (2026-10-11
      smoke): 202–247 ms per merge (windows 25–30 / 26 Frames); a local BA
      or a `FrameTracked` waits that long. Make it interruptible if merges
      on larger windows take longer.
- [x] **Hypothesis-independent check for merges (step 6):** the normal gate
      is not applied to merges (ruling 2026-10-10: the two maps' worlds are
      related only by the merge hypothesis), so false-merge protection is
      weaker than for loops. Candidates: a gravity / up-direction
      consistency check (needs an IMU or a level prior), or verify-before-
      publish (e.g. track the query's next Frames in the match map before
      the merge is applied). Phase 2: the shared verify-before-publish check
      (outlier share over the two windows on a work copy) exists for loops
      since plan 02-03 (`LoopCorrectionOptions::max_outlier_share`,
      `LoopRejected`); verify-before-publish for merges is implemented
      (plan 02-05, on copies of both maps, gated on the weld's own outlier
      share); ticked when the merge smoke of plan 02-12 shows no false merge.
      **Ticked (plan 02-12, 2026-11-06):** the merge smoke (2 mono + 2 stereo,
      `--drop_frames 1500:1700`) applied 4 merges, all class true (ref
      0.63-0.88 m, weld share 0.0012-0.0020 against the bar 0.13); no false
      merge. The residual risk, a look-alike FIRST merge, stays in its own item
      below (none was seen, none is protected).
- [x] **`BundleAdjust` aborts when the plain stage keeps only edges of fixed
      Frames (found in plan 02-05):** a merge whose point pairs are all wrong
      makes the robust stage deactivate every edge of the free window, and g2o
      asserts (`_sizePoses > 0`, Debug; undefined in Release) in `WeldWindows`.
      Pre-existing. Fix idea: `run_pass` returns false when no level-0 edge
      touches a free pose, so the weld reports "BA failed" and the merge is
      dropped as `EvaluationFailed`; needs a `BundleAdjustTest`.
      **Done in plan 02-10** (user decision 2026-11-03): `run_pass` returns
      false when no level-0 edge touches a free pose;
      `BundleAdjustTest.AllPairsWrongOfTheFreeKeyframeFailsInsteadOfAborting`
      and `AllKeyframesFixedFailsWhenOptimizing`. No Mapper-level test: a merge
      with every pair wrong on a far-off similarity was still welded.
- [x] **Retry `TooFewObservations`, keep remembering `EvaluationFailed`
      (user decision 2026-11-03, plan 02-09; done in plan 02-10):** before it,
      the LoopCloser remembers `EvaluationFailed` and `TooFewObservations`
      rejections like `OutlierShare` ones (only `DryRun` is ignored), and the
      Mapper's recently-rejected guard does the same. Change: a
      `TooFewObservations` rejection must NOT be remembered by the LoopCloser
      and the Mapper's guard must not skip its repeats (the window grows with
      the map, so a thin window is transient); `EvaluationFailed` stays
      remembered. No attempt in any dry run was thin (smallest 4878
      observations), so the change is unmeasured on data.
- [ ] **`EvaluationFailed` is remembered permanently (phase 2 code review
      WR-01, 2026-11-06):** the reviewer's point: `EvaluationFailed` (no
      observations, `BundleAdjust` failed, a non-finite result, or the weld BA
      not running) says as little about the place as `TooFewObservations`, so
      a transient numerical failure suppresses the query neighbourhood against
      that match window and a true loop is not retried; the new
      `any_free_pose` guard in `BundleAdjust` makes a failed merge weld a
      reachable path. The user's decision of 2026-11-03 (above) keeps it
      remembered, so no code change. Revisit if a true loop is ever seen
      suppressed after an `EvaluationFailed` (treat it like
      `TooFewObservations` in `mapper_loop.cpp`, `mapper_merge.cpp` and
      `LoopCloser::OnLoopRejected`, and update the comments in `mapper.h` and
      `loop_closer.h`).
- [ ] **The two `num_covisibles` options must stay equal (phase 2 code
      review IN-02, 2026-11-06):** `Mapper` (`LoopCorrectionOptions::
      num_covisibles`, the `RecentRejection` window) and `LoopCloser`
      (`LoopCloserOptions::num_covisibles`, `WindowOf`) each own one, both 10.
      The Mapper's repeat guard and the LoopCloser's suppression describe the
      same Frames only while they are equal; an app that changes one makes
      them silently disagree. Note the coupling in both option comments, or
      derive one from the other in the `Slam` constructor, and add a test that
      the defaults are equal.
- [ ] **Work-copy cost grows with the map (plan 02-03, D-06 note):** a loop
      correction runs on a copy of the active `MapState`. Corridor1 stereo
      (2026-10-28): 15.9-47.5 ms for 36 k-97 k points (Frames 729-2064), at
      most 5.8 % of its correction, but the peak RSS doubled (2.94 GB against
      1.46-1.49 GB without loop closing; the run included false corrections).
      An undo journal of the edited Frames and points is the fallback if maps
      grow (D-06 note). Plan 02-09 dry runs (2026-10-28 / 11-03): copy at most 53
      ms, peak RSS 1.2x-1.7x of the no-loop-closing baseline; user decision
      2026-11-03: keep the work copy, the journal is the fallback if Android
      (`voyah_jni`) memory matters.
- [ ] **Revisit a translation floor if short true loops are ever seen
      rejected (plan 02-09 decision 2026-11-03):** the translation drift
      bound is the pure rate 0.05 x path in both modes (floor 0). The
      shortest true paths measured are 19.5 map units (mono) and 4.95 m
      (stereo), where true translation / path is still far below 0.05, so the
      data cannot say whether a floor is needed. Plan 02-12 (2026-11-06) saw a
      shorter one accepted: mono 2026->1930, path 2.90 map units, translation /
      path 0.007 (7x under the bar). If a short true loop is
      rejected by the translation bound, add a floor (the fitted option (b) of
      `docs/loop-closing-diagnosis.md` section 5.1 was 12 median Frame
      spacings).
- [ ] **A look-alike FIRST merge has no measured protection beyond the visual
      gates (plan 02-09):** the weld share is gated at 0.13, but no merge
      share separated the four look-alike merges (weld 0.0067-0.0185) from the
      true ones (0.0013-0.0437); a weld has a free similarity, so two
      look-alike windows align cleanly. In both merge dry runs the first
      merge was a true one, so a false first merge was never seen. See
      "Hypothesis-independent check for merges" above for the candidate
      checks.
- [ ] **Start room return: stereo never detected, mono in 2 of 3 runs (plan
      02-09):** in both stereo dry runs every candidate of the return (35
      records, 50-91 BoW matches) stops at RANSAC; in mono runs 1 and 2 four
      candidates each get through, in run 3 none of 64 does. This is a place
      recogniser limit, not a Phase 2 gate. Plan 02-12 cannot show a corrected
      stereo start room return, and the mono one only when it is detected.
      **Plan 02-12 (2026-11-06):** stereo not detected in 5 of 5 runs; mono
      detected and corrected in 4 of 5 runs (accept 3 of 3, merge 1 of 2).
- [ ] **Suppression erases rejected candidates after the N-best cut (phase 2
      code review WR-02, 2026-11-06):** `DetectNBestCandidates` truncates the
      shortlist to the best few groups, then `LoopCloser`'s `Suppress` erases
      the candidates inside rejected regions with no backfill. A persistent
      look-alike therefore takes a top-N slot on every query, and a true place
      ranked just below it is not verified at that query (ORB-SLAM3 keeps 3
      slots; a rejected window is 11 Frames). Needs measuring before any
      change: count, per query in the held-out and acceptance runs, how often
      a suppressed candidate sat inside the cut and what ranked next. Possibly
      related to the stereo start room return never being detected (item
      above). Fix idea: pass the suppression predicate into
      `DetectNBestCandidates` (exclude rejected windows before grouping and
      truncation), or request extra candidates and truncate after suppression.
- [ ] **Thin mono margins of the chosen defaults (plan 02-09, third mono
      run):** outlier share bar 0.13 sits 1.19x above the largest true share
      (0.1089) and 1.29x below the smallest false; the scale guard 0.25 sits
      1.29x above the largest true `|log s|` (0.194); the rotation bound 5
      degrees 2.84x above the largest true (1.76). Check in the plan 02-12
      acceptance runs that no true return is dropped by them
      (`docs/loop-closing-diagnosis.md` section 7).
      **Checked in plan 02-12 (2026-11-06, 5 mono runs, mono scale guard now
      0.5):** no true return dropped; largest accepted share 0.0610 (2.1x
      under 0.13), largest true `|log s|` 0.1109 (4.5x), rotation 1.09 degrees
      (4.6x). Stays open: the dry runs' true share tail (0.1089) did not recur
      in these runs, but only 5 mono runs support it.
- [ ] **The full_slam apps drop the Tracker's backlog at the end of the input
      (held-out runs, 2026-11-05):** magistrale1 stereo (dry run, `--rate=0`)
      fed all 15447 frames but the Tracker had handled 8161 (408 s of 772 s)
      when the app stopped; the rest was dropped without a warning, so the
      trajectory silently ends mid-route. Drain the Tracker before `Stop()`,
      or at least report the unprocessed frames
      (`docs/loop-closing-diagnosis.md` section 8).
- [ ] **Stereo throughput on long sequences (held-out runs, 2026-11-05):**
      the stereo Tracker fell about 2x behind the input on magistrale1
      (128 k points, 55 dry-run verifications of about 2.7 s each in the
      Mapper). Measure where the time goes before tuning anything.
- [ ] **Outlier-share bar inside the spread of one revisit on far geometry
      (held-out runs, 2026-11-05):** on magistrale1 stereo one continuous
      revisit (walk at 194-253 s against 80-139 s) gave shares 0.02-0.25,
      18 of 54 attempts above 0.13. With correction on, the first attempt
      (0.06) would pass, so the bar costs retries there, not the loop. Whether
      that revisit is true is not known (no ground truth mid-route). Revisit
      the bar if plan 02-12 or later runs show a true return lost to it.
- [ ] **Thin mono merge scale margin (step 6):** `LoopCloserMergeTest`
      measured up to 1.34 % scale error against the 2 % bound (about 1.5x
      margin; the loop tests have about 3x).
- [ ] **Merge detection test gap (step 6):** a merge region confirmed by a query is
      not searched again in that query (ORB `bMergeDetectedInKF`); no test
      tells this from a re-search, since in the synthetic scene both give
      the same confirmations (mutation M7 of Task 4 survives).
- [ ] **Scale without IMU:** mono scale is corrected only at a loop (the
      essential graph spreads the loop's Sim3 scale over the graph, start
      included); between loops it drifts freely, and nothing makes the map
      metric. Visual-inertial (ORB-SLAM3's IMU initialization) is out of
      scope so far.
- [ ] **Point reference distances after a mono scale correction:** points
      moved by the correction keep their old min / max invariance distances
      (ORB-SLAM3 `UpdateNormalAndDepth` recomputes them), so scale-gated
      projections reject them until they are re-observed (Task 6 ruling).
- [ ] **The LoopCloser is not wired to `TrackingLost`** in `Slam` (it handles
      a final one if wired); a lost map's late loops are rejected by the
      Mapper's map-id check instead, after wasted detection work (Task 5
      ruling). Duplicate loops are not suppressed in the LoopCloser either;
      the Mapper ignores them. Since 2026-10-10 a repeat (a loop published
      at an epoch that already had one) has no priority, so it no longer
      stops a running local BA; a genuinely new loop found before the
      previous correction arrives (or after the Mapper rejected the previous
      one) also waits for the BA.
- [ ] **Dropped loop queries** (2026-10-10, final-review I1): beyond
      `max_query_backlog` (8) the oldest waiting queries are dropped, so a
      long-lagging LoopCloser misses detections (counted in
      `QueryStats::dropped`, logged once per backlog episode, summarised by
      `Stop()`). Per-query detection on the synthetic loop scenes: 4.5–9.3 ms
      mean, 26 ms max (Debug tree, `-O2`); corridor1 Release (2026-10-10):
      mono 55 / 133 ms (mean / max, under load), stereo 43.5 / 96.5 ms,
      none dropped. Keep reading `Stop()`'s line in the smoke runs.
- [ ] **ORB's match-window widening for sparse maps** (fewer than 10
      covisible Frames, `DetectAndReffineSim3FromLastKF`) is skipped: slightly
      fewer confirmations on sparse maps (Task 5 ruling).
- [ ] **Essential-graph weighting:** edges are identity-weighted Sim3s; in the
      Task 6 ring test the middle Frames' rotation error grew from 2.0° to
      3.2° under the correction. Revisit (weights by shared points, or
      ORB-SLAM3's information) if corridor or other loops show it.
- [ ] **Spanning-tree deviations from ORB-SLAM3** (Task 1 ruling B): a new
      Frame sharing no points takes the previous newest Frame as parent (ORB
      leaves none); re-parenting on a cull uses live shared-point counts with
      lower-id ties (ORB: cached weights >= 15).
- [ ] **Graph checks:** `CheckGraph` checks no acyclicity or single root; the
      replica's `SetParent` has no cycle guard; the initial-map
      `ConnectToParent` asserts the Frame is `keyframes_.back()` (true for at
      most two initial Frames).
- [ ] **`SearchBySim3Projection` / `SearchPointsBySim3` descriptors:** they use
      the observing feature's descriptor and level, not the map point's
      distinctive descriptor (the interface has none); lower projection
      counts than ORB-SLAM3 are possible (Task 3 ruling).
- [ ] **Matched pairs drop features without points** (`LoopDetected`
      `matched_points`): fewer pairs to fuse than ORB-SLAM3 (Task 5 M6).
- [ ] **Mono Tracker after a scale correction:** `last_frame_` follows its
      reference Frame, but its relative translation and the velocity stay in
      the old scale for one frame (Task 7 ruling).
- [ ] **The replica applies `map_epoch` unconditionally:** a stale epoch-0
      transaction after a correction would regress it; guard with max.
- [ ] **Deferred test gaps:** `LoopDetected` interrupting a running local BA
      (and a same-batch drain not stopping an earlier BA); the essential-graph
      failure path (publishes the rigid correction and the epoch);
      `IsValid` rejections and a newer map id without `new_map` in the
      LoopCloser; `CorrectionWhileRecentlyLost` passes without the Task 7
      code (pins behaviour only); `AnchorsBeforeCorrection` has no null
      check; `SolveSim3Ransac` does not guard a non-positive or infinite
      sigma; the `OptimizeSim3` finite-difference test uses a hand-written
      `exp(δ)∘S`, its FixScale test starts only at scale 1;
      `SearchBySim3Projection`'s depth-range and behind-camera gates are
      untested, and its radius is pinned only at level 0 and in x;
      `OptimizeSim3`'s `RejectsOutliers` uses only gross outliers;
      `SolveSim3Ransac`'s mirror-degenerate scenes peak at 11 of 20 inliers
      (Task 2); `OptimizeEssentialGraph` has no fix-scale-off test with a
      non-unit corrected loop connection, its end-to-start bar is easy (the
      RMS and step ratio carry it), and its 8 tests take about 2.4 s in
      Debug; the covisible-confirmation path of the normal gate has no test
      of its own (the candidate and refinement paths do).
- [ ] **`friend struct MapperTestAccess`** (`mapper.h`, Task 1): the first
      friend test seam in the codebase, carried to Task 6 and still there;
      replace it with the real `LoopDetected` path in the tests that use it.
- [ ] **`SlamTest.MonoClosesLoop` costs 14–25 s** (three seeds, each with and
      without loop closing, lock-step): the longest test in `check_all`.
      Natural mono drift is a random walk, so the scale part needs a seed
      range; a scene with a systematic mono scale drift would allow one seed.

## Global BA (roadmap step 4c, 2026-10-10)

Spec `docs/superpowers/specs/2026-10-10-global-ba-design.md`; DESIGN "Global
BA" (smoke table there).

- [ ] **Late joining:** a component that starts mid-run (a GlobalBA or
      LoopCloser switched on later, or a remote one) needs a full-map
      snapshot to build its replica. Today components exist from the start
      or not at all (user decision). Phase 3.2 gives late joining to the gRPC
      observer's clients only (a snapshot on connect); SLAM's own components
      are unchanged, so this stays open.
- [ ] **Serialization and a gRPC transport** for pluggable components: the
      events are plain data (`GlobalBAFinished`, `LoopDetected`,
      `MapTransaction`). **In progress, Phase 3.2 (2026-12-13):** the one-way
      gRPC observer (`voyah_grpc`, DESIGN "gRPC Event Observer") serializes
      the events to listeners; pluggable remote components that publish back
      into SLAM remain open.
- [ ] **Memory, about 1 MB per Frame:** stereo corridor1 peaked at 1.7 GB with
      1780 Frames and 113k points. The 2026-10-10 global-BA smoke measured
      2.28 / 2.33 GB without global BA (1649 / 1709 Frames, about 101k / 106k
      points) and **4.23 GB with it** (1758 Frames, 108k points); mono 1.51 /
      1.47 GB without and 2.24 / 2.38 GB with. Global BA adds another full
      replica plus the g2o problem of a full BA. Each replica holds every
      Frame's measurement; find what dominates (measurements, BoW,
      per-replica copies, the BA problem) before trimming. Since plan 03-03
      (Phase 3) the processes log RSS / peak marks (the heap figure was dropped, WR-01) at the GlobalBA's runs
      (start, setup, end) and at the Mapper's loop and merge work copies
      (`voyahslam::CurrentMemoryUsage()`).
      **Split measured 2026-11-19 (plan 03-05, DESIGN "Memory split with loop
      closing (Phase 3, M3)"):** full over baseline is +1623 MB mono (792 to
      2415) and +1474 MB stereo (1492 to 2965); the g2o problem of a full BA
      is 482 / 545 MB, the GlobalBA in all 1095 / 1206, a LoopCloser replica
      about 270 KB per Frame (401 / 467 MB), the Phase 2 work copy 125 / 180
      MB, duplicated BoW about 64 / 69 MB. Reductions R1-R3 (FrameDatabase's
      second BowVector, read-only sharing through `MapTransaction`,
      `malloc_trim` after a global BA run) are listed with their savings in
      DESIGN "Reductions worth a decision (D-08)".
      **Decided 2026-11-24 (plan 03-06, D-07, D-08):** no memory budget in
      Phase 3; the corridor1 peaks of the full configuration (mono 2.36 GB,
      stereo 2.87-2.92 GB, labels `gba_mono`, `gba_stereo`) are a regression
      baseline (plan 03-14's bar: baseline plus about 10 %), not a limit; R1,
      R2 and R3 are all deferred to Phase 5, see the "Phase 5 (Android
      memory)" items below. Not addressed anywhere yet: the g2o problem itself
      (about 5.5-6 KB per point). Since 2026-10-10
      (map merging Task 1) the measurements are shared, not copied per
      replica and event: the same run (default flags plus `--vocabulary`)
      peaked at **1.21 GB** (1794 Frames, 114k points; 1.7 GB before).
- [ ] **Phase 5 (Android memory), R1: the FrameDatabase keeps no second
      BowVector per Frame.** `FrameDatabase::frames_` copies the BowVector of
      every Frame that `ReplicaKeyFrame::bow` already holds; make the database
      refer to the replica's own (a `shared_ptr<const BowVector>`, within the
      current rules, no event or public API change). Measured saving (a
      computed estimate, not built; DESIGN "Reductions worth a decision
      (D-08)"): about 122 MB mono / 132 MB stereo on corridor1 (4 replicas x
      21 KB x Frames), of which loop closing's own part (LoopCloser, GlobalBA)
      is about 61 / 66 MB; the saving also exists without loop closing. Risk:
      `Query` looks the BoW up per hit in the place recogniser's hot path; the
      database must never disagree with the keyframes. Decided with the real
      device targets (user 2026-11-24: not in Phase 3).
- [ ] **Phase 5 (Android memory), R2: BoW and FeatureVector shared read-only
      by every replica through `MapTransaction`.** `NewFrame::bow` /
      `::features` become `shared_ptr<const ...>` like `measurement` already
      is; the Mapper fills them once per Frame, each replica keeps the
      pointers. Measured saving (estimate, not built): about 128 / 139 MB (5
      copies to 1) plus the transient work copy's about 32 / 35 MB at the
      peak, about 160 / 174 MB in all. An event ABI change (needs its own
      version bump and a note for voyah_jni); wide mechanical edit (every user
      of `keyframe.bow` / `.features`: `map_replica.h`, `common_region.cpp`,
      `mapper.cpp`, `relocalizer.cpp`). Read-only sharing keeps the rule "each
      component owns its replica"; TSan covers it. R1 and R2 together: about
      282 / 306 MB, 12 % / 10 % of the full peak. Decided with the real device
      targets (user 2026-11-24: not in Phase 3).
- [ ] **Phase 5 (Android memory), R3: return freed allocator memory after a
      global BA run.** One `malloc_trim(0)` in the GlobalBA thread after a run
      (glibc only; Android's allocator has its own purge call, unchecked).
      Measured saving (estimate, not built): about 750 / 745 MB of RSS between
      runs (the freed g2o problem stays resident), about 0 at the peak, so it
      does not move the peak bar; the next run pays page faults for the
      memory it takes back. Worth it only if device RSS between runs matters.
      Decided with the real device targets (user 2026-11-24: not in Phase 3).
      **Update 2026-12-03 (plan 03-14):** the corridor1 acceptance runs peaked
      at 2.18-2.29 GB mono and 2.84-2.99 GB stereo with loop closing, inside
      the baseline plus 10 % (2.59 / 3.21 GB) and not lower than it, still
      2.3-2.4x / 1.9-2.0x of the no-loop-closing runs (DESIGN "Acceptance,
      multi-map and global BA (Phase 3, 0.11.0)"). No reduction was made in
      Phase 3; open, with the Phase 5 items below.
- [x] **Global BA iteration or size cap:** done in Phase 3 (budget D-01..D-06,
      acceptance 2026-12-03 below); on corridor1 (2026-10-10 smoke)
      a run took 3.3–28.2 s in mono and up to 82.5 / 85.2 s in stereo
      (1465 / 1654 Frames, 92k / 103k points), at 10 iterations; in mono
      run 2, 3 of 4 runs were interrupted by the next correction after
      15–35 s, so their work was lost. An interruption lands only at the next
      LM iteration (up to about 6 s on the largest mono map).
      `Slam::Stop()` waits for the current LM iteration too, about 6-8 s on a
      full corridor1 stereo map. ORB-SLAM3 has
      no cap either. Options: fewer iterations on large maps, a time budget,
      or polling inside an iteration.
      **Update 2026-11-17 (Phase 3, plan 03-01):** the time budget is built
      (`GlobalBaOptions::time_budget_s`, default unbounded; a budget-reached
      run publishes its last finished iteration, DESIGN "Time budget"). Still
      open: the default value, chosen from corridor1 data (plan 03-06), and the
      cut inside an iteration (plan 03-02). Keep this item until both land.
      **Update 2026-11-17 (plan 03-02):** the cut inside an iteration is done
      (`abort_poll_edges`, DESIGN "Cut inside an iteration (D-04, D-06)"); the
      remaining `Stop()` wait is measured on corridor1 in plan 03-04. The item
      stays open until plan 03-06 sets the default budget.
      **Update 2026-11-24 (plan 03-06):** the default `time_budget_s` is 30 s
      (the user's choice, D-03; pinned by `GlobalBaOptionsTest.SpecDefaults`)
      and holds on a full corridor1 stereo run (DESIGN "Global BA time-budget
      measurement"). What stays open is below (the A10 stop-flag option, the
      missing starting chi2, the run-to-run spread of the same map size).
      **Update 2026-11-18 (plan 03-04):** measured on corridor1 (DESIGN "Global
      BA time-budget measurement (Phase 3, M1/M2)"). `Slam::Stop()` with a global
      BA running: 1121 and 905 ms on the stereo map of about 1150 Frames (before
      6-8 s), 2516 and 1654 ms at the end of the two mono runs (about 1400-1450
      Frames); the five next-correction cuts took 0.7-3.3 s. Still above one
      second on large maps: the waits fell in iteration 0 or 1 of a run, in the
      Schur build or a linear solve (up to 17 s in iteration 0 of the
      interrupted runs), which g2o cannot stop. Open: RESEARCH A10, raise the
      GlobalBA stop flag before `Slam::Stop()` joins the Tracker and the
      LoopCloser (a new non-blocking call; the stop order is a documented
      convention, so a DESIGN note first), the next option if a latency bar is
      wanted; not done in Phase 3 plan 03-04. Also open: the log has no
      starting chi2 (the drop of iteration 0 is invisible), and the same map size
      took 18-44 s in stereo across runs (cause unidentified).
      **Closed 2026-12-03 (plan 03-14), DESIGN "Acceptance, multi-map and
      global BA (Phase 3, 0.11.0)":** with the default 30 s budget the longest
      global BA of 6 loop-closing runs took 30.5-32.2 s mono and 32.7-35.3 s
      stereo (bound 39 s), every finished one was merged, `Slam::Stop()` took
      at most 2.9 s (1.1-172.5 ms in 9 of 10 runs, before 6-8 s). The three
      leftovers above (A10 stop flag, starting chi2, the 3-5x run-to-run
      iteration time at the same map size) are not defects of the budget; take
      them up if real use shows a stop latency or a budget-cut problem.
- [x] **More maps with global BA on corridor1** (2026-10-10 smoke): both mono
      runs and stereo run 2 with global BA lost map 1 after a false-loop
      correction (2, 2 and 4 maps), while the four essential-graph-only runs
      kept one map. No loss was caused by a merge itself; with two runs per
      mode the effect is not separable from run-to-run loop variance.
      Re-measure once look-alikes are rejected (step 6), with more runs.
      **Re-measured 2026-12-03 (plan 03-14):** 1 map at the end in all 10
      loop-closing runs (3 mono and 3 stereo full, 2 + 2 with the 1500:1700
      blackout), no false loop or merge applied.
- [x] ~~A dropped result is not retried~~ (done 2026-10-13, 0.4.0, ownership
      audit #3, D-25): the `GlobalBAFinished` drop limit (`max_events_in_flight`,
      `num_results_dropped`) is removed; results are published unbounded and
      never dropped (the same for `LoopDetected`).
- [ ] **The snapshot contract is enforced by documentation:**
      `ChangesDuringRunDoNotAffectResult` catches a `RunGlobalBa` that reads
      the replica after its first poll only when the data it reads changed.
- [ ] **Integration coverage of the merge's propagation:** the lock-step
      harness waits for each correction's merge before feeding the next
      frame, so no Frame or point is created during a run and the
      propagation branch (Frames and points outside the result) is exercised
      only by the Mapper unit tests; "no tracking loss across a merge" there
      means the Tracker follows the new epoch on the next frame. A dropped
      result makes the harness wait 60 s once per run before it fails.
- [ ] **Deferred test gaps:** `RunGlobalBa` returning nullopt on a
      non-finite result; `robust = false` keeping outliers; a single
      intrinsics in the problem tests (no per-Frame camera, no mixed mono and
      stereo); the pose of a Frame without observations; the gauge when the
      oldest surviving Frame has no observations (nothing fixed in practice,
      as in ORB-SLAM3); `SkipsCulledAndFused` does not tell fused from culled
      points; the merge's uncorrected-subtree branch (neither the root nor an
      ancestor in the result) is untested.

## Map merging follow-ups (roadmap step 5, 2026-10-11)

DESIGN "Mapper" (merge), "Loop Closing" (merge detection, Tracker across a
merge, map merging end to end); spec `2026-10-10-map-merging-design.md`.

- [ ] **Inactive maps in the viewer:** `SceneState` keeps every live map but
      shows only the active one.
- [ ] **Separate merge edges:** a merge edge is stored as a loop edge
      (ORB-SLAM3 keeps `mspMergeEdges` apart); it starts a global BA, and
      `IsClosedLoop` treats it as a loop.
- [ ] **One merge seam leaves the absorbed map's drift open:** the merged
      map is linked at one seam; map 2's drift between its start and the seam
      is not corrected until a later loop. `SlamTest.MonoMergesMaps` meets the
      1.5x bar with the blackout at frames 140–165 but not at 160–185 (mono
      4.84 / 3.30, stereo 1.61; measured once, not adopted). ORB-SLAM3 has
      the same structure; a loop between the parts' ends would close it.
      **1.25 not reached (D-16, plan 02-11, 2026-11-06):** with the denser
      Frames of `MergeMapperOptions` (map 1 at 24–55 Frames) the ratios over
      seeds 1–5 are mono 1.106 / 1.054 / **1.262** / 0.963 / 0.948 and stereo
      0.942 / 0.961 / 0.781 / 1.220 / **1.299** (identical in three repeats
      except stereo seed 2, 0.956–0.961), so the asserted bar stays 1.5x. The
      ratio of one seed moves by 2x with the blackout position (stereo seed 5:
      1.32 at 110–135, 1.23 at 125–150, 0.94 at 155–180, 2.29 at 170–195,
      2.56 at 200–225) and with the Frame density (mono seed 1 at ratio_mono
      0.92: 1.58), so a fitted 1.25 would be tuned to the seeds; the open seam
      is the cause, not the margin.
- [x] **Thin margins in the merge integration tests (done, D-16):**
      map 1 now holds 24–55 Frames at the loss (at least 2 x
      `min_frames_to_keep`, asserted; was 9–11), through
      `MergeMapperOptions` in `slam_test.cpp`; the 1.25x error ratio is not
      reached (previous item), the bar stays 1.5x with 1.19x margin to the
      worst mono seed (1.262) and 1.15x to the worst stereo one (1.299).
      User decision 2026-11-06: the bar stays 1.5x and the 1.25x target is
      dropped (a bar fitted to five seeds would hide the open seam above);
      the seam itself stays open in the previous item.
- [ ] **The merge integration tests are slow after D-16:** the denser Frames
      make `MonoMergesMaps` about 2 min and `StereoMergesMaps` about 1.5 min
      in Debug -O2 (each was well under 30 s), dominated by the loop
      corrections (essential graph over 100+ Frames, up to 17 s each);
      `check_all` wall time grows from about 30 s to 141 s (910 tests; Mono 141 s, Stereo 116 s, Lost 39 s in the parallel run). Options: fewer seeds in the check
      label, a Release-only seed range, or a cheaper essential graph.
      User decision 2026-11-06: `check_all` keeps all five merge seeds and
      takes about 140 s (CLAUDE.md says so); the options stay open if it grows.
- [ ] **`KeyFrameOptions::max_interval` does not bind in lock step:**
      `ShouldCreateFrame` ORs it with an empty Mapper backlog (always true in
      the lock-step runs), so only the inlier ratio decides; halving it (0.5,
      0.33) left map 1 at 9 Frames. The Frames of a run are also limited by
      redundancy culling (`MapQualityOptions::redundancy_ratio` 0.9): with
      culling off alone the stereo count did not move (11), the mono one went
      from 9 to 41.
- [ ] **The merge-overtakes-loss race is not reached end to end:** in the
      integration runs the loss comes about 150 frames before the merge; the
      re-announce is covered by `TrackerMergeTest.LostTrackerReannouncesLossAfterMerge`
      and `MapperMergeTest.ReannouncedLossAfterMergeDeactivatesTarget` only.
- [ ] **`LoopDetected` has no epoch:** a merge queued behind a loop
      correction of M is accepted (ruling 2026-10-11: geometrically sound);
      rejecting stale detections would need the detection epoch.
- [ ] **Test gaps:** no merge test where the Tracker's reference Frame is
      gone (the fallback is shared with the loop path); the weld's
      reference-fix path (a point whose reference observation the weld
      removes) is untested (Task 5 mutant survives); no test of the per-list
      `num_candidates` cap or of one list starving the other;
      `NeverMatchesRemovedMap` is partly vacuous; no death test for
      `MapReplica`'s foreign-map assert.
- [ ] **LoopCloser detection in a lost map:** until the Mapper's
      deactivation transaction arrives, the LoopCloser may detect in the lost
      map; the Mapper rejects the stale loop.
- [ ] **`last_loop_epoch_` is shared by loops and merges** in the
      LoopCloser (it decides `LoopDetected::priority`): check whether one
      kind should affect the other's priority (Task 4 review). Since plan
      02-04 a `LoopRejected` (either kind) resets it, so the next loop or
      merge is urgent again.
- [ ] **Small cleanups:** `mapper.cpp` copies the `InitializationMeasurement`
      per initialization attempt; a repeated log string in
      `TrackFromLastFrame`'s null guard; `MergeOwnFrame` depends implicitly on
      the pointer and the matches; the GlobalBA snapshot comment should say
      "may change or be destroyed"; an unused `tracking_lost.h` include and
      include-order nits (Task 2).
- [ ] **Flaky tests found during map merging:**
      `GeometryTest.SquaredSampsonErrorScaleIndependent` uses an unseeded
      random matrix (failed once); `GlobalBundleAdjusterTest.StopInterruptsRunningBa`
      hung once for 2 h 45 min (main thread spinning on `while (!in_run)`,
      worker parked in `WakeSignal::Wait`). Diagnosis: test-only. It
      reproduces when the harness leaves `active_map` unset, so the run never
      becomes pending and the worker parks. The real path was ruled out by a
      stress run of 12 processes x 3000 repeats. Both spin-waits of the test
      now have a 5 s deadline and fail instead of hanging.

## TUM-VI tuning (roadmap step 6)

- [x] **First: reject same-heading look-alikes in loop closing.** Done in
      Phase 2 (plans 02-03 to 02-10); acceptance plan 02-12 (2026-11-06, 10
      corridor1 runs, DESIGN "Smoke, look-alike rejection (Phase 2, 0.10.0)"):
      no documented look-alike corrected in any run, every run one map, mono
      ATE 0.057-0.127 m and stereo 0.108-0.116 m against the bars 0.5845 /
      0.1336 m, the normal gate rejected 0 true returns (70 / 178 / 188 on
      2026-10-09). The stereo start-room return is not detected (item below),
      so it is not corrected. Original item: On
      corridor1, a regular corridor pattern repeats 7–30 m apart with the
      same heading. Examples:
      - frames 2215–2236 against 692–807 (14.9 m apart);
      - 3210→792 (22 m);
      - 4666→4029 (22 m);
      - 5017→2950 (30 m).

      The pairs' normals agree, so the normal gate passes them. ORB-SLAM3's
      visual gates pass them as well: the false-loop diagnosis,
      `.superpowers/sdd/2026-10-09-loop-closing/false-loop-diagnosis.md`,
      found this inherent to those gates, not a fidelity bug. In the
      fix-round-1 smoke, every loop-closing run corrected at least one. The
      next local BA then started at 10⁷–10⁸ with 25–60 % outliers, and the
      ATE was worse than without loop closing (mono 0.679 / 0.669 m against
      0.341 / 0.500 m; stereo 1.295 / 18.16 m against 0.098 / 0.138 m).
      This is why loop closing is opt-in (2026-10-10).

      Decided 2026-10-27 (Phase 2, D-01): option 3, both. The candidates were:
      1. **A drift-bound gate:** reject a loop whose query and match region
         lie farther apart in the map than the drift could explain since the
         match, for example a bound per metre travelled. It is safe in
         stereo while drift ≪ 15 m; mono needs a scale-aware bound.
      2. **Verify before publishing:** check the reprojection error of the
         fused points after the essential graph, or the next local BA's
         initial cost, and drop a correction that breaks the map. This was
         rejected for the first round, on 2026-10-09.
      3. **Both together.**

      The normal gate's map-frame weakness (see "Loop closing") disappears
      once no false correction gets through, so retest the gate after the fix.
- [x] **Drift-consistency check for loops (user decision, 2026-10-11).**
      Implemented in Phase 2 plan 02-06 (`MeasureDrift` / `ExceedsDrift`, bounds
      in `LoopCloserOptions::monocular_drift` / `binocular_drift`, infinite
      until measured); the defaults are measured in plans 02-09 / 02-10.
      **Ticked with the acceptance of plan 02-12 (2026-11-06):** the drift
      gate stopped 4-19 records per run in 10 corridor1 runs, none of the five
      documented look-alikes was corrected, and no true correction was rejected
      by a bound (DESIGN "Smoke, look-alike rejection (Phase 2, 0.10.0)").
      Original item:
      Reject a loop whose correction cannot be explained by drift. Compare
      the loop's Sim3 with the map's own estimate of the query–match pose,
      and reject the loop when the difference exceeds what drift could
      accumulate along the path between them. Bound rotation and
      translation per metre travelled; mono also needs a scale bound.
      - **Diagnosed example:** 2262→1587. The map put the two Frames 9.2 m
        and 176° apart, the Sim3 claimed 0.2 m and 6°, and stereo drift on
        corridor1 is about 0.1 m.
      - **Literature:** this is a known ORB-SLAM3 weakness. It produced 10
        false loops on 4Seasons Garage (HuMemSLAM, arXiv 2609.17168), and
        the published TUM-VI results are visual-inertial only.
      - **ORB-SLAM3's own guard:** its visual-inertial mode rejects a
        correction rotating roll or pitch by ≥ 0.008 rad, or yaw by ≥
        0.349 rad ("BAD LOOP!!!" in `LoopClosing.cc`, issue #394). This
        check is the visual-only stand-in. ROVER, a method for loop
        verification in repetitive scenes, uses the same trajectory-prior
        idea.
      - **Merges:** the check does not apply, because two maps share no
        world. They need verify-before-publish instead (item 2 above).
- [ ] **Switching loop closing on by default needs the user's explicit
      approval (DEC-2026-10-10-1).** Phase 2's acceptance numbers are in DESIGN
      ("Smoke, look-alike rejection (Phase 2, 0.10.0)"): 10 corridor1 runs, no
      look-alike corrected, ATE below the worst baseline, one map each, no false
      merge. The cost to weigh: peak RSS 2.3-2.4 GB mono and 2.9-3.0 GB stereo
      with loop closing (2.4x / 2.0x of the baselines), and the stereo
      start-room return is not detected. Deferred idea, not done in Phase 2.
      User decision 2026-11-06: stays off for now (memory on Android, the
      stereo start-room gap); revisit after the place-recogniser work.
- [ ] **Remove the normal gate if drift consistency makes it redundant.**
      Decide on the corridor1 numbers in a later phase (Phase 2 D-04, deferred):
      if the normal gate rejects nothing the drift gate does not, drop it and
      its map-frame weakness (see "Loop closing").

## Relocalization (roadmap step 3, 2026-10-08)

Spec `docs/superpowers/specs/2026-10-07-relocalization-design.md`; DESIGN
"Relocalization and Reference-Frame Tracking" (smoke table there).

- [x] **Relocalization into inactive maps** (after map merging, step 5):
      done in Phase 3 (ATLAS-01): the Mapper side (plan 03-07: opt-in
      `AtlasOptions::keep_lost_maps` without loop closing, the `max_old_maps`
      cap with a protected base map, `Mapper::SetAsideActive`), reactivation
      (plan 03-08), the relocalizer's side (plan 03-09: the list `Relocalize`
      over several maps, global cut, `max_candidates`) and the Tracker's side
      (plan 03-10: the search over the active and the inactive maps while
      `RecentlyLost`, the young-map entry rule, the request and the wait; see
      DESIGN "Relocalization into inactive maps (ATLAS-01, Phase 3)") and the
      Slam-level scenario (plan 03-11: `SlamTest.MonoRelocalizesIntoInactiveMap`
      and `SlamTest.StereoRelocalizesIntoInactiveMap`, a real blackout across
      two maps without loop closing; app flags `--keep_lost_maps`,
      `--max_old_maps=N`, `--reloc_max_candidates=N`). The values
      `max_candidates` (16) is a measured default since plan 03-14 and
      `max_old_maps` stays 4, unmeasured by choice (DESIGN decisions log,
      2026-12-03). Plan 03-14 ran corridor1 with `--keep_lost_maps` (the first
      blackout leaves an old map of 339-366 Frames, no longer discarded) and
      saw 0 reactivations in 8 runs: the second blackout lies where the active
      map 2 already holds the start-room entry, so the Tracker relocalized
      into map 2, the designed behaviour (3 of the 8 runs did not recover at
      all, see the short-blackout item below). Follow-up item next.
- [ ] **Real-data demonstration of the direct rejoin of an old map** (plan
      03-14, user decision 2026-12-03: only if real use needs it): corridor1
      with the blackouts used so far never makes the Tracker rejoin map 1; a
      real-data demonstration would need a blackout that covers the whole
      start-room entry, so that map 2 holds nothing of the place the camera
      returns to. The synthetic scenes (`SlamTest.*RelocalizesIntoInactiveMap`)
      cover the path meanwhile.
- [ ] **A `RelocalizedInMap` the Mapper no longer honours** (the Tracker's map
      is not active there any more, the target was dropped between the
      request and its reading) leaves the Tracker waiting for an answer that
      does not come until the active map changes, the awaited map leaves the
      Atlas or `recently_lost_seconds` elapse (plan 03-10; the timeout bounds
      it). A Mapper reply for a refused request would end the wait at once;
      weigh the extra event against the 5 s worst case after plan 03-14's
      measurements.
- [x] **MLPnP** (Urban et al. 2016, ORB-SLAM3's PnP) as an alternative to
      Lambda Twist P3P + `OptimizePose`: closed 2026-12-02, kept as an option
      (D-15). Implemented in plan 03-12: `geometry::SolveMlpnp` written from
      the paper (no ported code), `PnpOptions::solver` and
      `RelocalizationOptions::pnp_solver` (default Lambda Twist P3P),
      per-attempt time in the Tracker's relocalization debug lines. Measured in
      plan 03-13 (DESIGN "MLPnP study (Phase 3, M6)", 4 labels x 2 runs, 10
      blackouts of 1.5 s per run): recoveries P3P 20 of 37, MLPnP 22 of 37
      (equal within the run-to-run spread of 7 in 36), ATE equal, MLPnP about
      3 ms (30 percent) slower per failing RANSAC attempt; the failures are
      before the solver (1 or 2 candidates, no BoW match). [USER DECISION]
      2026-12-02: P3P stays the default, MLPnP stays as an opt-in option
      (`--pnp_solver=mlpnp` in the apps). Revisit on EuRoC (Phase 7) only if
      its relocalization failures reach the solver.
- [ ] **Relocalization after a short blackout fails about half the time on
      corridor1** (plan 03-13 study, no loop closing, no `--keep_lost_maps`):
      17 of 37 blackouts of 1.5 s with P3P and 15 of 37 with MLPnP were not
      recovered inside the 5 s window, the first three (frames 500, 1000,
      1500) in nearly every run, both modes. In the failed attempts the
      Tracker had 1 or 2 candidate Frames (young map) and 75 to 85 percent
      found no candidate with 15 BoW matches (`min_bow_matches`), so the
      solver never ran. Not the PnP solver; look at the candidate rules, the
      BoW threshold and what the camera sees when it returns. Unmeasured:
      whether the same blackouts are recovered with the Atlas options
      (`--keep_lost_maps`) or on a longer-lived map. Candidate for plan 03-14
      or a later phase (the MLPnP decision is made: P3P stays the default,
      so it does not depend on it; the user asked for no plan for it yet).
      **Plan 03-14 data (with `--keep_lost_maps`):** the second blackout
      (5500:5539, 40 frames) was not recovered in 3 of the 4 first runs (101
      attempts, candidates in 62, none verified, at most 9 inliers) and was
      recovered in the 4 reruns and in the other first run, 53-67 inliers;
      the runs differ, no cause was looked for. Parked until real use shows a
      relocalization problem (user, 2026-12-03).
- [x] **Cap the relocalization candidates:** done in plan 03-09 (D-11):
      `RelocalizationOptions::max_candidates` bounds the verified groups per
      attempt over all searched maps (DESIGN "Relocalization and
      Reference-Frame Tracking"). Plan 03-14 measured the value: 16, twice the
      largest count before the cap on corridor1 (8), about 40 ms for a full
      cap (DESIGN decisions log, 2026-12-03).
- [ ] **`max_old_maps` is unmeasured by choice; revisit if memory becomes a
      real problem** (plan 03-14, D-14; user decision 2026-12-03): the default
      stays 4. Plan 03-14 measured the memory per kept map (a kept Frame costs
      about 1.0-1.1 MB of live heap with loop closing, a corridor1-size old map
      1.45-1.73 GB, the corridor1 baseline peak 2.36 / 2.92 GB), which would
      give 1, and the user does not apply a memory rule before real use shows a
      problem ("maybe the memory budget is not needed at all"). With four old
      maps of corridor1 size the peak can pass that baseline; a session with
      tight memory sets `AtlasOptions::max_old_maps` (`--max_old_maps=N`).
      Revisit with real use and with the Phase 5 memory reductions (R1-R3).
- [ ] **Stereo accuracy: revisit if real use shows stereo accuracy issues**
      (plan 03-14, user decision 2026-12-03): stereo ATE was above the Phase 2
      bar 0.1336 m in 3 of the 7 stereo runs of the acceptance (0.1559, 0.1487
      with loop closing, 0.1581 without) and inside it in 4; stereo without
      loop closing has ranged 0.076-0.188 m over the 7 runs on record. The
      two loop-closing runs above the bar are the two with global BAs cut by
      the 30 s budget after 1-3 iterations (iteration time varies 3-5x at
      about 1480 Frames), but `m5_merge_stereo` 2 was cut after 2 and 1
      iterations at 0.1171 m, so it is an observation, not a finding. Not
      measured further and no bar changed. If it is taken up: (a) replace the
      worst-of-three bar by a statistical stereo bar (a distribution over
      several runs) or a regression check against 0.10.0; (b) a minimum number
      of global BA iterations before the budget may cut. The 30 s default
      stays.
- [ ] **`FrameDatabase` duplicates each Frame's `BowVector`**
      (`FrameDatabase::frames_` and `ReplicaKeyFrame::bow`): about 22 KB per
      Frame (1400 words × 16 B). Bounded by the live Frames, not a leak.
      Store only the word ids, or let the replica own the single copy.
      `Remove` is O(words × posting length), O(W · F) worst case.
- [ ] **RANSAC is more permissive than ORB-SLAM3's effective settings:**
      ORB asks max(10, 0.5 · N) inliers and stops after about 35 iterations
      (ε 0.5); ours 10 inliers and up to 300. The 50-inlier verification
      guards it; measure false hypotheses and time on harder data.
- [ ] **Near-collinear PnP samples:** only exactly collinear points are
      rejected; with 1 mm–1 cm of collinearity and 1 px noise RANSAC can
      report success with a wrong pose (mitigated by the 50-inlier
      verification). Add a conditioning test on the sample.
- [ ] **Culled reference Frame:** reference-Frame tracking just fails when
      the Mapper culled the reference Frame; ORB-SLAM3 follows the parent.
      Pick the culled Frame's best covisible survivor.
- [ ] **Backwards timestamps** never time out `RecentlyLost` (the elapsed
      time is negative). Treat a backwards jump as a timeout or a reset.
- [x] **`SearchFromFrame` has no scale-distance gate:** done in plan 03-09
      (D-15), ORB-SLAM3's min / max invariance distance check with
      `scale_slack` (DESIGN "Relocalization and Reference-Frame Tracking").
      The local-map search item under "Threads" is a separate gap.
- [ ] **`Slam` member order:** the Tracker copies the vocabulary pointer
      before the Mapper's constructor moves it, so correctness depends on
      `tracker_` being declared before `mapper_`. Pass by copy to both or add
      a comment / static check.
- [ ] **Time per relocalization attempt** on corridor1 is in the DESIGN
      smoke table; a candidate stuck at 10–49 inliers is re-verified every
      round until 300 iterations (ORB-like), which costs time per failed
      measurement while `RecentlyLost`.
- [ ] **`SlamTest.StereoRelocalizesAfterBlackout` is load-sensitive:** under
      12 parallel copies its centre error exceeds the 1.5 × 0.0217 m bound in
      about 1 run in 20 (0.036–0.058 m), before and after ruling J alike
      (3 / 60 and 4 / 60); it passes alone and in `check_all`. The threaded
      Mapper's pace changes the map. Widen the bound or make the run
      deterministic (`RunSetup::lock_step`, used by the loop tests, takes
      the Tracker and Mapper of a run out of thread timing).
      **Update 2026-12-03 (plan 03-15, release gate of 0.11.0):** in `check_all`
      (`ctest -j8`) it failed in 4 of 4 full runs on this machine (centre
      error 0.0575, 0.0589, 0.0580, 0.0588 m against the bound 0.03255), no
      code change in between (a version bump and licence comments); it passed
      16 of 16 alone and in `ctest -L integration -j8` (0.8 s). `lock_step` is
      deterministic but gives other errors (mono 0.1506 m against the bound
      0.1397, stereo 0.0448 m against 0.03255), so switching to it needs new
      bounds, which is a decision, not a fix; not done. Logs:
      `03-15-check_all-run1-flake.log` (scratchpad `logs/`).
      **Update 2026-12-03, later:** re-run on a quiet machine (no suspend just
      before, nothing else running) at `4623d9d`: `check_all` 981 of 981, the
      test passed in 0.82 s. The 4 failures followed a 6.5 h laptop suspend
      (machine state after resume, not code). The item stays open: the test is
      still timing-sensitive.
- [ ] **Post-relocalization guard window** (ruling J) is 1 s of measurement
      timestamps and the map-size condition a fixed 20 Frames; ORB-SLAM3
      uses `mMaxFrames` = fps frames for both. Derive both from the frame
      rate if a dataset's rate differs much from 20 Hz.
- [ ] **Synthetic maps make few Frames** (3–5 over 60 frames): the
      integration blackout tests and the relocalization unit tests set
      `min_map_frames_to_relocalize` 0, so the default 10-Frame rule is only
      unit-tested (`SmallMapGoesStraightToLostByDefault`).
- [ ] Deferred review minors:
  - Motion-model gate test forces 100000 (no 10–29 band / exactly-30 case);
    the "zero motion:" assertion is not discriminating; the gate test reads
    debug-log text through a spdlog sink (the `stage` field can replace it).
  - No stereo-transaction BoW test; no test that the Tracker stores the
    vocabulary; no test that a removed Frame drops its BoW.
  - `FrameDatabase::Query` compares a float threshold (exact for 0.8 with
    integer counts).
  - The sorted-node merge loop of `SearchByBoW` duplicates
    `triangulation.h` (extract a shared walker); no test for the `nn_ratio`
    boundary or `histogram_bins`; a stale test comment ("1 vs 2").
  - PnP: no test catches a broken depth ≤ 0 rule; `ExpectCleanFailure` does
    not check the cleared mask / identity pose; no adaptive-stop or
    determinism test (determinism is per standard library); the 4th-point
    selection lowers per-iteration success against the w³ formula; R is not
    re-orthonormalized and the lambdas not re-checked after Gauss-Newton; the fisheye margin is thin (9.78e-6 against 1e-5).
  - No test for a `new_map` transaction arriving while `RecentlyLost`, nor
    for old-map transactions arriving while `Lost` after a final loss (both
    correct by reading and unreachable today; re-check with multi-map).
  - `RecentlyLost` is unit-tested only with threshold 0; the one-node test
    vocabulary does not exercise `levels_up` 4.
  - `LeftOf` is copied a third time (`relocalizer.cpp`); `OptimizeMatchedPose`
    / `PoseRefinement` live in `relocalizer.h`; `Relocalize` is about 135
    lines.
- `SlamTest.MonoRelocalizesAfterBlackout` failed once in `check_all` under the parallel
  ctest load (plan 03-08, 2026-12-02: error 0.1555 against the 0.1397 bound, the test took
  1.7 s against 0.65 s alone); it passed 6 of 6 alone and in the second `check_all`. The
  Tracker does not yet publish `RelocalizedInMap`, so the failure is not from the
  reactivation path. Probably a load-dependent timing flake (the Tracker thread falls behind
  the feed); if it recurs, find out why the error depends on the load.

## Map quality (sub-project 3, 2026-10-07)

Spec `docs/superpowers/specs/2026-10-07-map-quality-design.md`; DESIGN "Map
Quality" (smoke table there).

- [ ] **Tuning** for TUM-VI (roadmap step 6): every map-quality threshold is an
      ORB-SLAM3 default; nothing was tuned.
- [ ] **Two σ sources (ruling K):** local BA takes `sigma_px` / `level_scale`
      from `MapperOptions::fuse`, the Tracker from `TrackerOptions`, and since
      2026-10-10 global BA from `GlobalBaOptions` (same defaults, a third
      source; global-BA pre-flight ruling). Derive all from one place (with
      the extractor's scale factor).
- [x] ~~**Reference distance goes stale after BA**~~ (done 2026-12-14, 0.12.0):
      the same fix covers local BA, loop correction, merges and the global-BA
      merge: the Mapper sends the refreshed `new_distances` / `updated_distances`
      and replicas take them.
- [ ] **Drop points left with <= 2 observations (ORB-SLAM3 rule, 2026-12-16).**
      Since 0.12.2 the Mapper removes a point when fewer than 2 weighted
      observations are left (a stereo-matched observation counts 2), after
      local-BA and weld outliers and Frame culling (`Mapper::DropIfUnderObserved`,
      `libs/slam/src/mapping/mapper_quality.cpp`); ORB-SLAM3's
      `MapPoint::EraseObservation` marks it bad at <= 2, so it would also remove
      points with exactly 2 weighted observations (two mono or one stereo-matched).
      The < 2 rule on corridor1 with loop closing (DESIGN "Package version
      0.12.2"): mono median ATE 0.0956 -> 0.1078 m (runs 0.1063/0.0956/0.0824 ->
      0.1078/0.0904/0.1227, final points about 85k -> 83.4k/61.7k/79.4k; accepted
      by the user as run-to-run noise), stereo median 0.1018 -> 0.0891 m (points
      about 95k either way); losses and maps unchanged. The <= 2 rule removes
      more (trial below), so it needs the same before/after runs against 0.12.2.
      Low-parallax points with 2 observations become gross depth outliers after
      global BA (synthetic mono loop: about 92% of the outliers above 0.5 m have
      exactly 2 observations, about 48% under 1 degree of parallax; 132 such
      outliers over seeds 1-10 without the D-18 fix; they decided
      `SlamTest.MonoGlobalBaRefinesLoop` seed 2, whose bar is now a trimmed RMS).
      A temporary trial of the ORB rule cut the low-parallax gross outliers from
      63 to 4 but removed 15-20% of the points and left too few end frames on
      seeds 3 and 6, so it needs its own evaluation on corridor1. Parked until
      real use shows a problem.
- [ ] **Culled Frames leave empty slots** in the Mapper's Frame array (lookup by
      id stays O(1) because ids are consecutive per map). Long runs grow it
      without bound; compact or switch to a map when it matters.
- [x] ~~Make `AsyncObserver::queue()` private~~ (done 2026-10-13, 0.4.0, audit
      #3+#2): the queue lives in the private `InboxCore`; only `TryPop` /
      `Listener` pop, so the priority counter stays right.
- [ ] **Pre-existing flaky integration tests** (final review of
      `feat/loop-closing`, 2026-10-10; neither enables loop closing). Each
      was run 100 times (4 parallel processes × `--gtest_repeat=25`, both
      trees' runs concurrently, 16 processes) on master (d182865) and on the
      branch (ebdd88b):
  - `SlamTest.StereoMapGrowsWhileLeavingInitialView` (added 2026-10-12,
    `fix/pool-overflow` review): fails 2 / 60 runs under parallel load on
    master too; failed once in a `check_all` on the branch.
  - `SlamTest.MonoMapGrowsWhileLeavingInitialView` (2026-11-05, 02-10
    fix-up on `feat/phase2-loop-rejection`): failed 1 of 6 `check_all` runs
    (`MaxCentreError` 0.2501 against its bound 0.249, i.e. 1.5 × 0.166),
    passed 15 of 15 alone. Thread timing under parallel load.
  - `SlamTest.DuplicatesFusedInLongSequence`: master 2 / 100, branch
    2 / 100. Failures: a `TrackingLost` during the run (`tracking_lost`
    not empty, and once the alive-point count no longer matching), or one
    1 mm duplicate left. Thread timing (no `lock_step`).
  - `SlamTest.MonoRelocalizesAfterBlackout`: master 3 / 100 (2 hangs),
    branch 4 / 100 (2 hangs). Either a second non-final loss
    (`tracking_lost` {1, 1}), or a 120 s hang: the Tracker stays
    `RecentlyLost` at the end of the input, so neither a final
    `TrackingLost` nor the last frame is published and the harness wait
    (`slam_test.cpp`, after the frame loop) times out. Make the harness end
    on "input done and the Tracker idle", and the run deterministic
    (`RunSetup::lock_step`).
- [ ] `SlamTest.DuplicatesFusedInLongSequence`: with pixel noise the
      duplicates fusion leaves lie centimetres apart, so its 1 mm check only
      catches exact copies (without noise the synthetic run creates no
      duplicates at all). About 18 point pairs with descriptors within 10 bits
      survive fusion on the stereo leave-the-view run (112 without fusion):
      find which gate rejects them (scale range, χ², targets) and decide
      whether a descriptor-and-distance check (e.g. 10 cm) belongs in the test.
- [ ] Map-quality review leftovers (tests and nits deferred by the task
      reviews):
  - Events / replica: `MapTransaction::Reset()` frees `NewFrame` inner
    capacity; `SceneState`'s `new_map` clear is redundant with `AdmitMap`
    and may wipe an early `FrameTracked` of the new map; no test for a winner
    removed in the same transaction.
  - Urgent counter: tautological assertion in
    `AsyncObserverTest.PriorityCountTracksPushPop`; no two-observer test; the
    Tracker's urgent publish is not tested with forced low inliers.
  - `BundleAdjust`: non-positive χ² rejection untested; the stage-0 stop
    skipping outlier deactivation is not pinned by a test; the `StereoPixel`
    helpers re-derive the projection instead of reusing it; `StopCheck`
    holds the callback by reference; suite name `BundleAdjustTest`.
  - `FuseMatches`: stereo χ² uses (u_l, v_l, u_r) and ignores the right v
    (as ORB-SLAM3); level prediction rounds (`lround`) where ORB-SLAM3 uses
    `ceil`; a conflict's loser gets no fallback candidate.
  - `FramePointStats::level` is unused by `IsRedundantFrame`.
  - Mapper fusion: the old-Frame variant of the loser drop (removed record
    without re-add) is untested; an in-flight `FrameTracked` may name losers
    (ORB-like); the member-wise instantiation macro in `mapper_quality.cpp`
    is fragile.
  - Mapper refinement: `ReplicaStaysConsistent`'s "something removed" check
    is weakened by Frame culling; the ruling-J skip (no fixed Frame) is
    untested; a skipped BA logs stage 2; `UrgentEventStopsBa` checks only the
    new Frame's pose. Frame culling is aggressive on the synthetic mono unit
    sequences (about 3 Frames remain).

## gRPC observer (Phase 3.2, 2026-12-13)

- [ ] **A lighter client-only library** (user decision D-20): `voyah_grpc`
      holds the server and the client, so a viewer-only machine that links the
      client also links `voyah_slam` and, through `voyah_algs`, g2o (the server
      side needs `AtlasReplica`). Split a `voyah_grpc_client` without them when
      a viewer-only machine matters.
- [ ] **Move the server to the gRPC callback API** if clients ever number in
      the hundreds. Phase 3.2 uses the synchronous API (one handler thread per
      stream, at most `max_clients` = 8), which has no cancel callback: an idle
      stream whose client left is noticed within about 100 ms by a ticker, and
      a blocked `Write` only by keepalive (30 s / 10 s). A `ServerWriteReactor`
      gets `OnCancel` and removes both.
- [ ] **TLS and authentication** for the observer stream (deferred by the
      user, D-12): today it is loopback by default, with a warning for any
      other address. Until then, review the phase's threat model again
      (`/gsd-secure-phase`, `.planning/phases/03.2-grpc-event-observer/03.2-SECURITY.md`)
      before any non-loopback deployment.
- [ ] **Clients in other languages** (Python etc.): the `.proto`
      (`libs/grpc/proto`) allows them; none is built or tested.
- [ ] **`SessionFanOutTest.RegistrationRacingProcessPending` is load
      sensitive** (found 2026-12-16 in plan 03.2-05, not caused by it): under
      eight parallel test processes its last assertion (the clients joined at
      more than one position) failed once in 240 runs, because a starved
      registrar thread can join every client after the stream ended. Make the
      joins wait for the observer to pass each target by a handshake rather
      than by `yield()` polling. Seen again 2026-12-17 (0.12.2 gate): failed in
      one `check_all` and in the single `ctest -R` re-run right after it, then
      passed 40 of 40 runs alone and the next full `check_all`.
- [ ] **Rate-limit the overflow warning** (plan 03.2-05): every overflow of a
      slow client logs one warning from the observer thread, so a client that
      never keeps up and gets Gaps logs about once per bound's worth of
      messages. Fine at the 128 MiB default; a small bound floods the log.
- [ ] **Image sequence-number fallback** (D-17, plan 03.2-10): clients find
      the image of an event by `(timestamp, camera)`. Only if real use shows
      duplicate or jittery timestamps from a camera driver, add an explicit
      image sequence number through the measurement and the events (the server
      already warns once per distinct repeated timestamp).
- [ ] **Send a shared measurement once and reference it** (D-09, RESEARCH
      Pitfall 9): measurements cross by value wherever they appear, so a
      keyframe's measurement crosses twice today (`FrameTracked`, then the
      keyframe in `MapTransaction`). Reference an earlier copy instead if the
      stream's bandwidth ever matters.
- [ ] **Run `SessionFanOutTest` and `SessionOverflowTest` under TSan** (RESEARCH
      Pitfall 7): they are transport-agnostic (no sockets, no gRPC), so a TSan
      build could compile just the hub and its tests without enabling `with_grpc`
      there (the Conan gRPC stack is not instrumented).
- [ ] **A viewer app feeding `SceneState` from `ObserverClient`** (D-10: no
      viewer in Phase 3.2): the events and the `AtlasMirror` are there; an app
      that draws them (the remote counterpart of `MapViewer`) is not built.
- [ ] **`ObserverServer::Stop()` takes about 1 s whenever a stalled client is
      attached** (2026-12-16, plan 03.2-08 measurement, inside the 3 s bar of
      `StalledStreamsDelayNothing`): the cause was not investigated; possibly the
      one second shutdown deadline of the gRPC server waiting for the blocked
      `Write`, to be checked before tightening it.

## Phase 3.2 code review findings deferred (2026-12-17, `.planning/phases/03.2-grpc-event-observer/03.2-REVIEW.md`)

The Info findings of the Phase 3.2 code review. CR-01 and WR-01 to WR-05 were fixed before the
0.12.1 release.

- [ ] IN-01: `AtlasMirror` does not flag a `Gap` on an `omit_snapshot` stream: it keeps applying
      later transactions on a map that lost some, `in_sync()` is never true there and
      `stream_position()` never advances. Since the CR-01 fix such a diverged mirror may also end
      the stream with a bound error. Suggested fix: mark the mirror as possibly diverged on
      `on_gap` (a `gap_seen()` flag) and document the no-snapshot behavior.
- [ ] IN-02: the client does not validate `Hello` (`observer_client.cpp`): a server with another
      descriptor size shows up later as a confusing per-event decode error, and a stream whose
      first message is not `Hello` is accepted. Suggested fix: end the stream with a clear
      message on a `schema_version` or `descriptor_size` mismatch, or a missing `Hello`.
- [ ] IN-03: `DistortionModelCache` (`measurement_codec.cpp`) grows without bound when a hostile
      server sends a fresh distortion model per frame. Suggested fix: cap it (for example 256
      models) and fail the stream beyond that.
- [ ] IN-04: with `with_grpc=True`, the Conan umbrella `voyahslam::voyahslam` aggregates
      `voyah_grpc` too (so gRPC, protobuf, libpng and libjpeg-turbo), contradicting the CMake
      config comment "not part of the umbrella". The default package is unaffected. Suggested
      fix: set the umbrella's components explicitly to the four core ones, or correct the comment.
- [ ] IN-05: the full_slam apps print a nonsense host for `unix:` or colon-less `--grpc`
      addresses (`substr(0, rfind(':'))`). Suggested fix: print the address as given when it has
      no `host:port` shape.
- [ ] IN-06: `ObserverServer` `Impl::Start()` leaves the lifecycle in `Starting` (port bound,
      ticker running) when a step after `BuildAndStart` throws, so a retry throws "called twice";
      `Stop()` and the destructor still clean up. Suggested fix: on failure, stop what started and
      revert to `Created` before rethrowing.
- [ ] IN-07: `ImageStreamTest.PublishNeverBlocks` asserts a 2 s wall-clock bound that a loaded
      machine can miss under `check_all`. Suggested fix: raise it to about 20 s or drop it; the
      structural assertions are the meaningful ones.

Info findings of the re-review of those fixes (`03.2-REVIEW-FIX-CHECK.md`, 2026-12-17):

- [ ] Re-review IN-01: a hostile merge can still hit a debug-only assert in `MapReplica`
      (`!keyframes_.contains(id)`) when two maps carry the same frame id; the same kind of gap
      as the NaN distances of CR-01. Suggested fix: check frame ids of an absorbed map in
      `AtlasMirror` before applying.
- [ ] Re-review IN-02: `AtlasMirror` rejects `new_map` for a removed map id, which the replica
      would ignore, contradicting its own comment. Harmless; align the check with the replica.
- [ ] Re-review IN-03: no test covers the merge part of the CR-01 bound in `AtlasMirror`.
- [ ] Re-review IN-05: `WakeSessions` does not wake registrations deferred by snapshot-copy
      spacing, so a client that left while waiting is noticed only at admission (up to 9 times
      the last copy's duration plus 100 ms later), holding a client slot and a gRPC thread.

## Visualization

- [ ] Event serialization + transport (HTTP or ROS) for a remote viewer: a
      serializing async observer on the SLAM side, a receiver feeding
      `SceneState` on the viewer side. **Phase 3.2 builds the serializing
      observer and the C++ client (gRPC, `voyah_grpc`); the receiver feeding
      `SceneState` stays open: no viewer app in that phase.**
- [ ] Separate image flow for the camera view (images/keypoints are outside the
      SLAM events).
- [ ] `MapViewer` hardening (deferred review findings, 2026-10-03/04):
      reject non-finite / extreme `fps`, and wake `Stop()` immediately (low fps
      delays it by a period); `width` / `height` / `camera_size` aren't
      validated; `Start()` thread-creation failure leaves the state stuck;
      renderer partial-creation failure cleanup; exceptions on the loop thread:
      in `Start()` mode ANY exception (incl. `std::exception`) from
      Apply/Draw/FinishFrame calls `std::terminate`; in `RunOnCurrentThread()`
      mode it propagates but queued events stay unacknowledged until the next
      `Stop()`/destructor; `RunOnCurrentThread()` consumed-stop hazard (a
      cross-thread `Stop()` before entry; currently documented only);
      a pre-set stop with `show_window` creates and immediately destroys the
      window.
- [ ] Viewer tests: window-mode paths have no automated test (consider a test
      seam that forces renderer-creation failure).
- [ ] Viewer: points are drawn in immediate mode - use a VBO for large maps.
- [ ] macOS setup: playback on a worker thread, viewer (`RunOnCurrentThread()`)
      and image window on the main thread. In that mode other threads must end
      the viewer with `RequestStop()` only; `Stop()` and the destructor run on
      the main thread after `RunOnCurrentThread()` returns.
- [ ] 2D initialization overlay in the viewer (matches between the reference and
      current frame).
- [ ] Viewer extras: covisibility edges, colouring points by number of
      observations, video recording.
- [ ] Install Pangolin 0.9 on the second development machine.
- [ ] `SceneState`: counter array sized from the last `EventType` enumerator;
      add a count sentinel / `static_assert` and bounds-check types (needed once
      events are deserialized from the network).

## Event system

- [x] ~~`AsyncObserver` destruction doesn't acknowledge events still queued~~
      (done 2026-10-13, 0.4.0): `~AsyncObserver` closes its inbox core and
      releases the queued events (D-08); a disconnect drains nothing.
- [x] ~~**Event pool lifetime** (OQ 25)~~ (done 2026-10-13, 0.4.0, ownership
      audit #3): events are `shared_ptr<const T>` and own their memory; the
      pools, the `global_ba_` ordering invariant and the apps' `StopAll` guard
      are gone.
- [x] ~~**Subscriber lifetime (raw pointers, no disconnect)**~~ (done
      2026-10-13, 0.4.0, ownership audit #2): `AddObserver` / `AddSyncObserver`
      return a `[[nodiscard]]` RAII `Subscription`; `SetWakeSignal` is removed
      (the inbox owns its `WakeSignal`). Still open on the consumer side: a
      sync handler's `ctx` is a raw pointer the library does not own and must
      outlive its connection (documented on `ConnectSync` / `AddSyncObserver`).

## Ownership audit (voyah_jni, 2026-10-12)

Audit of the public API's ownership and lifetime contracts, written while
building the Java/JNI binding: `../voyah_jni/docs/voyah_slam_ownership_audit.md`.
Target principle: a type owns, or shares ownership of, everything it points to
after a call returns; required orderings are removed or enforced (assert or
error), not just documented. Planned as roadmap step "API hardening" (before
step 6). Each item: its own branch, a DESIGN decisions-log entry, `check_all`,
a minor version bump and `conan create` for linux-gcc13 (static and shared)
and android-arm64; tell the voyah_jni session the new version.

- [x] ~~#1 Distortion model held by raw pointer~~ (done 2026-10-12, 0.2.0).
- [x] ~~#4 Pool exhaustion aborts~~ (done 2026-10-12, 0.3.0; see "Map & events").
- [x] ~~#3 Pooled events point back to a possibly destroyed pool~~ (done
      2026-10-13, 0.4.0): events are `std::make_shared` objects published as
      `std::shared_ptr<const T>` (rvalue-only `Notify`); `ObjectPool`,
      `Recyclable`, `SyncPolicy`, the pool options and counters, every event's
      `Reset()` and the `LoopDetected` / `GlobalBAFinished` drop limits are
      deleted; the `global_ba_` ordering invariant and the apps' `StopAll`
      guard are gone. Same item as "Event pool lifetime" (OQ 25).
- [x] ~~#2 Observer registration by raw pointer, no disconnect, wiring rules
      unenforced~~ (done 2026-10-13, 0.4.0): `AddObserver` returns a
      move-only `[[nodiscard]]` `Subscription`; connecting or `reset()` while
      the component runs throws `UsageError`; a `Subscription` destroyed while
      it runs terminates; every destruction order of producer, subscription,
      observer and listener is safe (shared `InboxCore` and `Wiring`). The
      component `Start`/`Stop` transitions stay with #6.
- [x] ~~#5 Thread-affinity accessors enforced only by comments~~ (done
      2026-10-14, 0.5.0, branch `refactor/thread-affinity`): the Mapper's
      twelve "Mapper thread only" accessors, `Tracker::atlas()` /
      `map_replica()` / `last_matches()`, `LoopCloser::atlas()` /
      `map_replica()` and its five stats accessors, and
      `GlobalBundleAdjuster::atlas()` / `map_replica()` are private behind
      `*TestAccess` structs (`libs/slam/tests/test_access.h`, compile-time
      `ThreadAffinityTest`); GlobalBA's run counters are atomic; apps read the
      map through `mapping::MapFollower` / `MapSnapshot` (DESIGN §4 "Map
      Follower"). The LoopCloser stats accessors are test-only like D-14's, so
      no item is left to decide. Still deferred with the JNI work: the
      `voyahslam::Session` facade and the viewer on a follower.
- [ ] **Follow-ups of #5 (deferred, after the binding uses `MapFollower`):** a
      `voyahslam::Session` facade (`Slam` plus `MapFollower` in one object for
      JNI; design it in the library or in voyah_jni), and moving voyahviz's
      `SceneState` onto a `MapFollower` (dogfooding it in the viewer).
      Also decide whether `MapFollower::atlas()` stays public: its replica
      accessors are inline, so a caller instantiates them in its own
      translation unit (DESIGN §4 "Map Follower", 2026-10-14); apps and a
      Session should read a `Snapshot()`. A Session in the library would be
      defined in `src/` like the follower (DESIGN §7 "Structure").
- [x] ~~#6 Lifecycle rules unenforced~~ (done 2026-10-14, 0.6.0, branch
      `refactor/lifecycle`): Tracker, Mapper, LoopCloser, GlobalBA and `Slam`
      follow Created, Starting, Running, Stopping, Stopped through an atomic CAS
      (`EventNode::StartWith` / `StopWith`); `Start()` / `Stop()` are valid from any
      thread; `Start()` twice or after `Stop()`, `Tracker::Track()` after `Stop()`
      and `Stop()` on a component's own worker thread throw `UsageError`;
      `Track()` before `Start()` queues. **Decision: `Stop()` then `Start()` is not
      supported** (Stopped is terminal for `Slam` and its components; a new
      session is a new `Slam`); `WorkerThread` and `MapViewer` stay restartable.
      DESIGN §4 "Lifecycle".
- [x] ~~`Slam::Stop()` from a component's own thread (found in #6)~~ (done
      2026-10-14, 0.6.0, option (a) chosen by the user): `Slam::Stop()` checks the
      calling thread against every component's worker before stopping anything
      and throws `UsageError`, changing nothing (no component stops, `Slam` stays
      `Running`); `~Slam()` on a component thread logs and terminates. Options
      (b), (c) and (d) were not taken. DESIGN §4 "Lifecycle", §7.
- [x] ~~#7 `OrbFeatureExtractor::DetectAndExtract` is `const` but not
      thread-safe~~ (done 2026-10-14, 0.7.0, branch `refactor/extractor-workspace`):
      the `mutable` pyramid moved into a caller-owned
      `OrbFeatureExtractor::Workspace` passed to `DetectAndExtract(image, n,
      Workspace&) const` (one per extraction thread, re-initialises on a new image
      size or level count); the allocating two-argument overload stays for tests.
      The extractor is shareable between threads; output unchanged. DESIGN
      "ORB Extractor Workspace".
- [x] ~~#8 Logger global state depends on initialization order~~ (done
      2026-10-14, 0.8.0, branch `fix/logger-init-order`): every logger writes
      through one shared `dist_sink_mt`; `Logger::Initialize` re-targets it at any
      time (also for components created earlier), the level is atomic and
      `CreateLogger` is serialized. DESIGN "Logging". The logcat default sink is
      still open (see "Logs do not reach Android logcat" under "Environment",
      PLAT-01).
- [x] ~~#9 `images::Image` correctness~~ (done 2026-10-15, 0.9.0, branch
      `fix/image-views`): fixed in place, no `ImageView` type. A default image is
      empty (and so is a moved-from one); `Convert()`, `operator*=` and
      `operator*` work row by row on the view; `Set()` is non-const; `CopyTo`
      copies `width * C * sizeof(T)` bytes per strided row; `Image(width, height)`
      throws `std::length_error` on size overflow; view offsets are `size_t`.
      DESIGN "Images". This completes the ownership audit.
- [ ] `Image::operator[]` on a single-row image returns a pixel, not the row
      (shape-dependent: row, pixel or channel by the image's shape; no caller
      outside the header). Decide whether to make it uniform when a caller needs it.
- [x] ~~Phase 1 verification gaps and review WR-06~~ (done 2026-10-21, 0.9.2,
      branch `fix/phase1-gaps`): `Stop()` on a component's own worker throws
      `UsageError` in every state, also while another thread is stopping or starting
      it (`EventNode::StopWith(stop_worker, on_worker_thread)`; gap 1, WR-01);
      `ProcessPending()` of Tracker, Mapper, LoopCloser and GlobalBA is private
      behind the `*TestAccess` structs (gap 2, IN-07); the example apps update the
      `MapFollower` every frame (WR-06). DESIGN §4 "Lifecycle", §8.
- [ ] A component's `Stop()` called on another component's worker thread is not
      refused: two callbacks that stop each other's component deadlock (found while
      planning the 0.9.2 gap closure, by reading; `Slam::Stop()` already refuses every
      component thread).
- [ ] The test hook setters `LoopCloser::set_query_hook` and
      `GlobalBundleAdjuster::set_run_hook` / `set_poll_hook` / `set_publish_hook` are
      public and only documented as "set while stopped"; same hazard class as IN-07
      (left out of 0.9.2 by its scope).
- [x] ~~Review CR-01 and CR-02~~ (done 2026-10-21, 0.9.2, branch `fix/phase1-gaps`):
      `OrbFeatureExtractor`'s constructor and `DetectAndExtract` throw
      `std::invalid_argument` (levels 0, a scale factor not finite and above 1, any pyramid
      level below 66 px, which is an image below 235 px with the defaults); `Image` views
      throw `std::out_of_range` outside their parent and `CopyTo` throws
      `std::invalid_argument` on a size mismatch, in every build. DESIGN §7 "Argument-error
      policy", "ORB Extractor Workspace", "Images".
- [ ] Portrait images give no ORB features (found by reading while planning 0.9.2, not
      verified by a run): `QuadTreeDistributor::ComputeInitialNodeCount` rounds
      width / height, which is 0 for an image more than twice as tall as wide; the
      distributor then keeps no keypoints, so such an image silently yields no features. Not a
      crash. Decide whether to fix the node count (for example a floor of 1) and add a test
      with a tall image.

## Phase 1 code review findings deferred (2026-10-15, `.planning/phases/01-api-ownership-and-lifetime-contracts/01-REVIEW.md`)

Findings of the Phase 1 code review that the 0.9.2 gap closure did not fix. Fixed in
0.9.2: CR-01, CR-02, WR-01, WR-06, IN-07. IN-03 is already tracked in the `MapViewer`
hardening item (`Start()` thread-creation failure leaves the state stuck), so it has no item
here.

- [ ] WR-02: an exception leaving `process_pending` or a sync handler (`worker_thread.cpp`
      loop, `Observable::Notify`) calls `std::terminate` with no log line, and a throwing sync
      handler skips the async pushes. Suggested fix: `try/catch` in the worker loop that logs
      critically and marks the node stopped (or terminates after logging), deliver the async
      pushes first or guard each sync handler, and document the policy in DESIGN §7.
- [ ] WR-03: `MapFollower` thread ownership is `assert`-only and `owner_` is a plain
      `std::thread::id`, so a second thread calling `Snapshot()` in a release build races
      with `Update()`. Suggested fix: `std::atomic<std::thread::id>` claimed by compare and
      exchange, `UsageError` on mismatch in every build.
- [ ] WR-04: connecting or disconnecting (`ConnectAsync`, `Subscription` destruction or
      `reset()`) is check-then-act against `Start()`: `Start()` can win the CAS between the
      `ThrowIfRunning()` check and the vector edit. Suggested fix: document that connections
      must be ordered before `Start()`, or add an "Editing" claim on the wiring that makes
      `Start()` throw while a connection is edited.
- [ ] WR-05: `Slam::Start()` rollback and `Slam::Stop()` can strand the state machine when a
      component `Stop()` throws (for example `std::system_error` from `join`): the state stays
      `Starting` or reverts to `Running` while the Tracker is already `Stopped`. Suggested
      fix: stop each component in its own `try/catch`, always end in `Stopped`
      (store and `notify_all`), rethrow the original exception.
- [ ] IN-01: `InboxCore::Push` increments `pending_priority_` before `enqueue`, which can
      throw `std::bad_alloc`; the count then stays inflated and local BA is cut short for
      good. Suggested fix: undo the increment in a `catch (...)` and rethrow.
- [ ] IN-02: logger edge cases (`logger.cpp`): `SetLevel` does not take the creation mutex;
      `CreateLogger` returns a host application's own spdlog logger of the same name
      ("Tracker"), bypassing the shared sink; `Initialize` accepts null sinks; the global
      mutex in `CreateLogger` is on the rare `WarnIfBehind` / terminate paths. Suggested fix:
      prefix library logger names, reject null sinks, take the mutex in `SetLevel`.
- [ ] IN-04: test hygiene: `subscription_test.cpp` pops the sink it pushed on the shared
      "AsyncObserver" logger only at the end of the body (a failed `ASSERT_` leaves it
      attached); `ASSERT_EQ(ProbeEvent::alive.load(), 0)` couples tests through a global;
      `ConcurrentLogAndInitialize` asserts nothing about the logged data. Suggested fix: an
      RAII sink guard.
- [ ] IN-05: process-terminating paths a JNI caller can reach by design (D-07): a
      `Subscription` destroyed while its producer runs, `~Slam` on a component thread, a
      `WorkerThread` destroyed on its own thread. Suggested fix: expose
      `Subscription::producer_running()` or a `try_reset()` returning bool so the binding
      can defer instead of aborting.
- [ ] IN-06: small items in `image.h` and ORB code: `operator=(float)` and `operator T`
      dereference a null buffer on an empty image; `operator<<` prints `uint8_t` pixels as
      characters; `std::ceil((image_cols - PATCH_SIZE) / n_cols)` ceils an integer division
      so the FAST grid can leave up to `n_cols - 1` right-hand columns uncovered (ORB-SLAM3
      uses floating point; changing it changes the golden digests); `WrapAsCvMat` takes
      `&image.At(0, 0, 0)` of a possibly empty image. Suggested fix: guard empty images, cast
      before streaming, `std::ceil(static_cast<double>(...) / n_cols)` if full coverage is
      intended (re-record the golden digests then).
- [ ] WR-07 (0.9.2 re-review, 2026-10-27): `OrbFeatureExtractor` accepts more than 255
      levels (e.g. scale 1.01, 300 levels) although levels are `uint8_t` downstream
      (`orb_feature_extractor.cpp` level loop, `ScaleFactor(uint8_t)`), so level 256+ wraps
      silently onto the wrong pyramid level; a huge count escapes as `length_error` /
      `bad_alloc` instead of `std::invalid_argument`. Suggested fix: reject `levels > 255` in
      `ValidatedScaleFactor` (argument-error policy, DESIGN §7) and test it.
- [ ] WR-08 (0.9.2 re-review, 2026-10-27): `Image::operator[]` (`image.h`) builds views
      through the private constructor and skips `CheckedViewOffset`, contrary to the
      header's "views are checked in every build" note. The per-pixel-cost reason for
      leaving `At`/`Set` unchecked does not apply (it already copies a `shared_ptr` per
      call). Suggested fix: check the index there too, or reword the contract; a binding
      must validate Java-supplied indices until then.
- [ ] Re-review info items (2026-10-27, see `01-REVIEW.md` IN-08..IN-12): the
      `StopFromWorkerThreadWhileAnotherThreadStopsThrows` test ignores its `WaitFor`
      result; the "rejected image leaves the Workspace as it was" promise is untested and
      `ImagePyramid::Initialize` is not exception safe; `ImagePyramid::LevelSize` is public
      and unvalidated; the stale `catch` comment in `GlobalBundleAdjuster::Stop`;
      `RelocalizationOptions::enabled` was inserted as the first aggregate member (append
      new option fields instead).

## Review follow-ups (tracking states, 2026-10-03)

Deferred minor findings from the per-task and final reviews.

- [ ] **Before relocalization / multi-map:** the Tracker adopts a newer map's
      id but drops its `MapCreated` while `Tracking` (treated as a duplicate);
      the next `FrameTracked` would carry the new map id with the old
      frame/pose. Make the duplicate check specific to the last `MapCreated`.
- [ ] `SceneState` and `LoopCloser` don't apply the `map_id` consumer rule
      (no replicas yet) — apply it when they get replicas. DESIGN §6 "rule for
      every consumer" should exempt the Mapper (it assigns map ids).
- [ ] Docs: the `slam.h` stop-order comment overstates (the graph is
      cyclic, events stay queued in stopped inboxes); DESIGN.md Tracker section
      keeps the older loop pseudo-code beside the state machine; ~~event pool
      size (256) is not documented~~ (moot: the pools are deleted, 0.4.0).
- [ ] Mapper: `keyframes_.back()` is unguarded if a real `TryInitialize`
      returns an engaged empty result — treat it as failure; transition log
      wording ("0 keyframes" with the old map id, "1 keyframes").
- [ ] Share one `NumFeatures(TMeasurement)` helper (the "left camera for
      binocular" visit is duplicated in `tracker.cpp` (`LeftOf`) and
      `map_initializer.cpp`, in two dispatch styles).
- [ ] Document thread-usage rules: one waiter per `WakeSignal` (`notify_one`);
      never call `WorkerThread::Start()`/`Stop()` from its callback (self-join);
      the defensive join in `Start()`.
- [ ] Tests to add: inbox-first / one-measurement-per-pass ordering in the
      Tracker; consumer rule for stale/newer non-`MapCreated` events; Mapper
      acknowledging `LoopDetected` and returning false on
      an empty inbox; `Slam` forwarding `MapperOptions`; 49/50 and 99/100
      feature boundaries; e2e checks of every `FrameTracked` map id.
- [ ] Test robustness: `WaitBlocksUntilNotify` hangs rather than fails if
      `Wait` breaks (relies on ctest `--timeout`); `RunsUntilNoWorkThenSleeps`
      20 ms settle may flake on loaded CI and calls `Notify` needlessly;
      `ObservableDeliversThroughPush` doesn't assert the queue is empty;
      unseeded `Random()` in `libs/test_support/support/test_measurements.h`.
- [ ] Hygiene: include order / unused alias in `event_system_test.cpp`; missing
      `<type_traits>` / `<variant>` includes; `MapId::value` (like `FrameId`)
      has no default initializer; `tracker.h` and `full_slam_common.h` pull in
      heavy headers.

## Review follow-ups (two-view geometry, 2026-10-04)

Deferred minor findings from the per-task reviews.

- [ ] Robustness: `ransac.h` `std::clamp` is UB when `min_iterations >
      max_iterations` (compute bounds once with `std::min/max`);
      `SelectPose` lacks an `inliers.size() == correspondences.size()` guard
      and counts a NaN reprojection error (z exactly 0) as good (use
      `!(err <= max)`); estimator samples larger than `kSampleSize` are
      silently truncated (document or assert); LM rejected-trial / Jacobian
      failure on the first linearization returns `[t]xR` rather than the exact
      input (doc mismatch, harmless).
- [ ] Docs: `uniform_int_distribution` is not reproducible across
      libstdc++/libc++ (seeded results differ per standard library); Ransac
      confidence edge cases; `TwoViewCorrespondences::sigma` has no default
      initializer; homography `Refine` doc should state the H(2,2) = 1 result;
      `plane_normal` of non-selected candidates is flipped without t
      (document "only meaningful for the selected candidate"); an essential
      test comment says ~90 % expected, actual ~83 %.
- [ ] Hygiene: `M_PI` / duplicated `kRadToDeg` (use `std::numbers::pi`);
      repeated `1e-12` literal; Hartley centroid/spread duplicated in
      `Normalize`; two SVDs per homography hypothesis;
      `Transform(col expression)` is ambiguous between `TPoint3DF` /
      `TPoints3DF` overloads (callers must wrap).
- [ ] Tests to add: scene helper checks (planar x2 consistency, outlier range,
      noisy-scene noise level); unseeded `Random()`/`UnitRandom()` in
      `rigid_transformation_test`, point-level inverse round trip; infinity
      and zero-epipolar-line scores pinned exactly (5.991);
      `TrueModelOutscoresPerturbed` with the true H; Ransac exact
      `min_iterations` early stop, `max_iterations` cap, no-positive-score path
      (the 50 % test takes ~2.8 s in Debug); decomposition with negated H and
      several poses, near-degenerate singular-value band; rejection tests
      (`NarrowFrontalPlanar`, `PureRotation`, `TinyBaseline`) should assert the
      reason, and the "H because E failed" branch is untested; wide-FOV scenes
      still draw outliers from ±0.6 (scale with `half_fov_tan`) and the
      refined >= unrefined check holds only at the chosen seed.

## Review follow-ups (monocular initialization, 2026-10-04)

- [ ] Tests: Debug runtime of the mono-init tests (~0.5 s per two-view
      attempt; `PureRotationNeverInitializes` ~18 s) — use cheaper
      `TwoViewOptions` for tests or fewer frames. (2026-10-07: with
      `VOYAHSLAM_OPTIMIZE_TESTS` ON it is 0.24 s and the whole suite 2.3 s;
      this matters only with the option OFF.)
- [ ] Matcher: per-candidate descriptor copy (matters for larger descriptors).

## Library structure (restructure, 2026-10-07)

- [ ] **Descriptor-traits refactor:** template the event, map and viewer code on
      descriptor traits instead of the extractor class, so `voyah_common` no
      longer declares `OrbFeatureExtractor` (its
      definition is in `voyah_algs`; code linking only common that calls
      `DetectAndExtract` gets a link error, not a compile error).
- [ ] **Package follow-ups (Conan package done 2026-10-11, DESIGN §7
      "Build options and packaging"):**
      - Run `test_package` (or the app) on an arm64 Android device; the
        Android `conan create` only cross-builds it.
      - `with_tests=True` only adds gtest; OpenCV and Pangolin still come from
        `/usr/local`, so the tests cannot be built in the Conan cache
        (`conan create -o with_tests=True`) on a machine without them.
      - A `voyahviz` export (it would need `find_dependency(OpenCV)` and
        Pangolin) is not provided: it is a dev tool.
      - **Logs do not reach Android logcat:** the logger
        (`libs/common/src/logging/logger.cpp`) defaults to a stdout sink,
        which Android discards (an app can already pass its own sinks to
        `Logger::Initialize`). Make the default a
        `spdlog::sinks::android_sink_mt` behind `#ifdef __ANDROID__`; `package_info` then needs
        `system_libs = ["log"]` for `voyah_common` on Android.
        Planned as PLAT-01 (Phase 5); the shared `dist_sink_mt` of 0.8.0 means the
        default sink is added in one place (the initial child in `logger.cpp`).
      - **Symbol visibility for shared builds:** the `.so`s export
        everything (about 7000 spdlog/fmt symbols among them). Build with
        `-fvisibility=hidden` / `CXX_VISIBILITY_PRESET hidden` and export
        macros (`GenerateExportHeader`); that would also allow `shared` on
        Windows, which `validate()` rejects today.
      - **Empty `$<LINK_ONLY:>` in the exported `voyah_algs` link
        interface** (`voyahslamTargets.cmake`): left by stb's
        `$<BUILD_INTERFACE:stb::stb>`. Harmless but noisy; link stb in a way
        that leaves no entry (e.g. only its include directories, or an
        internal INTERFACE target that is not exported).
      - The Android consumer steps were checked with CMake 4.0.3 and the
        NDK toolchain file, not with Gradle's CMake 3.22.1 or a real APK.
- [ ] **`libs/test_support/support/synthetic_sequence.h` needs algs**
      (`features/stereo_matcher.h`) but sits in the common-level support root
      (`voyah_test_support` links only `voyah_common`). Only a compile failure in
      a binary that does not link `voyah_algs` enforces it; move it to an
      algs-level support target (or into `libs/algs/tests/support`).
- [ ] **Narrow OpenCV in `voyah_common_tests`:** it links OpenCV only for the
      `calib3d` reference in the Kannala-Brandt test; link just the needed
      component (or replace the reference with stored values).
- [ ] **Watch for a flaky unit test:** one `ctest -L unit` run in Task 7 ended
      with "Errors while running CTest" and was not reproduced (5 × unit,
      2 × integration and later runs green). If it recurs, keep the
      `--output-on-failure` log and find the test.
- [ ] **Clean stale pre-restructure build directories:** the Debug and Release
      trees still contain `src/` and `tests/` build directories from the old
      layout (no longer generated); delete them or re-create the trees.

## Environment

- [ ] g2o build under a desktop clang/libc++ profile (gcc 13 and the Android NDK
      profile, clang 21 + c++_static, are checked; 2026-10-11). Expose more g2o libraries in the recipe only when needed.
- [ ] Local and global bundle adjustment reusing `optimization::BundleAdjust`
      (Mapper keyframe insertion / loop closing; needs a windowed `BaProblem`
      builder with fixed keyframes).
- [ ] BundleAdjust hardening: the all-edges-deactivated path relies on g2o
      returning -1 plus stderr noise; validate `huber_chi2` (> 0, finite);
      handle zero-depth initial points explicitly.
- [ ] g2o recipe `package()`: upstream's CMake config files are installed into the
      package (`lib/cmake`); remove them (`rmdir`) since the recipe declares the
      components itself.
- [ ] **README's OpenCV clone command uses `--branch 5.1.0`, which does not
      exist** (GitHub has tags `5.0.0` and `5.0.0-alpha` only, 2026-10-11).
      The dev machine's OpenCV is branch `5.x` at `20e367198c` (5.1.0-dev),
      which the FAST port and its tests were checked against. Pin the README
      to that commit (or to a release tag once one exists).
- [ ] Second dev machine: build OpenCV 5.x from source into `/usr/local` with
      `WITH_GTK=ON` (Conan no longer provides OpenCV).
- [ ] Recurring: syntax-check all sources with clang-18 + libc++ (clean on
      2026-10-06, 92 sources + 82 public headers; 2026-10-07 each library's
      public headers with only its own and its dependencies' include roots:
      common 37, events 17, algs 23, slam 8, viz 6, clean). The Android NDK arm64
      cross-build of the package exists since 2026-10-11 (README "Android").
