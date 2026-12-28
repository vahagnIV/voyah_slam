# voyah_slam

Lock-free, event-driven, ORB-SLAM3-inspired SLAM library (C++20, Eigen, Conan 2).
Architecture and conventions: `docs/DESIGN.md`; pending work: `docs/TODO.md`.

## Libraries

| Target | Directory | Contents | Depends on |
|---|---|---|---|
| `voyah_common` | `libs/common` | ids, geometry types, cameras and distortion models, grow-only column buffers, logging, image and feature/measurement data types, map storage | Eigen, spdlog |
| `voyah_events` | `libs/events` | event types, pub/sub (`Observable`, `AsyncObserver`, `WorkerThread`) | common, concurrentqueue |
| `voyah_algs` | `libs/algs` | geometry algorithms, estimators, feature extractors and matchers, triangulation, optimization | common (stb, g2o private; no OpenCV) |
| `voyah_slam` | `libs/slam` | Tracker, Mapper, LoopCloser, `Slam` | common, events, algs |
| `voyahslam` | `libs` | umbrella (INTERFACE) linking all four; what apps link | all of the above |
| `voyahviz` | `vizualization` | map viewer and image windows (dev tool) | common, events (OpenCV, Pangolin private) |

Each library has its own include root (`libs/<lib>/include/voyahslam/...`); headers are
still included as `#include <voyahslam/...>`, and a library sees only its own root and
its dependencies' roots, so a lower layer cannot include an upper one.

## Prerequisites

- gcc 13 or clang 18, CMake >= 3.23 (Conan presets; 4.0 used), Conan 2 (`pip install conan`, then
  `conan profile detect` once), Linux (Ubuntu 24.04 tested).
- System packages for the GUI/GL parts: GTK2 dev files (`libgtk2.0-dev`), OpenGL/GLEW/X11
  dev files (`libgl1-mesa-dev libglew-dev libx11-dev libwayland-dev libxkbcommon-dev
  wayland-protocols`), `pkg-config`, `git`.

### OpenCV 5.1 and Pangolin 0.9.3 (not from Conan; built from source into `/usr/local`)

The `voyah_*` libraries do not use OpenCV (since 2026-10-11); it is needed only by the
tests and benchmarks (as a reference) and by `voyahviz`, which the `full_slam` apps use.

The exact configure flags used on the development machine were not recorded; only
`WITH_GTK=ON` is (DESIGN.md section 7). The following is the minimal set this project
needs (`core imgproc features highgui` for OpenCV, `pango_display` for Pangolin):

```
git clone --branch 5.1.0 --depth 1 https://github.com/opencv/opencv.git
cmake -S opencv -B opencv/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
      -DWITH_GTK=ON -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --build opencv/build -j"$(nproc)" && sudo cmake --install opencv/build

git clone --branch v0.9.3 --depth 1 https://github.com/stevenlovegrove/Pangolin.git
cmake -S Pangolin -B Pangolin/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
      -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_PANGOLIN_PYTHON=OFF
cmake --build Pangolin/build -j"$(nproc)" && sudo cmake --install Pangolin/build
sudo ldconfig
```

CMake finds them as `OpenCV 5` (`/usr/local/lib/cmake/opencv5`) and `Pangolin 0.9`.

## One-time: package g2o with Conan

g2o 20241228 is vendored in `third_party/g2o/src/` and packaged by a local recipe as
`g2o/20241228.1@voyah/stable` (upstream tag 20241228, recipe revision `.1`). It must be in your local Conan cache before the project's
`conan install`, otherwise Conan fails with `ERROR: Package 'g2o/20241228.1@voyah/stable' not resolved: Unable to find 'g2o/20241228.1@voyah/stable' in remotes.`
Create both build types (about two minutes each):

```
conan create third_party/g2o --build=missing -s build_type=Debug
conan create third_party/g2o --build=missing -s build_type=Release
```

See `third_party/README.md` for details (license, options, updating).

**Loop closing (2026-10-09) added the `types_sim3` component** to the recipe,
whose version became `20241228.1` (2026-10-10). A machine with only the old
`g2o/20241228` package gets the "not resolved" error above: run both
`conan create` commands, then the project's `conan install` for each build type.

## Build and test

Debug (tree `cmake-build-debug/build/Debug`):

```
conan install . --output-folder=cmake-build-debug --build=missing -pr profiles/linux-gcc13 \
      -s build_type=Debug -o with_tests=True -o with_examples=True
cmake --preset conan-debug
cmake --build cmake-build-debug/build/Debug -j"$(nproc)"
cmake --build cmake-build-debug/build/Debug --target check       # unit tests (~10 s)
cmake --build cmake-build-debug/build/Debug --target check_all   # every test (a few minutes)
```

`check` runs `ctest -L unit`, `check_all` runs every label (`unit`, `integration`, `vocabulary`); both build the
test binaries first. With `VOYAHSLAM_OPTIMIZE_TESTS=ON` (the default) the Debug tree
compiles the libraries and tests with `-O2 -g` and keeps asserts on; configure with
`-DVOYAHSLAM_OPTIMIZE_TESTS=OFF` to step through the code in a debugger. Each library
has its own test binary (`voyah_<lib>_tests`, plus `voyah_integration_tests`,
`voyahviz_tests` and `dataset_reader_tests`).

Release (tree `build/build/Release`):

```
conan install . --output-folder=build --build=missing -pr profiles/linux-gcc13 \
      -o with_tests=True -o with_examples=True
cmake --preset conan-release
cmake --build build/build/Release -j"$(nproc)"
ctest --test-dir build/build/Release -j8 --timeout 120 --output-on-failure
```

The library, tests, examples and the visualization library build in one CMake tree.
The presets come from the Conan-generated `CMakePresets.json`, which `CMakeUserPresets.json`
includes (so the `conan install` must run first).

**With the gRPC observer** (`with_grpc`, off by default; see "gRPC observer"), the Debug tree is
installed with the gRPC profile as host and the plain profile as build profile:

```
conan install . --output-folder=cmake-build-debug --build=missing \
      -pr:h profiles/linux-gcc13-grpc -pr:b profiles/linux-gcc13 -s build_type=Debug \
      -o with_tests=True -o with_examples=True -o with_grpc=True
```

The first such install builds gRPC 1.84.0 from source once (prebuilt binaries exist only for
`gnu17`; about 9 minutes on a 22-core machine). `-pr:b` matters: the `protoc` and `grpc_cpp_plugin`
tools are built for the build profile, which must be the same Release `gnu20` one. The sanitizer
(TSan, ASan) trees stay without `with_grpc`: the Conan gRPC stack is not instrumented.

**Build options.** `conanfile.py` (the package recipe, also used for these dev installs) has
the options `with_tests` and `with_examples` (both False by default). They set the CMake
options `VOYAHSLAM_BUILD_TESTS` and `VOYAHSLAM_BUILD_EXAMPLES` (cache variables in the
generated preset) and add the matching Conan dependencies (gtest; yaml-cpp). With both OFF
only the four libraries are configured, needing just Eigen, spdlog/fmt, concurrentqueue, g2o
and stb:

- `VOYAHSLAM_BUILD_TESTS`: the tests, `voyah_test_support`, the benchmarks, the `check` /
  `check_all` targets; needs GTest and OpenCV.
- `VOYAHSLAM_BUILD_EXAMPLES`: the apps, `voyahviz`, `tools/convert_vocabulary`; needs OpenCV,
  Pangolin and yaml-cpp.

**C++20.** The recipe's `validate()` requires `compiler.cppstd` >= 20 (the public headers
are C++20); the default profile's `gnu17` is rejected. `profiles/linux-gcc13` is the default
profile plus `compiler.cppstd=gnu20` and `build_type=Release` (override with `-s
build_type=Debug`); passing `-s compiler.cppstd=gnu20` with the default profile is
equivalent. Dependencies built for `gnu17` are reused (Conan's cppstd compatibility).

## Install locally (Conan package)

The package is `voyahslam/0.12.3` (options `shared`, default False, and `fPIC`). g2o first
(once per profile and build type; see "One-time: package g2o with Conan"):

```
conan create third_party/g2o --build=missing -pr profiles/linux-gcc13
conan create . --build=missing -pr profiles/linux-gcc13
```

`conan create` builds the four libraries (no tests, no apps) and runs `test_package/`, which
links `voyahslam::voyahslam`, projects through a Brown-Conrady camera and runs a pose
optimization. With `-o shared=True` the libraries are shared, and spdlog and fmt are made
shared too (both are PUBLIC: static copies would end up in `libvoyah_common.so` and in the
consumer). `shared=True` is rejected on Windows (no export macros) and together with
`compiler.libcxx=c++_static` (see "Android"); shared libraries get versioned sonames
(`libvoyah_slam.so.0.12`) and an `$ORIGIN` runpath.

A consumer (`conanfile.txt` with `[requires] voyahslam/0.12.3`, generators `CMakeDeps` and
`CMakeToolchain`) must also build with C++20: install its dependencies with
`-pr profiles/linux-gcc13` (or `-s compiler.cppstd=gnu20`, or a profile of its own that sets
`compiler.cppstd` to 20 / gnu20), otherwise `validate()` rejects the package:

```cmake
find_package(voyahslam REQUIRED CONFIG)
target_link_libraries(app PRIVATE voyahslam::voyahslam)   # or voyahslam::voyah_slam, ...
target_compile_features(app PRIVATE cxx_std_20)
```

Targets: `voyahslam::voyah_common`, `voyahslam::voyah_events`, `voyahslam::voyah_algs`,
`voyahslam::voyah_slam` and the umbrella `voyahslam::voyahslam`. Only the PUBLIC
dependencies' include paths reach the consumer (Eigen, spdlog/fmt, concurrentqueue); g2o and
stb are private (a static consumer links g2o's libraries, without its headers).

Without Conan, `cmake --install` of a build tree installs the same targets with a CMake
package config (`lib/cmake/voyahslam`), which finds Eigen3, spdlog, concurrentqueue and, for
a static build, g2o with `find_dependency`. (The Conan package drops these files: Conan's
CMakeDeps generates the config from the recipe's components.)

## Android (arm64-v8a)

Cross-build with the NDK (r30 tested, at `~/Android/Sdk/ndk/30.0.16248370`; set
`ANDROID_NDK_HOME` to use another) using `profiles/android-arm64` as the host profile. Conan
2.18 does not know clang 21 (NDK r30's), so install `profiles/settings_user.yml` once.
`conan config install` **replaces** an existing `~/.conan2/settings_user.yml` (it does not
merge); if you already have one, add `"21"` to its `compiler.clang.version` list by hand
instead:

```
conan config install profiles/settings_user.yml
conan create third_party/g2o --build=missing -pr:h profiles/android-arm64 -pr:b default
conan create .               --build=missing -pr:h profiles/android-arm64 -pr:b default
```

The profile: `os=Android`, `os.api_level=24`, `arch=armv8`, `compiler=clang` 21,
`compiler.libcxx=c++_static`, `compiler.cppstd=20`, `build_type=Release`, and
`tools.android:ndk_path`. All dependencies (Conan Center's eigen, spdlog, fmt,
concurrentqueue, stb; our g2o) build unpatched. `test_package` is cross-built but not run
(`can_run` is false). `voyah_algs` compiles the NEON FAST kernel
(`CMAKE_SYSTEM_PROCESSOR` is `aarch64`); no x86 code is built.

- **API level 24** (Android 7.0): the default minSdk of new Android Studio projects and above
  NDK r30's minimum (21); the library needs nothing newer. The app's `minSdkVersion` must be
  >= the profile's `os.api_level`; change both together.
- **`c++_static` (user decision, 2026-10-11).** The app has a single JNI `.so`, which links
  the static voyahslam libraries and is built with `ANDROID_STL=c++_static`. NDK rule:
  `c++_static` is safe only while the app has **exactly one** shared library containing C++.
  If a second one is ever added (another JNI library, a prebuilt C++ `.so`), every library
  and the package must switch to `c++_shared` (`compiler.libcxx=c++_shared`, and package
  `libc++_shared.so` in the APK); otherwise each `.so` has its own copy of libc++ (separate
  heaps for `new`/`delete` across the boundary, duplicated globals, broken exceptions and
  RTTI between them).

### Using the package from an Android app (Gradle + CMake)

1. Install the Android dependencies into a folder the app's CMake will read (once, and again
   after `conan create` of a new voyahslam version). From this repository:

   ```
   conan install --requires=voyahslam/0.12.3 -g CMakeDeps \
         -pr:h profiles/android-arm64 -pr:b default \
         --output-folder=<app>/app/src/main/cpp/voyahslam-deps
   ```

2. The app's `app/src/main/cpp/CMakeLists.txt`:

   ```cmake
   cmake_minimum_required(VERSION 3.22.1)
   project(app_jni CXX)
   find_package(voyahslam REQUIRED CONFIG)
   add_library(app_jni SHARED jni.cpp)
   target_compile_features(app_jni PRIVATE cxx_std_20)
   target_link_libraries(app_jni PRIVATE voyahslam::voyahslam android log)
   ```

3. `app/build.gradle.kts`:

   ```kotlin
   android {
       ndkVersion = "30.0.16248370"
       defaultConfig {
           minSdk = 24                       // >= the profile's os.api_level
           ndk { abiFilters += "arm64-v8a" }
           externalNativeBuild {
               cmake {
                   val deps = file("src/main/cpp/voyahslam-deps").absolutePath
                   arguments += listOf(
                       "-DANDROID_STL=c++_static",
                       "-DCMAKE_FIND_ROOT_PATH=$deps",
                       "-DCMAKE_MAP_IMPORTED_CONFIG_DEBUG=Release",
                   )
               }
           }
       }
       externalNativeBuild {
           cmake { path = file("src/main/cpp/CMakeLists.txt") }
       }
   }
   ```

- **`CMAKE_FIND_ROOT_PATH`, not `CMAKE_PREFIX_PATH`:** the NDK toolchain sets
  `CMAKE_FIND_ROOT_PATH_MODE_PACKAGE=ONLY`, which re-roots every search path under the
  sysroot, so a deps folder on `CMAKE_PREFIX_PATH` is not found ("Could not find a package
  configuration file provided by voyahslam").
- **`CMAKE_MAP_IMPORTED_CONFIG_DEBUG=Release`:** the package and its dependencies are built
  Release only; Gradle's debug variant configures with `CMAKE_BUILD_TYPE=Debug`, and
  CMakeDeps' targets then carry no include directories or libraries for that configuration
  (`'voyahslam/geometry/camera.h' file not found`). The map makes Debug use the Release
  binaries.

Checked on 2026-10-11 with the NDK's `build/cmake/android.toolchain.cmake` (CMake 4.0.3,
Ninja, `ANDROID_ABI=arm64-v8a`, `ANDROID_PLATFORM=24`): a JNI `.so` calling `OptimizePose`
links for Debug and Release, with no `libc++_shared.so` dependency. Without either flag it
fails as described. Gradle's own CMake (Android SDK `cmake;3.22.1`) and an APK build were not
run.

## Running the apps

Datasets are EuRoC-layout directories (TUM-VI, e.g. `dataset-corridor1_1024_16`, or EuRoC MAV).
Supported camera distortion models: `equidistant` (Kannala-Brandt fisheye), Brown-Conrady
(`radial-tangential` / `radtan` / `plumb_bob`, 4 or 5 coefficients) and `none`. EuRoC MAV has
not yet been run end to end (see `docs/TODO.md`).

```
build/build/Release/examples/full_slam/monocular_full_slam <dataset_root> [options]
build/build/Release/examples/full_slam/binocular_full_slam <dataset_root> [options]
```

- `--rate=R`: playback speed (1 = real time, 0 = as fast as possible)
- `--max-frames=N`: stop after N frames
- `--show`: show frames with keypoints (q / Esc quits)
- `--viewer`: open the Pangolin 3D map viewer
- `--trajectory_out <file>`: write the tracked poses (TUM format, camera-to-world); `tools/ate.py
  <file> <dataset_root>/mav0/mocap0/data.csv` reports the ATE against the mocap (the largest map;
  `--map ID` picks one, e.g. the map that survives a merge)
- `--vocabulary <file.bin>`: bag-of-words vocabulary in our binary format (see below); without it
  the Mapper matches by brute force when triangulating, which is much slower
- `--loop_closing`: enable loop closing (needs `--vocabulary`). Off by default (opt-in): since
  0.10.0 a loop or merge whose Sim3 disagrees with the odometry path is dropped, and the Mapper
  verifies every correction on a copy of the map before publishing it, so on TUM-VI corridor1 none
  of the documented same-heading look-alikes was corrected in 10 runs (ATE below the baseline in
  every run; see `docs/DESIGN.md` "Smoke, look-alike rejection"). Known limit: the stereo
  start-room return is never detected (place recogniser, `docs/TODO.md`), so it is not closed in
  stereo; mono closes it where it detects it. Memory is about 2x the baseline. With it the maps are
  also merged: a lost map of at least 10 Frames is kept inactive and merged with the active map
  when the camera revisits it (ORB-SLAM3's Atlas); without it every lost map is discarded; the
  apps print the maps left and the merges at the end
- `--no_global_ba`: with `--loop_closing`, correct loops by the essential graph only. By default a
  global BA (ORB-SLAM3's, in its own thread) follows each loop correction. Since 0.11.0 a global BA
  run is bounded by a time budget (30 s by default, see `--gba_time_budget`): on a full corridor1
  map the longest run took 30.5-35.3 s (up to about 85 s in stereo before), and a run cut by the
  budget publishes its last finished iteration, which may not have converged. The global BA keeps
  one more copy of the map: loop closing's peak memory is still about 2.3x (mono) and 2x (stereo)
  of a run without it (about 2.2 / 2.9 GB on corridor1); there is no memory budget. The app prints
  "Global BA: on" only when it runs (it needs `--loop_closing` and `--vocabulary`)
- `--gba_time_budget=S`: the global BA time budget in seconds per run (S > 0, `inf` = unbounded).
  Default: the library's (30 s). The run stops after the first LM iteration that finishes past the
  budget; the stop request of `Slam::Stop()` also cuts an iteration in progress
- `--drop_frames a:b`: feed frames a..b (inclusive, 0-based) without features (a simulated blackout).
  May be given more than once: each range is dropped (two blackouts, for example)
- `--keep_lost_maps`: keep a lost map of at least 10 Frames inactive (instead of discarding it) so a
  lost Tracker can relocalize into it, without loop closing (ORB-SLAM3's Atlas; needs
  `--vocabulary`). The Mapper then makes that map active again and sets the lost one aside. The
  apps print "Map reactivations: N" and "Reactivation requests: N" at the end (the requests are
  the Tracker's `RelocalizedInMap` events, the reactivations the ones the Mapper carried out).
  Off by default
- `--max_old_maps=N`: keep at most N inactive maps, with `--keep_lost_maps` and with
  `--loop_closing` (N >= 1; the smallest is dropped first, the first map is protected). Default:
  the library's (4); 0 is rejected ("Error: ...", exit 1). Each kept map stays in every replica:
  on corridor1 a map of about 1450 Frames costs about 1.5 GB (mono) to 1.7 GB (stereo) with loop
  closing, so a session with tight memory sets N lower
- `--reloc_max_candidates=N`: relocalization verifies at most the N best-scoring candidate Frames
  per attempt, across all searched maps (N >= 1). Default: the library's (16); 0 is rejected
  ("Error: ...", exit 1)
- `--pnp_solver=p3p|mlpnp`: the minimal PnP solver of relocalization's RANSAC: Lambda Twist P3P
  (the default) or MLPnP (written from the paper; 6 points, bearing covariances). Anything else
  prints the usage and exits with 1. Without the flag the library's default applies. The Tracker's
  debug lines for each relocalization attempt end in `in X ms`, so the two solvers can be compared
  on blackout runs (`--drop_frames`; `docs/DESIGN.md` "MLPnP study (Phase 3, M6)")
- `--loop_csv <file>`: with `--loop_closing`, write the loop diagnosis as CSV: one row per loop or
  merge candidate the LoopCloser evaluated (`candidate`, with the counts of every gate it reached,
  the drift residual and the gate that rejected it), per published loop (`detected`) and per
  correction the Mapper dropped (`rejected`), each with the Frames' timestamps so a row maps to an
  image index. The app prints "loop csv: N rows written to <file>". `tools/loop_report.py` turns
  one or more of these files into the diagnosis report (see below)
- `--loop_dry_run`: with `--loop_closing`, a measurement mode: every loop and merge correction is
  attempted on a copy of the map, measured and discarded, so the map is never corrected (the
  Mapper logs "Loop dry run:" and `--loop_csv` gets a `rejected` row with reason `DryRun`). The app
  prints "Loop dry run: on". Without `--loop_closing` it changes nothing
- `--queue_csv <file>`: write the Tracker's input queue after every fed frame, one CSV row
  (`frame,wall_s,video_s,pending,fed,processed,behind_frames,behind_s`; `behind_s` is the
  timestamp of the last fed frame minus that of the last processed one). Without the flag the
  queue is still sampled: every progress line ends in "tracker queue N, behind F frames (S s of
  video)", and the summary prints "tracker queue: mean, max, max behind, at end of playback,
  drained X s after playback". `Track()` never drops a measurement, so a Tracker slower than the
  feed shows here as a growing queue

Corridor1 runs and the loop diagnosis. `tools/corridor1_runs.sh <mono|stereo> <label> <count>
[app flags]` runs an app on corridor1 `count` times, one at a time, and scores each trajectory
(`tools/ate.py`); the token `RUNDIR` in an app flag is replaced by the run's own directory, so
`--loop_csv RUNDIR/loops.csv` gives every run its own CSV. `tools/loop_report.py <run_dir>...
--dataset <root> --reference <trajectory.txt> [--mode mono|stereo] [--markdown]` reads the runs'
`loops.csv` and `app.log` and prints, symptom first, whether the documented corridor1 look-alikes
and the return to the start room were corrected, every published loop with its reference distance
and class, and the per-class distributions of the drift residual and the outlier share.

### Vocabulary (ORB-SLAM3's `ORBvoc.txt`)

The vocabulary is not in this repository. Download `Vocabulary/ORBvoc.txt.tar.gz` from
[github.com/UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3), extract it, and convert
it once to the binary format (about 0.8 s; the 145 MB text becomes a 48 MB binary that loads in
about 0.13 s):

```
tar -xzf ORBvoc.txt.tar.gz
build/build/Release/tools/convert_vocabulary/convert_vocabulary ORBvoc.txt ORBvoc.bin
build/build/Release/examples/full_slam/monocular_full_slam <dataset_root> --vocabulary ORBvoc.bin
```

`convert_vocabulary` reloads the binary and verifies it against the text. The vocabulary's
licence terms are not settled (`docs/TODO.md`), so do not commit or redistribute it. The DBoW2 equivalence test
(ctest label `vocabulary`) runs only when `VOYAHSLAM_ORBVOC` points to `ORBvoc.txt`:

```
VOYAHSLAM_ORBVOC=/path/to/ORBvoc.txt ctest --test-dir build/build/Release -L vocabulary
```

## Feature mask

Since 0.11.1 a caller can pass a per-frame mask with each image to
`OrbFeatureExtractor::DetectAndExtract`, to keep keypoints off regions it does not want tracked or
mapped (grass, other cars, the vehicle's own bonnet). The library does no segmentation: the mask
comes from the caller's own code. One call per camera, so a stereo rig passes the left mask with
the left image and the right mask with the right image.

```cpp
// mask: images::TImageU8Gray of exactly the image's size; nonzero = drop keypoints here, 0 = keep.
// Every pixel must be written (an Image(width, height) is uninitialised).
auto features = extractor.DetectAndExtract(image, number_of_features, workspace, mask);
auto wider = extractor.DetectAndExtract(image, number_of_features, workspace, mask, /*mask_margin=*/8);
```

- A keypoint is dropped when the pixel nearest to its centre is masked. With the optional
  `mask_margin` (default 0, in level-0 pixels, a square window) it is also dropped when any masked
  pixel lies within the margin.
- A masked frame returns fewer features: nothing is redistributed to the unmasked area. Apart from
  the dropped keypoints the result equals the result without a mask; an all-zero mask gives the
  result without a mask bit for bit.
- A mask of another size than the image throws `std::invalid_argument` (in every build).
- The example apps take no mask yet (planned in `docs/TODO.md`); they call the overloads without
  one, which are unchanged.

## gRPC observer

Since 0.12.1 an optional library, `voyah_grpc`, lets another process (on the same machine or
another one) watch a running SLAM: the library's events (poses, tracking state, map changes,
loop closures), the map itself and the camera images. It is one-way and read-only: a client
subscribes and receives, nothing a client sends changes SLAM, and a slow or stalled client never
slows SLAM, the server or the other clients. A client that connects late gets a snapshot of the
map first and then the live events, so its copy of the map ends up equal to the SLAM's.

Enable it with the Conan option `with_grpc` (`conan create . --build=missing -pr:h
profiles/linux-gcc13 -pr:b profiles/linux-gcc13 -o with_grpc=True`; static and shared both work).
For Android: `conan create . --build=missing -pr:h profiles/android-arm64 -pr:b profiles/linux-gcc13
-o with_grpc=True` (with `-pr:b default` the build-context protobuf fails to configure).
The package then has the extra component `voyahslam::voyah_grpc`, which a consumer links next to
`voyahslam::voyahslam`; gRPC, protobuf, libpng and libjpeg-turbo are used only inside it, and the
default package and the Android package never depend on them. The first build compiles gRPC from
source (see "Build and test").

Server side (headers `voyahslam/remote/`): create a `remote::ObserverServer`, keep the
subscriptions returned by `Attach(slam)` in a vector declared before the `Slam` (Attach before
`slam.Start()`), call `Start()` (the port bound is `port()`), call `PublishImage(timestamp,
camera, image)` right after `Track()` for every camera whose image clients should see, and `Stop()`
after `Slam::Stop()`. Client side: a `remote::ObserverClient` with the server's address,
`Subscribe(handlers, options)` for the events and `SubscribeImages(handlers, options)` for the
images. The handlers run on the client's reader threads. `StreamOptions` chooses what comes
(`Everything()` is the default; `MapAndPoses()` is the light stream a viewer needs; event types,
omitted measurements or descriptors), `ImageStreamOptions` the cameras, every Nth image, a
downscale factor (default 2) and raw, PNG or JPEG. A `remote::AtlasMirror` rebuilds the map from
the stream (its `MakeHandlers` plugs into the client), and a `remote::ImageStore` finds the image
of an event by timestamp and camera.

**Security.** The stream has no TLS and no authentication. The server listens on loopback
(`127.0.0.1`, a port the operating system chooses) unless the app passes another address, and
then logs a warning, because anyone who can reach the port sees the map and the camera images.
To watch from another machine, keep the default and tunnel it:

```
ssh -N -L 50051:127.0.0.1:50051 user@slam-machine      # the app serves on 127.0.0.1:50051
grpc_observer_monitor 127.0.0.1:50051 --wait
```

TLS, authentication and clients in other languages are not part of this release (`docs/TODO.md`).

**Example apps.** In a `with_grpc` build both full-SLAM apps take `--grpc=ADDRESS` (for example
`--grpc=127.0.0.1:50051`) and `--grpc_linger=S` (keep serving S seconds after the run), publish
their camera images and print the address they listen on. `examples/grpc_observer/grpc_observer_monitor`
is a small console client: it prints the server's hello, counts the events, mirrors the map with
an `AtlasMirror` and prints the images it receives (`--stream=everything|map-and-poses|tracking`,
`--images=off|raw|png|jpeg`, `--downscale`, `--every`, `--wait`, `--seconds`). Without `with_grpc`
the apps are unchanged and refuse `--grpc` with a message.

## License

voyahslam is free software under the GNU General Public License, version 3 or (at your option)
any later version (`GPL-3.0-or-later`): see `LICENSE`. Part of the ORB extractor is derived from
ORB-SLAM3 (GPLv3), which is why the whole library is GPL. Code derived from OpenCV, FAST and
DBoW2 keeps its original notice; `THIRD_PARTY_NOTICES.md` lists every source and the licences of
the linked libraries. The Conan package ships both files under `licenses/`.
