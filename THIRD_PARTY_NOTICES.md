# Third-party notices

voyahslam is licensed under the GNU General Public License, version 3 or (at
your option) any later version (`GPL-3.0-or-later`, see `LICENSE`).

It contains code derived from the works below. Each source file keeps the
original notice; this file lists them in one place.

## Code in this repository

| Work | Licence | Where | How |
|---|---|---|---|
| ORB-SLAM3 (Campos, Elvira, Gómez Rodríguez, Montiel, Tardós; Mur-Artal), University of Zaragoza | GPL-3.0-or-later | `libs/algs/src/features/orb/extract_node.*`, `orb/quad_tree_distributor.*`, `features/orb_feature_extractor.cpp` | Port of `ORBextractor.cc` (`ExtractorNode`, `DistributeOctTree`, `ComputeKeyPointsOctTree`, the per-level feature budget), via slamlab2 |
| OpenCV ORB (`modules/features2d/src/orb.cpp`), Willow Garage | BSD-3-Clause | `features/orb_feature_extractor.cpp` (`UMax`, `PATTERN`) | The ORB sampling pattern and the circular patch bounds |
| OpenCV FAST (`modules/features/src/fast.cpp`, `fast_score.cpp`), OpenCV contributors | Apache-2.0 | `libs/algs/src/features/fast/` | Bit-exact port |
| FAST, Edward Rosten | BSD-3-Clause | `libs/algs/src/features/fast/` | Original FAST code contributed to OpenCV |
| DBoW2, Dorian Gálvez-López | BSD-style, 4 clauses (see below) | `libs/algs/include/voyahslam/bow/vocabulary.h`, `libs/algs/src/bow/vocabulary_io.cpp` | Port of `TemplatedVocabulary` (as modified in ORB-SLAM3) |
| g2o, Rainer Kümmerle et al. | BSD-2-Clause | `third_party/g2o/src/` (vendored, unmodified) | Only the BSD parts are built; upstream `LICENSE` packaged with g2o |

Lambda Twist P3P (Persson, Nordberg 2018, `libs/algs/src/geometry/pnp.cpp`) follows
the authors' reference for its cubic root step; its provenance is still to be
checked (`docs/TODO.md`). The rest of the SLAM pipeline follows ORB-SLAM3's
design and has not been audited file by file for translated code
(`docs/TODO.md`); under GPL-3.0-or-later such code is allowed, but its notice
must be kept.

## Libraries the package links

| Library | Licence |
|---|---|
| Eigen 3.4 | MPL-2.0 |
| spdlog / fmt | MIT |
| moodycamel concurrentqueue | BSD-2-Clause or BSL-1.0 |
| stb | MIT or public domain |
| g2o (BSD parts) | BSD-2-Clause |

With the Conan option `with_grpc=True` (the optional `voyah_grpc` library only; the default and
the Android packages do not contain them), the package also links:

| Library | Licence |
|---|---|
| gRPC | Apache-2.0 |
| Protocol Buffers | BSD-3-Clause |
| Abseil | Apache-2.0 |
| RE2 | BSD-3-Clause |
| c-ares | MIT |
| OpenSSL 3 | Apache-2.0 |
| zlib | Zlib |
| libpng | PNG Reference Library License version 2 |
| libjpeg-turbo | IJG License, BSD-3-Clause and Zlib |

Tests, examples and tools also use GoogleTest (BSD-3-Clause), OpenCV
(Apache-2.0), Pangolin (MIT) and yaml-cpp (MIT); none of them is part of the
package.

## Data not in this repository

`ORBvoc.txt` (the pretrained ORB vocabulary) comes from the ORB-SLAM3
repository and is not committed here. Its terms are not settled; see
`docs/TODO.md` before distributing it.

## DBoW2 clause 3

DBoW2's licence asks that "the original author of the work must be notified of
any redistribution of source code or in binary form". This is an extra
condition beyond the GPL; notify the author before distributing voyahslam
(`docs/TODO.md`).
