// Derived from ORB-SLAM3 (src/ORBextractor.cc: ExtractorNode, DistributeOctTree,
// ComputeKeyPointsOctTree and the per-level feature budget), ported via slamlab2.
// Original notice:
//
// This file is part of ORB-SLAM3
//
// Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
// José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
// Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós,
// University of Zaragoza.
//
// ORB-SLAM3 is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version.
//
// ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY
// WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
// A PARTICULAR PURPOSE. See the GNU General Public License for more details.
//
// voyahslam is distributed under the same licence (GPL-3.0-or-later, see LICENSE).

#include "voyahslam/features/orb_feature_extractor.h"
#include "voyahslam/features/fast.h"
#include "voyahslam/images/filter.h"
#include "voyahslam/images/gaussian_blur.h"
#include "orb/extract_node.h"
#include "orb/quad_tree_distributor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>
#if defined(AVX2) || defined(__AVX2__)
#include <immintrin.h>
#endif

namespace voyahslam::features {

static constexpr int HALF_PATCH_SIZE = 15;
static constexpr int PATCH_SIZE = 31;
// Side of the grid cell FAST runs on (ComputePointsPerLevel). A level needs the patch border
// plus at least one cell, which is OrbFeatureExtractor::MinLevelSize().
static constexpr int FAST_CELL_SIZE = 35;
static_assert(PATCH_SIZE + FAST_CELL_SIZE == OrbFeatureExtractor::MinLevelSize());
static const int UMax[HALF_PATCH_SIZE + 1] = {15, 15, 15, 15, 14, 14, 14, 13,
                                              13, 12, 11, 10, 9,  8,  6,  3};

// The ORB sampling pattern (UMax above and PATTERN below) is OpenCV's
// bit_pattern_31 and umax from modules/features2d/src/orb.cpp, under this
// notice:
//
// Software License Agreement (BSD License)
//
//  Copyright (c) 2009, Willow Garage, Inc.
//  All rights reserved.
//
//  Redistribution and use in source and binary forms, with or without
//  modification, are permitted provided that the following conditions
//  are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above
//     copyright notice, this list of conditions and the following
//     disclaimer in the documentation and/or other materials provided
//     with the distribution.
//   * Neither the name of the Willow Garage nor the names of its
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
//  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
//  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
//  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
//  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
//  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
//  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
//  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
//  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
//  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
//  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
static const geometry::TPoint2DI PATTERN[512] = {
    geometry::TPoint2DI(8, -3),    geometry::TPoint2DI(9, 5),
    geometry::TPoint2DI(4, 2),     geometry::TPoint2DI(7, -12),
    geometry::TPoint2DI(-11, 9),   geometry::TPoint2DI(-8, 2),
    geometry::TPoint2DI(7, -12),   geometry::TPoint2DI(12, -13),
    geometry::TPoint2DI(2, -13),   geometry::TPoint2DI(2, 12),
    geometry::TPoint2DI(1, -7),    geometry::TPoint2DI(1, 6),
    geometry::TPoint2DI(-2, -10),  geometry::TPoint2DI(-2, -4),
    geometry::TPoint2DI(-13, -13), geometry::TPoint2DI(-11, -8),
    geometry::TPoint2DI(-13, -3),  geometry::TPoint2DI(-12, -9),
    geometry::TPoint2DI(10, 4),    geometry::TPoint2DI(11, 9),
    geometry::TPoint2DI(-13, -8),  geometry::TPoint2DI(-8, -9),
    geometry::TPoint2DI(-11, 7),   geometry::TPoint2DI(-9, 12),
    geometry::TPoint2DI(7, 7),     geometry::TPoint2DI(12, 6),
    geometry::TPoint2DI(-4, -5),   geometry::TPoint2DI(-3, 0),
    geometry::TPoint2DI(-13, 2),   geometry::TPoint2DI(-12, -3),
    geometry::TPoint2DI(-9, 0),    geometry::TPoint2DI(-7, 5),
    geometry::TPoint2DI(12, -6),   geometry::TPoint2DI(12, -1),
    geometry::TPoint2DI(-3, 6),    geometry::TPoint2DI(-2, 12),
    geometry::TPoint2DI(-6, -13),  geometry::TPoint2DI(-4, -8),
    geometry::TPoint2DI(11, -13),  geometry::TPoint2DI(12, -8),
    geometry::TPoint2DI(4, 7),     geometry::TPoint2DI(5, 1),
    geometry::TPoint2DI(5, -3),    geometry::TPoint2DI(10, -3),
    geometry::TPoint2DI(3, -7),    geometry::TPoint2DI(6, 12),
    geometry::TPoint2DI(-8, -7),   geometry::TPoint2DI(-6, -2),
    geometry::TPoint2DI(-2, 11),   geometry::TPoint2DI(-1, -10),
    geometry::TPoint2DI(-13, 12),  geometry::TPoint2DI(-8, 10),
    geometry::TPoint2DI(-7, 3),    geometry::TPoint2DI(-5, -3),
    geometry::TPoint2DI(-4, 2),    geometry::TPoint2DI(-3, 7),
    geometry::TPoint2DI(-10, -12), geometry::TPoint2DI(-6, 11),
    geometry::TPoint2DI(5, -12),   geometry::TPoint2DI(6, -7),
    geometry::TPoint2DI(5, -6),    geometry::TPoint2DI(7, -1),
    geometry::TPoint2DI(1, 0),     geometry::TPoint2DI(4, -5),
    geometry::TPoint2DI(9, 11),    geometry::TPoint2DI(11, -13),
    geometry::TPoint2DI(4, 7),     geometry::TPoint2DI(4, 12),
    geometry::TPoint2DI(2, -1),    geometry::TPoint2DI(4, 4),
    geometry::TPoint2DI(-4, -12),  geometry::TPoint2DI(-2, 7),
    geometry::TPoint2DI(-8, -5),   geometry::TPoint2DI(-7, -10),
    geometry::TPoint2DI(4, 11),    geometry::TPoint2DI(9, 12),
    geometry::TPoint2DI(0, -8),    geometry::TPoint2DI(1, -13),
    geometry::TPoint2DI(-13, -2),  geometry::TPoint2DI(-8, 2),
    geometry::TPoint2DI(-3, -2),   geometry::TPoint2DI(-2, 3),
    geometry::TPoint2DI(-6, 9),    geometry::TPoint2DI(-4, -9),
    geometry::TPoint2DI(8, 12),    geometry::TPoint2DI(10, 7),
    geometry::TPoint2DI(0, 9),     geometry::TPoint2DI(1, 3),
    geometry::TPoint2DI(7, -5),    geometry::TPoint2DI(11, -10),
    geometry::TPoint2DI(-13, -6),  geometry::TPoint2DI(-11, 0),
    geometry::TPoint2DI(10, 7),    geometry::TPoint2DI(12, 1),
    geometry::TPoint2DI(-6, -3),   geometry::TPoint2DI(-6, 12),
    geometry::TPoint2DI(10, -9),   geometry::TPoint2DI(12, -4),
    geometry::TPoint2DI(-13, 8),   geometry::TPoint2DI(-8, -12),
    geometry::TPoint2DI(-13, 0),   geometry::TPoint2DI(-8, -4),
    geometry::TPoint2DI(3, 3),     geometry::TPoint2DI(7, 8),
    geometry::TPoint2DI(5, 7),     geometry::TPoint2DI(10, -7),
    geometry::TPoint2DI(-1, 7),    geometry::TPoint2DI(1, -12),
    geometry::TPoint2DI(3, -10),   geometry::TPoint2DI(5, 6),
    geometry::TPoint2DI(2, -4),    geometry::TPoint2DI(3, -10),
    geometry::TPoint2DI(-13, 0),   geometry::TPoint2DI(-13, 5),
    geometry::TPoint2DI(-13, -7),  geometry::TPoint2DI(-12, 12),
    geometry::TPoint2DI(-13, 3),   geometry::TPoint2DI(-11, 8),
    geometry::TPoint2DI(-7, 12),   geometry::TPoint2DI(-4, 7),
    geometry::TPoint2DI(6, -10),   geometry::TPoint2DI(12, 8),
    geometry::TPoint2DI(-9, -1),   geometry::TPoint2DI(-7, -6),
    geometry::TPoint2DI(-2, -5),   geometry::TPoint2DI(0, 12),
    geometry::TPoint2DI(-12, 5),   geometry::TPoint2DI(-7, 5),
    geometry::TPoint2DI(3, -10),   geometry::TPoint2DI(8, -13),
    geometry::TPoint2DI(-7, -7),   geometry::TPoint2DI(-4, 5),
    geometry::TPoint2DI(-3, -2),   geometry::TPoint2DI(-1, -7),
    geometry::TPoint2DI(2, 9),     geometry::TPoint2DI(5, -11),
    geometry::TPoint2DI(-11, -13), geometry::TPoint2DI(-5, -13),
    geometry::TPoint2DI(-1, 6),    geometry::TPoint2DI(0, -1),
    geometry::TPoint2DI(5, -3),    geometry::TPoint2DI(5, 2),
    geometry::TPoint2DI(-4, -13),  geometry::TPoint2DI(-4, 12),
    geometry::TPoint2DI(-9, -6),   geometry::TPoint2DI(-9, 6),
    geometry::TPoint2DI(-12, -10), geometry::TPoint2DI(-8, -4),
    geometry::TPoint2DI(10, 2),    geometry::TPoint2DI(12, -3),
    geometry::TPoint2DI(7, 12),    geometry::TPoint2DI(12, 12),
    geometry::TPoint2DI(-7, -13),  geometry::TPoint2DI(-6, 5),
    geometry::TPoint2DI(-4, 9),    geometry::TPoint2DI(-3, 4),
    geometry::TPoint2DI(7, -1),    geometry::TPoint2DI(12, 2),
    geometry::TPoint2DI(-7, 6),    geometry::TPoint2DI(-5, 1),
    geometry::TPoint2DI(-13, 11),  geometry::TPoint2DI(-12, 5),
    geometry::TPoint2DI(-3, 7),    geometry::TPoint2DI(-2, -6),
    geometry::TPoint2DI(7, -8),    geometry::TPoint2DI(12, -7),
    geometry::TPoint2DI(-13, -7),  geometry::TPoint2DI(-11, -12),
    geometry::TPoint2DI(1, -3),    geometry::TPoint2DI(12, 12),
    geometry::TPoint2DI(2, -6),    geometry::TPoint2DI(3, 0),
    geometry::TPoint2DI(-4, 3),    geometry::TPoint2DI(-2, -13),
    geometry::TPoint2DI(-1, -13),  geometry::TPoint2DI(1, 9),
    geometry::TPoint2DI(7, 1),     geometry::TPoint2DI(8, -6),
    geometry::TPoint2DI(1, -1),    geometry::TPoint2DI(3, 12),
    geometry::TPoint2DI(9, 1),     geometry::TPoint2DI(12, 6),
    geometry::TPoint2DI(-1, -9),   geometry::TPoint2DI(-1, 3),
    geometry::TPoint2DI(-13, -13), geometry::TPoint2DI(-10, 5),
    geometry::TPoint2DI(7, 7),     geometry::TPoint2DI(10, 12),
    geometry::TPoint2DI(12, -5),   geometry::TPoint2DI(12, 9),
    geometry::TPoint2DI(6, 3),     geometry::TPoint2DI(7, 11),
    geometry::TPoint2DI(5, -13),   geometry::TPoint2DI(6, 10),
    geometry::TPoint2DI(2, -12),   geometry::TPoint2DI(2, 3),
    geometry::TPoint2DI(3, 8),     geometry::TPoint2DI(4, -6),
    geometry::TPoint2DI(2, 6),     geometry::TPoint2DI(12, -13),
    geometry::TPoint2DI(9, -12),   geometry::TPoint2DI(10, 3),
    geometry::TPoint2DI(-8, 4),    geometry::TPoint2DI(-7, 9),
    geometry::TPoint2DI(-11, 12),  geometry::TPoint2DI(-4, -6),
    geometry::TPoint2DI(1, 12),    geometry::TPoint2DI(2, -8),
    geometry::TPoint2DI(6, -9),    geometry::TPoint2DI(7, -4),
    geometry::TPoint2DI(2, 3),     geometry::TPoint2DI(3, -2),
    geometry::TPoint2DI(6, 3),     geometry::TPoint2DI(11, 0),
    geometry::TPoint2DI(3, -3),    geometry::TPoint2DI(8, -8),
    geometry::TPoint2DI(7, 8),     geometry::TPoint2DI(9, 3),
    geometry::TPoint2DI(-11, -5),  geometry::TPoint2DI(-6, -4),
    geometry::TPoint2DI(-10, 11),  geometry::TPoint2DI(-5, 10),
    geometry::TPoint2DI(-5, -8),   geometry::TPoint2DI(-3, 12),
    geometry::TPoint2DI(-10, 5),   geometry::TPoint2DI(-9, 0),
    geometry::TPoint2DI(8, -1),    geometry::TPoint2DI(12, -6),
    geometry::TPoint2DI(4, -6),    geometry::TPoint2DI(6, -11),
    geometry::TPoint2DI(-10, 12),  geometry::TPoint2DI(-8, 7),
    geometry::TPoint2DI(4, -2),    geometry::TPoint2DI(6, 7),
    geometry::TPoint2DI(-2, 0),    geometry::TPoint2DI(-2, 12),
    geometry::TPoint2DI(-5, -8),   geometry::TPoint2DI(-5, 2),
    geometry::TPoint2DI(7, -6),    geometry::TPoint2DI(10, 12),
    geometry::TPoint2DI(-9, -13),  geometry::TPoint2DI(-8, -8),
    geometry::TPoint2DI(-5, -13),  geometry::TPoint2DI(-5, -2),
    geometry::TPoint2DI(8, -8),    geometry::TPoint2DI(9, -13),
    geometry::TPoint2DI(-9, -11),  geometry::TPoint2DI(-9, 0),
    geometry::TPoint2DI(1, -8),    geometry::TPoint2DI(1, -2),
    geometry::TPoint2DI(7, -4),    geometry::TPoint2DI(9, 1),
    geometry::TPoint2DI(-2, 1),    geometry::TPoint2DI(-1, -4),
    geometry::TPoint2DI(11, -6),   geometry::TPoint2DI(12, -11),
    geometry::TPoint2DI(-12, -9),  geometry::TPoint2DI(-6, 4),
    geometry::TPoint2DI(3, 7),     geometry::TPoint2DI(7, 12),
    geometry::TPoint2DI(5, 5),     geometry::TPoint2DI(10, 8),
    geometry::TPoint2DI(0, -4),    geometry::TPoint2DI(2, 8),
    geometry::TPoint2DI(-9, 12),   geometry::TPoint2DI(-5, -13),
    geometry::TPoint2DI(0, 7),     geometry::TPoint2DI(2, 12),
    geometry::TPoint2DI(-1, 2),    geometry::TPoint2DI(1, 7),
    geometry::TPoint2DI(5, 11),    geometry::TPoint2DI(7, -9),
    geometry::TPoint2DI(3, 5),     geometry::TPoint2DI(6, -8),
    geometry::TPoint2DI(-13, -4),  geometry::TPoint2DI(-8, 9),
    geometry::TPoint2DI(-5, 9),    geometry::TPoint2DI(-3, -3),
    geometry::TPoint2DI(-4, -7),   geometry::TPoint2DI(-3, -12),
    geometry::TPoint2DI(6, 5),     geometry::TPoint2DI(8, 0),
    geometry::TPoint2DI(-7, 6),    geometry::TPoint2DI(-6, 12),
    geometry::TPoint2DI(-13, 6),   geometry::TPoint2DI(-5, -2),
    geometry::TPoint2DI(1, -10),   geometry::TPoint2DI(3, 10),
    geometry::TPoint2DI(4, 1),     geometry::TPoint2DI(8, -4),
    geometry::TPoint2DI(-2, -2),   geometry::TPoint2DI(2, -13),
    geometry::TPoint2DI(2, -12),   geometry::TPoint2DI(12, 12),
    geometry::TPoint2DI(-2, -13),  geometry::TPoint2DI(0, -6),
    geometry::TPoint2DI(4, 1),     geometry::TPoint2DI(9, 3),
    geometry::TPoint2DI(-6, -10),  geometry::TPoint2DI(-3, -5),
    geometry::TPoint2DI(-3, -13),  geometry::TPoint2DI(-1, 1),
    geometry::TPoint2DI(7, 5),     geometry::TPoint2DI(12, -11),
    geometry::TPoint2DI(4, -2),    geometry::TPoint2DI(5, -7),
    geometry::TPoint2DI(-13, 9),   geometry::TPoint2DI(-9, -5),
    geometry::TPoint2DI(7, 1),     geometry::TPoint2DI(8, 6),
    geometry::TPoint2DI(7, -8),    geometry::TPoint2DI(7, 6),
    geometry::TPoint2DI(-7, -4),   geometry::TPoint2DI(-7, 1),
    geometry::TPoint2DI(-8, 11),   geometry::TPoint2DI(-7, -8),
    geometry::TPoint2DI(-13, 6),   geometry::TPoint2DI(-12, -8),
    geometry::TPoint2DI(2, 4),     geometry::TPoint2DI(3, 9),
    geometry::TPoint2DI(10, -5),   geometry::TPoint2DI(12, 3),
    geometry::TPoint2DI(-6, -5),   geometry::TPoint2DI(-6, 7),
    geometry::TPoint2DI(8, -3),    geometry::TPoint2DI(9, -8),
    geometry::TPoint2DI(2, -12),   geometry::TPoint2DI(2, 8),
    geometry::TPoint2DI(-11, -2),  geometry::TPoint2DI(-10, 3),
    geometry::TPoint2DI(-12, -13), geometry::TPoint2DI(-7, -9),
    geometry::TPoint2DI(-11, 0),   geometry::TPoint2DI(-10, -5),
    geometry::TPoint2DI(5, -3),    geometry::TPoint2DI(11, 8),
    geometry::TPoint2DI(-2, -13),  geometry::TPoint2DI(-1, 12),
    geometry::TPoint2DI(-1, -8),   geometry::TPoint2DI(0, 9),
    geometry::TPoint2DI(-13, -11), geometry::TPoint2DI(-12, -5),
    geometry::TPoint2DI(-10, -2),  geometry::TPoint2DI(-10, 11),
    geometry::TPoint2DI(-3, 9),    geometry::TPoint2DI(-2, -13),
    geometry::TPoint2DI(2, -3),    geometry::TPoint2DI(3, 2),
    geometry::TPoint2DI(-9, -13),  geometry::TPoint2DI(-4, 0),
    geometry::TPoint2DI(-4, 6),    geometry::TPoint2DI(-3, -10),
    geometry::TPoint2DI(-4, 12),   geometry::TPoint2DI(-2, -7),
    geometry::TPoint2DI(-6, -11),  geometry::TPoint2DI(-4, 9),
    geometry::TPoint2DI(6, -3),    geometry::TPoint2DI(6, 11),
    geometry::TPoint2DI(-13, 11),  geometry::TPoint2DI(-5, 5),
    geometry::TPoint2DI(11, 11),   geometry::TPoint2DI(12, 6),
    geometry::TPoint2DI(7, -5),    geometry::TPoint2DI(12, -2),
    geometry::TPoint2DI(-1, 12),   geometry::TPoint2DI(0, 7),
    geometry::TPoint2DI(-4, -8),   geometry::TPoint2DI(-3, -2),
    geometry::TPoint2DI(-7, 1),    geometry::TPoint2DI(-6, 7),
    geometry::TPoint2DI(-13, -12), geometry::TPoint2DI(-8, -13),
    geometry::TPoint2DI(-7, -2),   geometry::TPoint2DI(-6, -8),
    geometry::TPoint2DI(-8, 5),    geometry::TPoint2DI(-6, -9),
    geometry::TPoint2DI(-5, -1),   geometry::TPoint2DI(-4, 5),
    geometry::TPoint2DI(-13, 7),   geometry::TPoint2DI(-8, 10),
    geometry::TPoint2DI(1, 5),     geometry::TPoint2DI(5, -13),
    geometry::TPoint2DI(1, 0),     geometry::TPoint2DI(10, -13),
    geometry::TPoint2DI(9, 12),    geometry::TPoint2DI(10, -1),
    geometry::TPoint2DI(5, -8),    geometry::TPoint2DI(10, -9),
    geometry::TPoint2DI(-1, 11),   geometry::TPoint2DI(1, -13),
    geometry::TPoint2DI(-9, -3),   geometry::TPoint2DI(-6, 2),
    geometry::TPoint2DI(-1, -10),  geometry::TPoint2DI(1, 12),
    geometry::TPoint2DI(-13, 1),   geometry::TPoint2DI(-8, -10),
    geometry::TPoint2DI(8, -11),   geometry::TPoint2DI(10, -6),
    geometry::TPoint2DI(2, -13),   geometry::TPoint2DI(3, -6),
    geometry::TPoint2DI(7, -13),   geometry::TPoint2DI(12, -9),
    geometry::TPoint2DI(-10, -10), geometry::TPoint2DI(-5, -7),
    geometry::TPoint2DI(-10, -8),  geometry::TPoint2DI(-8, -13),
    geometry::TPoint2DI(4, -6),    geometry::TPoint2DI(8, 5),
    geometry::TPoint2DI(3, 12),    geometry::TPoint2DI(8, -13),
    geometry::TPoint2DI(-4, 2),    geometry::TPoint2DI(-3, -3),
    geometry::TPoint2DI(5, -13),   geometry::TPoint2DI(10, -12),
    geometry::TPoint2DI(4, -13),   geometry::TPoint2DI(5, -1),
    geometry::TPoint2DI(-9, 9),    geometry::TPoint2DI(-4, 3),
    geometry::TPoint2DI(0, 3),     geometry::TPoint2DI(3, -9),
    geometry::TPoint2DI(-12, 1),   geometry::TPoint2DI(-6, 1),
    geometry::TPoint2DI(3, 2),     geometry::TPoint2DI(4, -8),
    geometry::TPoint2DI(-10, -10), geometry::TPoint2DI(-10, 9),
    geometry::TPoint2DI(8, -13),   geometry::TPoint2DI(12, 12),
    geometry::TPoint2DI(-8, -12),  geometry::TPoint2DI(-6, -5),
    geometry::TPoint2DI(2, 2),     geometry::TPoint2DI(3, 7),
    geometry::TPoint2DI(10, 6),    geometry::TPoint2DI(11, -8),
    geometry::TPoint2DI(6, 8),     geometry::TPoint2DI(8, -12),
    geometry::TPoint2DI(-7, 10),   geometry::TPoint2DI(-6, 5),
    geometry::TPoint2DI(-3, -9),   geometry::TPoint2DI(-3, 9),
    geometry::TPoint2DI(-1, -13),  geometry::TPoint2DI(-1, 5),
    geometry::TPoint2DI(-3, -7),   geometry::TPoint2DI(-3, 4),
    geometry::TPoint2DI(-8, -2),   geometry::TPoint2DI(-8, 3),
    geometry::TPoint2DI(4, 2),     geometry::TPoint2DI(12, 12),
    geometry::TPoint2DI(2, -5),    geometry::TPoint2DI(3, 11),
    geometry::TPoint2DI(6, -9),    geometry::TPoint2DI(11, -13),
    geometry::TPoint2DI(3, -1),    geometry::TPoint2DI(7, 12),
    geometry::TPoint2DI(11, -1),   geometry::TPoint2DI(12, 4),
    geometry::TPoint2DI(-3, 0),    geometry::TPoint2DI(-3, 6),
    geometry::TPoint2DI(4, -11),   geometry::TPoint2DI(4, 12),
    geometry::TPoint2DI(2, -4),    geometry::TPoint2DI(2, 1),
    geometry::TPoint2DI(-10, -6),  geometry::TPoint2DI(-8, 1),
    geometry::TPoint2DI(-13, 7),   geometry::TPoint2DI(-11, 1),
    geometry::TPoint2DI(-13, 12),  geometry::TPoint2DI(-11, -13),
    geometry::TPoint2DI(6, 0),     geometry::TPoint2DI(11, -13),
    geometry::TPoint2DI(0, -1),    geometry::TPoint2DI(1, 4),
    geometry::TPoint2DI(-13, 3),   geometry::TPoint2DI(-9, -2),
    geometry::TPoint2DI(-9, 8),    geometry::TPoint2DI(-6, -3),
    geometry::TPoint2DI(-13, -6),  geometry::TPoint2DI(-8, -2),
    geometry::TPoint2DI(5, -9),    geometry::TPoint2DI(8, 10),
    geometry::TPoint2DI(2, 7),     geometry::TPoint2DI(3, -9),
    geometry::TPoint2DI(-1, -6),   geometry::TPoint2DI(-1, -1),
    geometry::TPoint2DI(9, 5),     geometry::TPoint2DI(11, -2),
    geometry::TPoint2DI(11, -3),   geometry::TPoint2DI(12, -8),
    geometry::TPoint2DI(3, 0),     geometry::TPoint2DI(3, 5),
    geometry::TPoint2DI(-1, 4),    geometry::TPoint2DI(0, 10),
    geometry::TPoint2DI(3, -6),    geometry::TPoint2DI(4, 5),
    geometry::TPoint2DI(-13, 0),   geometry::TPoint2DI(-10, 5),
    geometry::TPoint2DI(5, 8),     geometry::TPoint2DI(12, 11),
    geometry::TPoint2DI(8, 9),     geometry::TPoint2DI(9, -6),
    geometry::TPoint2DI(7, -4),    geometry::TPoint2DI(8, -12),
    geometry::TPoint2DI(-10, 4),   geometry::TPoint2DI(-10, 9),
    geometry::TPoint2DI(7, 3),     geometry::TPoint2DI(12, 4),
    geometry::TPoint2DI(9, -7),    geometry::TPoint2DI(10, -2),
    geometry::TPoint2DI(7, 0),     geometry::TPoint2DI(12, -2),
    geometry::TPoint2DI(-1, -6),   geometry::TPoint2DI(0, -11)};

OrbFeatureExtractor::OrbFeatureExtractor(precision_t scale_factor,
                                         size_t levels,
                                         unsigned init_threshold_FAST,
                                         unsigned min_threshold_FAST)
    : scale_factor_(ValidatedScaleFactor(scale_factor, levels)),
      log_scale_factor_(std::log(scale_factor_)),
      init_threshold_FAST_(init_threshold_FAST),
      min_threshold_FAST_(min_threshold_FAST),
      scale_factors_(ComputeScaleFactors(scale_factor, levels)) {
  Initialize();
}

precision_t OrbFeatureExtractor::ValidatedScaleFactor(precision_t scale_factor,
                                                      size_t levels) {
  if (levels == 0) {
    throw std::invalid_argument("OrbFeatureExtractor: levels must be at least 1");
  }
  if (!std::isfinite(scale_factor) || !(scale_factor > 1.)) {
    throw std::invalid_argument(
        "OrbFeatureExtractor: scale factor must be a finite number greater "
        "than 1, got " +
        std::to_string(scale_factor));
  }
  return scale_factor;
}

void OrbFeatureExtractor::CheckImageSize(size_t width, size_t height) const {
  unsigned smallest_width = std::numeric_limits<unsigned>::max();
  unsigned smallest_height = std::numeric_limits<unsigned>::max();
  for (const precision_t scale : scale_factors_) {
    smallest_width =
        std::min(smallest_width, orb::ImagePyramid::LevelSize(width, scale));
    smallest_height =
        std::min(smallest_height, orb::ImagePyramid::LevelSize(height, scale));
  }
  if (smallest_width < MinLevelSize() || smallest_height < MinLevelSize()) {
    throw std::invalid_argument(
        "OrbFeatureExtractor: image " + std::to_string(width) + "x" +
        std::to_string(height) + " is too small: with " +
        std::to_string(scale_factors_.size()) + " levels and scale factor " +
        std::to_string(scale_factor_) + " the smallest pyramid level would be " +
        std::to_string(smallest_width) + "x" + std::to_string(smallest_height) +
        " px, below the " + std::to_string(MinLevelSize()) + " px minimum");
  }
}

namespace {

// Drops the keypoints of one pyramid level whose level-0 centre lies on a masked pixel, or, with
// `mask_margin` > 0, whose square window of half-side `mask_margin` level-0 pixels around that
// centre pixel (clipped at the image border) holds a masked pixel. `scale` maps level coordinates
// to level 0 with the same double expression as the final assembly. The centre pixel is the
// nearest one (std::lround), clamped into the image. Every read goes through Image::At, which
// honours the offset and stride of a view.
void DropMaskedPoints(const images::TImageU8Gray &mask, unsigned mask_margin,
                      precision_t scale, geometry::TPoints2DF &out_points,
                      geometry::TRowVectorF &out_strengths) {
  const long width = static_cast<long>(mask.Width());
  const long height = static_cast<long>(mask.Height());
  // Clamped before any arithmetic: a margin near UINT_MAX must not wrap px - m, and a margin
  // beyond the image already covers all of it.
  const long m = static_cast<long>(
      std::min<unsigned long>(mask_margin, static_cast<unsigned long>(std::max(width, height))));
  std::vector<Eigen::Index> kept;
  kept.reserve(static_cast<size_t>(out_points.cols()));
  for (Eigen::Index i = 0; i < out_points.cols(); ++i) {
    const long px = std::clamp(std::lround(out_points(0, i) * scale), 0L, width - 1);
    const long py = std::clamp(std::lround(out_points(1, i) * scale), 0L, height - 1);
    bool masked = false;
    if (m == 0) {
      masked = mask.At(py, px, 0) != 0;
    } else {
      const long x0 = std::max(0L, px - m);
      const long x1 = std::min(width - 1, px + m);
      const long y0 = std::max(0L, py - m);
      const long y1 = std::min(height - 1, py + m);
      for (long y = y0; y <= y1 && !masked; ++y) {
        // One row is contiguous (C = 1); the pointer comes from At, never from the width.
        const uint8_t *row = &mask.At(y, x0, 0);
        for (long k = 0; k <= x1 - x0; ++k) {
          if (row[k] != 0) {
            masked = true;
            break;
          }
        }
      }
    }
    if (!masked)
      kept.push_back(i);
  }
  if (static_cast<Eigen::Index>(kept.size()) == out_points.cols())
    return;
  out_points = out_points(Eigen::all, kept).eval();
  out_strengths = out_strengths(Eigen::all, kept).eval();
}

} // namespace

void OrbFeatureExtractor::CheckMaskSize(unsigned width, unsigned height,
                                        const images::TImageU8Gray &mask) {
  if (mask.Width() != width || mask.Height() != height) {
    throw std::invalid_argument(
        "OrbFeatureExtractor: mask " + std::to_string(mask.Width()) + "x" +
        std::to_string(mask.Height()) + " does not match image " +
        std::to_string(width) + "x" + std::to_string(height));
  }
}

double OrbFeatureExtractor::ScaleFactor(uint8_t level) const {
  return scale_factors_[level];
}

size_t OrbFeatureExtractor::num_levels() const { return scale_factors_.size(); }

OrbFeatureExtractor::TFeatures OrbFeatureExtractor::DetectAndExtractImpl(
    const images::TWorkingImage &image, size_t number_of_features,
    Workspace &out_workspace, const images::TImageU8Gray *mask,
    unsigned mask_margin) const {
  // Before the workspace is touched: a rejected image or mask leaves it as it was.
  CheckImageSize(image.Width(), image.Height());
  if (mask != nullptr)
    CheckMaskSize(image.Width(), image.Height(), *mask);
  orb::ImagePyramid &pyramid = out_workspace.pyramid_;
  // A reused workspace re-initialises on another image size, level count or scale factor.
  if (!pyramid.Fits(image.Width(), image.Height(), scale_factors_))
    pyramid.Initialize(image.Width(), image.Height(), scale_factors_);

  pyramid.Build(image);
  return ComputeKeyPointsOctTree(pyramid, number_of_features, mask, mask_margin);
}

OrbFeatureExtractor::TFeatures
OrbFeatureExtractor::DetectAndExtract(const images::TWorkingImage &image,
                                      size_t number_of_features,
                                      Workspace &out_workspace) const {
  return DetectAndExtractImpl(image, number_of_features, out_workspace, nullptr, 0);
}

OrbFeatureExtractor::TFeatures
OrbFeatureExtractor::DetectAndExtract(const images::TWorkingImage &image,
                                      size_t number_of_features,
                                      Workspace &out_workspace,
                                      const images::TImageU8Gray &mask,
                                      unsigned mask_margin) const {
  return DetectAndExtractImpl(image, number_of_features, out_workspace, &mask,
                              mask_margin);
}

OrbFeatureExtractor::TFeatures
OrbFeatureExtractor::DetectAndExtract(const images::TWorkingImage &image,
                                      size_t number_of_features,
                                      const images::TImageU8Gray &mask,
                                      unsigned mask_margin) const {
  Workspace workspace;
  return DetectAndExtract(image, number_of_features, workspace, mask, mask_margin);
}

OrbFeatureExtractor::TFeatures
OrbFeatureExtractor::DetectAndExtract(const images::TWorkingImage &image,
                                      size_t number_of_features) const {
  Workspace workspace;
  return DetectAndExtract(image, number_of_features, workspace);
}

void OrbFeatureExtractor::Initialize() {
  ComputeLevels();
  gaussian_filter_x_ = images::CreateGaussianKernelSeparableXFromSize(7, 2.);
  gaussian_filter_y_ = images::CreateGaussianKernelSeparableYFromSize(7, 2.);
}

OrbFeatureExtractor::TDescriptorScalarType
OrbFeatureExtractor::Distance(const TDescriptor &desc1,
                              const TDescriptor &desc2) {

  const uint8_t *a = reinterpret_cast<const uint8_t *>(desc1.data());
  const uint8_t *b = reinterpret_cast<const uint8_t *>(desc2.data());

#if defined(AVX2) || defined(__AVX2__)
  const __m256i va = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(a));
  const __m256i vb = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(b));
  const __m256i vx = _mm256_xor_si256(va, vb);

  const __m256i low_mask = _mm256_set1_epi8(0x0F);
  const __m256i lut =
      _mm256_setr_epi8(0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4, 0, 1, 1,
                       2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4);

  const __m256i lo = _mm256_and_si256(vx, low_mask);
  const __m256i hi = _mm256_and_si256(_mm256_srli_epi16(vx, 4), low_mask);

  const __m256i pc_lo = _mm256_shuffle_epi8(lut, lo);
  const __m256i pc_hi = _mm256_shuffle_epi8(lut, hi);
  const __m256i pc = _mm256_add_epi8(pc_lo, pc_hi);

  const __m256i zero = _mm256_setzero_si256();
  const __m256i sums = _mm256_sad_epu8(pc, zero);

  alignas(32) uint64_t tmp[4];
  _mm256_store_si256(reinterpret_cast<__m256i *>(tmp), sums);
  uint32_t dist = static_cast<uint32_t>(tmp[0] + tmp[1] + tmp[2] + tmp[3]);

  return static_cast<OrbFeatureExtractor::TDescriptorScalarType>(dist);

#elif defined(SYMD) || defined(SIMD) || defined(__SSSE3__)
  const __m128i v0a = _mm_loadu_si128(reinterpret_cast<const __m128i *>(a));
  const __m128i v0b = _mm_loadu_si128(reinterpret_cast<const __m128i *>(b));
  const __m128i v1a =
      _mm_loadu_si128(reinterpret_cast<const __m128i *>(a + 16));
  const __m128i v1b =
      _mm_loadu_si128(reinterpret_cast<const __m128i *>(b + 16));

  const __m128i x0 = _mm_xor_si128(v0a, v0b);
  const __m128i x1 = _mm_xor_si128(v1a, v1b);

  const __m128i low_mask = _mm_set1_epi8(0x0F);
  const __m128i lut =
      _mm_setr_epi8(0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4);

  auto popcnt128_sum = [&](const __m128i x) -> uint64_t {
    const __m128i lo = _mm_and_si128(x, low_mask);
    const __m128i hi = _mm_and_si128(_mm_srli_epi16(x, 4), low_mask);
    const __m128i pc =
        _mm_add_epi8(_mm_shuffle_epi8(lut, lo), _mm_shuffle_epi8(lut, hi));
    const __m128i zero = _mm_setzero_si128();
    const __m128i sad = _mm_sad_epu8(pc, zero);
    alignas(16) uint64_t t[2];
    _mm_store_si128(reinterpret_cast<__m128i *>(t), sad);
    return t[0] + t[1];
  };

  uint32_t dist = static_cast<uint32_t>(popcnt128_sum(x0) + popcnt128_sum(x1));
  return static_cast<TDescriptorScalarType>(dist);

#else
  uint32_t dist = 0;
  for (int i = 0; i < DescriptorSize; ++i) {
#if defined(__GNUC__) || defined(__clang__)
    dist += static_cast<uint32_t>(
        __builtin_popcount(static_cast<unsigned>(a[i] ^ b[i])));
#else
    uint8_t v = static_cast<uint8_t>(a[i] ^ b[i]);
    v = static_cast<uint8_t>(v - ((v >> 1) & 0x55));
    v = static_cast<uint8_t>((v & 0x33) + ((v >> 2) & 0x33));
    dist += static_cast<uint32_t>(((v + (v >> 4)) & 0x0F));
#endif
  }
  return static_cast<TDescriptorScalarType>(dist);
#endif
}

decltype(OrbFeatureExtractor::scale_factors_)
OrbFeatureExtractor::ComputeScaleFactors(precision_t scale, size_t levels) {
  std::vector<precision_t> scale_factors(levels);
  scale_factors[0] = 1.;
  for (size_t i = 1; i < levels; i++) {
    scale_factors[i] = scale_factors[i - 1] * scale;
  }
  return scale_factors;
}

void OrbFeatureExtractor::ComputeLevels() {
  level_sigma2_.resize(scale_factors_.size());
  inv_level_sigma2_.resize(scale_factors_.size());
  for (size_t i = 0; i < scale_factors_.size(); i++) {
    level_sigma2_[i] = scale_factors_[i] * scale_factors_[i];
    inv_level_sigma2_[i] = 1. / level_sigma2_[i];
  }
}

std::vector<size_t>
OrbFeatureExtractor::ComputeFeaturesPerLevel(size_t number_of_features) const {
  precision_t factor = precision_t(1) / scale_factor_;

  precision_t f = pow(factor, scale_factors_.size());
  precision_t number_of_desired_features_per_level =
      number_of_features * (1. - factor) /
      (1. - factor / scale_factors_.back());

  size_t total_features = 0;
  std::vector<size_t> features_per_level(scale_factors_.size());

  for (size_t level = 0; level < scale_factors_.size() - 1; level++) {
    features_per_level[level] =
        std::round(number_of_desired_features_per_level);
    total_features += features_per_level[level];
    number_of_desired_features_per_level *= factor;
  }
  if (number_of_features > total_features)
    features_per_level.back() += std::max(static_cast<int>(number_of_features) -
                                              static_cast<int>(total_features),
                                          int(0));
  return features_per_level;
}

OrbFeatureExtractor::TFeatures
OrbFeatureExtractor::ComputeKeyPointsOctTree(const orb::ImagePyramid &pyramid,
                                             size_t features,
                                             const images::TImageU8Gray *mask,
                                             unsigned mask_margin) const {

  std::vector<size_t> features_per_level = ComputeFeaturesPerLevel(features);

  std::vector<geometry::TPoints2DF> pts;
  std::vector<geometry::TRowVectorF> strngths;
  std::vector<geometry::TRowVectorF> ngls;
  std::vector<TDescriptors> dscrptrs;

  for (size_t level = 0; level < scale_factors_.size(); level++) {
    auto [r_points, r_strengths] =
        ComputePointsPerLevel(pyramid, level, features_per_level[level]);
    // The mask filters the quadtree's output, not its input (D-07): removing masked corners
    // before the distribution would change which corner wins a node and how deep nodes split,
    // so unmasked areas would receive keypoints they do not receive without the mask. Here the
    // masked result is exactly the unmasked one minus the dropped keypoints, and orientation and
    // descriptors are computed only for the kept ones.
    if (mask != nullptr)
      DropMaskedPoints(*mask, mask_margin, scale_factors_[level], r_points,
                       r_strengths);
    auto r_angles = ComputeOrientation(pyramid[level], r_points);
    auto r_descriptors =
        ComputeDescriptors(pyramid[level], r_points, r_angles);
    pts.emplace_back(std::move(r_points));
    strngths.emplace_back(std::move(r_strengths));
    ngls.emplace_back(std::move(r_angles));
    dscrptrs.emplace_back(std::move(r_descriptors));
  }

  size_t total_features =
      std::accumulate(strngths.begin(), strngths.end(), 0ul,
                      [](size_t count, const geometry::TRowVectorF &a) {
                        return count + a.cols();
                      });

  geometry::TPoints2DF points;
  geometry::TRowVectorF strengths;
  geometry::TRowVectorF angles;
  TDescriptors descriptors{};

  points.resize(2, total_features);
  strengths.resize(total_features);
  angles.resize(total_features);
  descriptors.resize(DescriptorSize, total_features);
  TLevels levels(total_features);

  size_t c = 0;
  for (size_t level = 0; level < pts.size(); level++) {
    const auto &pt_stack = pts[level];
    const auto &st_stack = strngths[level];
    const auto &ng_stack = ngls[level];

    for (Eigen::Index j = 0; j < st_stack.size(); j++) {
      points(0, c) = pt_stack(0, j) * scale_factors_[level];
      points(1, c) = pt_stack(1, j) * scale_factors_[level];
      angles(c) = ng_stack(j);
      strengths(c) = st_stack(j);
      levels(c) = static_cast<uint8_t>(level);
      descriptors.col(c) = dscrptrs[level].col(j);
      ++c;
    }
  }

  return TFeatures(std::move(points), std::move(strengths), std::move(angles),
                   std::move(descriptors), std::move(levels));
}

float OrbFeatureExtractor::ComputeOrientationSinglePoint(
    const images::TWorkingImage &image, const geometry::TPoint2DF &point) {

  // int accumulators: the sums overflow the 8-bit pixel type immediately.
  int m_01 = 0, m_10 = 0;

  int x = point.x();
  int y = point.y();

  const auto *center = &image.At(y, x, 0);
  for (int u = -HALF_PATCH_SIZE; u <= HALF_PATCH_SIZE; ++u)
    m_10 += u * center[u];

  int step = (int)image.Stride();
  for (int v = 1; v <= HALF_PATCH_SIZE; ++v) {
    int v_sum = 0;
    int d = UMax[v];
    int step_v = v * step;
    for (int u = -d; u <= d; ++u) {
      int val_plus = center[u + step_v];
      int val_minus = center[u - step_v];
      v_sum += (val_plus - val_minus);
      m_10 += u * (val_plus + val_minus);
    }
    m_01 += v * v_sum;
  }

  return std::atan2(static_cast<float>(m_01), static_cast<float>(m_10));
}

geometry::TRowVectorF OrbFeatureExtractor::ComputeOrientation(
    const images::TWorkingImage &image,
    const geometry::TPoints2DF &points) const {
  geometry::TRowVectorF result;
  result.resize(points.cols());
  for (geometry::TPoint2DF::Index i = 0; i < points.cols(); i++) {
    result(i) = ComputeOrientationSinglePoint(image, points.col(i));
  }
  return result;
}

std::tuple<geometry::TPoints2DF, geometry::TRowVectorF>
OrbFeatureExtractor::ComputePointsPerLevel(const orb::ImagePyramid &pyramid,
                                           size_t level, int n_features) const {

  constexpr int W = FAST_CELL_SIZE;

  const images::TWorkingImage &image = pyramid[level];
  const int image_cols = static_cast<int>(image.Width());
  const int image_rows = static_cast<int>(image.Height());
  const uint8_t *image_data = &image.At(0, 0, 0);
  const std::ptrdiff_t stride = image.Stride();

  const int n_cols = (image_cols - PATCH_SIZE) / W;
  assert(n_cols > 0);
  const int n_rows = (image_rows - PATCH_SIZE) / W;
  assert(n_rows > 0);

  const int cell_width = std::ceil((image_cols - PATCH_SIZE) / n_cols);
  const int cell_height = std::ceil((image_rows - PATCH_SIZE) / n_rows);

  // FAST per grid cell (a stride-aware sub-view, no copy), retried with the
  // lower threshold when a cell has no corner; positions back in level pixels.
  std::vector<FastCorner> level_corners;
  std::vector<FastCorner> cell_corners;

  for (int i = 0; i < n_rows; ++i) {
    int cell_begin_y = i * cell_height + HALF_PATCH_SIZE;
    int cell_end_y = std::min(cell_begin_y + cell_height, image_rows);

    for (int j = 0; j < n_cols; ++j) {
      int cell_begin_x = j * cell_width + HALF_PATCH_SIZE;
      int cell_end_x = std::min(cell_begin_x + cell_width, image_cols);

      const uint8_t *cell_data =
          image_data + cell_begin_y * stride + cell_begin_x;
      const int cell_cols = cell_end_x - cell_begin_x;
      const int cell_rows = cell_end_y - cell_begin_y;

      DetectFast(cell_data, cell_cols, cell_rows, stride, init_threshold_FAST_,
                 true, cell_corners);

      if (cell_corners.empty()) {
        DetectFast(cell_data, cell_cols, cell_rows, stride,
                   min_threshold_FAST_, true, cell_corners);
      }
      for (const auto &corner : cell_corners) {
        level_corners.push_back({corner.x + cell_begin_x,
                                 corner.y + cell_begin_y, corner.response});
      }
    }
  }

  const size_t total_keypoint_count = level_corners.size();

  geometry::TPoints2DF points;
  geometry::TRowVectorF strengths;
  points.resize(2, total_keypoint_count);
  strengths.resize(total_keypoint_count);
  for (size_t i = 0; i < total_keypoint_count; ++i) {
    points(0, i) = static_cast<float>(level_corners[i].x);
    points(1, i) = static_cast<float>(level_corners[i].y);
    strengths(i) = static_cast<float>(level_corners[i].response);
  }

  std::vector<size_t> distributed_indices;
  orb::QuadTreeDistributor::DistributeOctTree(
      points, strengths, 0, image_cols, 0, image_rows, n_features,
      distributed_indices);

  geometry::TPoints2DF r_points;
  geometry::TRowVectorF r_strengths;
  r_points.resize(2, distributed_indices.size());
  r_strengths.resize(distributed_indices.size());
  for (size_t i = 0; i < distributed_indices.size(); i++) {
    int idx = distributed_indices[i];
    r_points(0, i) = points(0, idx);
    r_points(1, i) = points(1, idx);
    r_strengths(i) = strengths(idx);
  }
  return std::make_tuple(r_points, r_strengths);
}

geometry::TPoint2DI OrbFeatureExtractor::RotatedPatternOffset(int index, float angle) {
  return RotatedPatternOffset(index, std::cos(angle), std::sin(angle));
}

geometry::TPoint2DI OrbFeatureExtractor::RotatedPatternOffset(int index, float cos_a, float sin_a) {
  Eigen::Matrix<float, 2, 2> rotation;
  rotation << cos_a, -sin_a, sin_a, cos_a;
  const Eigen::Vector2f rotated = rotation * PATTERN[index].cast<float>();
  return geometry::TPoint2DI(std::lround(rotated.x()), std::lround(rotated.y()));
}

OrbFeatureExtractor::TDescriptors OrbFeatureExtractor::ComputeDescriptors(
    const images::TWorkingImage &image, const geometry::TPoints2DF &points,
    const geometry::TRowVectorF &angles) const {
  // 8-bit image, float kernel -> float blurred image.
  auto blurred = images::Filter<images::TWorkingImage::TScalar, 1, float>::ApplySeparable(
      gaussian_filter_x_, gaussian_filter_y_, image);
  TDescriptors result;
  result.resize(DescriptorSize, points.cols());
  for (Eigen::Index i = 0; i < points.cols(); ++i) {

    const float sin = std::sin(angles(i));
    const float cos = std::cos(angles(i));

    auto center = &blurred.At(points(1, i), points(0, i), 0);

    constexpr int pattern_bit_count =
        8 * sizeof(OrbFeatureExtractor::TDescriptorScalarType);
    constexpr int pattern_size =
        sizeof(PATTERN) / sizeof(geometry::TPoint2DI) / 2 / pattern_bit_count;
    assert(pattern_size == DescriptorSize);

    for (int descriptor_int_idx = 0; descriptor_int_idx < pattern_size;
         ++descriptor_int_idx) {
      int pattern_start_idx = 2 * descriptor_int_idx * pattern_bit_count;
      OrbFeatureExtractor::TDescriptorScalarType val = 0;
      for (int j = 0; j < pattern_bit_count; ++j) {
        geometry::TPoint2DI dx =
            RotatedPatternOffset(pattern_start_idx + 2 * j, cos, sin);
        int d = dx.y() * blurred.Stride() + dx.x();
        typename decltype(blurred)::TScalar t0 = center[d], t1;
        dx = RotatedPatternOffset(pattern_start_idx + 2 * j + 1, cos, sin);
        d = dx.y() * blurred.Stride() + dx.x();
        t1 = center[d];
        val |= (t0 < t1) << j;
      }
      result(descriptor_int_idx, i) = val;
    }
  }
  return result;
}

} // namespace voyahslam::features
