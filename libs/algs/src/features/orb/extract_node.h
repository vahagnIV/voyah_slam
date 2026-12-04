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

#ifndef VOYAHSLAM_SRC_FEATURES_ORB_EXTRACT_NODE_H
#define VOYAHSLAM_SRC_FEATURES_ORB_EXTRACT_NODE_H

#include "voyahslam/geometry/geometry.h"

#include <cstddef>
#include <list>
#include <vector>

namespace voyahslam::features::orb {

struct ExtractorNode {
    ExtractorNode() = default;
    ExtractorNode(size_t count);
    std::vector<size_t> keypoints;
    geometry::TPoint2DI ul, br;
    bool no_more = false;
    std::list<ExtractorNode>::iterator self_it{};

    void Divide(ExtractorNode& c1,
                ExtractorNode& c2,
                ExtractorNode& c3,
                ExtractorNode& c4,
                const geometry::TPoints2DF &positions) const;
};

} // namespace voyahslam::features::orb

#endif // VOYAHSLAM_SRC_FEATURES_ORB_EXTRACT_NODE_H
