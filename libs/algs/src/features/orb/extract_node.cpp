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

#include "extract_node.h"

#include <numeric>

namespace voyahslam::features::orb {

ExtractorNode::ExtractorNode(size_t count) : keypoints(count) {
  std::iota(keypoints.begin(), keypoints.end(), size_t(0));
}

void ExtractorNode::Divide(ExtractorNode &c1, ExtractorNode &c2,
                           ExtractorNode &c3, ExtractorNode &c4,
                           const geometry::TPoints2DF &positions) const {
  const int width = br.x() - ul.x();
  const int height = br.y() - ul.y();

  const int half_x = (width + 1) / 2;
  const int half_y = (height + 1) / 2;

  c1.ul = ul;
  c1.br = {ul.x() + half_x, ul.y() + half_y};

  c2.ul = {c1.br.x(), c1.ul.y()};
  c2.br = {br.x(), c1.br.y()};

  c3.ul = {c1.ul.x(), c1.br.y()};
  c3.br = {c1.br.x(), br.y()};

  c4.ul = {c3.br.x(), c3.ul.y()};
  c4.br = br;

  const size_t reserve_guess = keypoints.size() / 4 + 1;
  c1.keypoints.reserve(reserve_guess);
  c2.keypoints.reserve(reserve_guess);
  c3.keypoints.reserve(reserve_guess);
  c4.keypoints.reserve(reserve_guess);

  const int split_x = c1.br.x();
  const int split_y = c1.br.y();

  decltype(c4.keypoints)* targets[] = {&c4.keypoints, &c3.keypoints, &c2.keypoints, &c1.keypoints};

  for (const auto &kp_idx : keypoints) {
    int index = (static_cast<int>(positions(0, kp_idx) < split_x) << 0) |
                (static_cast<int>(positions(1, kp_idx) < split_y) << 1);
    targets[index]->push_back(kp_idx);
  }

  c1.no_more = c1.keypoints.size() <= 1;
  c2.no_more = c2.keypoints.size() <= 1;
  c3.no_more = c3.keypoints.size() <= 1;
  c4.no_more = c4.keypoints.size() <= 1;
}

} // namespace voyahslam::features::orb
