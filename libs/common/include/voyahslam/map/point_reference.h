#ifndef VOYAHSLAM_MAP_POINT_REFERENCE_H
#define VOYAHSLAM_MAP_POINT_REFERENCE_H

#include <Eigen/Core>
#include <voyahslam/map/frame_id.h>

namespace voyahslam::map {

// The reference observation of a map point, used for scale prediction: its
// first observation; when that one is removed, the remaining observation with
// the smallest Frame id.
struct PointReference {
    FrameId keyframe;
    Eigen::Index feature;  // feature index in the keyframe's measurement
    int level;             // pyramid level of that feature
    // ||X - C_kf|| at the current position and reference pose. The Mapper
    // refreshes it whenever it recomputes the point's normal (ORB-SLAM3
    // UpdateNormalAndDepth) and when the reference moves; a replica holds the
    // value the Mapper sent.
    double distance;
};

} // namespace voyahslam::map

#endif // VOYAHSLAM_MAP_POINT_REFERENCE_H
