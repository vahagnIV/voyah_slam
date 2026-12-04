#ifndef VOYAHSLAM_GEOMETRY_MLPNP_H
#define VOYAHSLAM_GEOMETRY_MLPNP_H

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "voyahslam/defs.h"
#include "voyahslam/geometry/camera.h"
#include "voyahslam/geometry/rigid_transformation.h"

namespace voyahslam::geometry {

/// MLPnP (Urban, Leitloff, Hinz. "MLPnP - A Real-Time Maximum Likelihood Solution to the
/// Perspective-n-Point Problem". ISPRS Annals of the Photogrammetry, Remote Sensing and Spatial
/// Information Sciences III-3, 2016), written from the paper. Returns the pose T_cw (camera from
/// world) that maps every world point onto its bearing.
///
/// `bearings` are the observed rays in the camera frame (any length; they are normalised) and
/// `bearing_covariances` their 3x3 covariances (see BearingCovariance); an empty vector means
/// equal weights. Each bearing contributes the two equations "the null-space directions of the
/// bearing are orthogonal to R X + t", weighted by the inverse of the bearing covariance projected
/// onto that null space. They are solved linearly (12 unknowns, 9 when the world points are
/// planar), R is recovered on SO(3) from the singular value decomposition, and a few Gauss-Newton
/// steps on the weighted null-space residuals polish the pose.
///
/// Needs at least 6 points, or 4 when the world points are coplanar. Returns none for degenerate
/// input: too few points, mismatched sizes, a non-finite value, collinear world points, a rank
/// deficient system or a covariance that is not positive definite.
[[nodiscard]] std::optional<RigidTransformation> SolveMlpnp(const std::vector<TPoint3DF>& world,
                                                            const std::vector<TPoint3DF>& bearings,
                                                            const std::vector<Eigen::Matrix3d>& bearing_covariances);

/// Covariance of the unit bearing of `pixel`: sigma_px² J Jᵀ with J (3x2) the Jacobian of the
/// normalised Camera::Unproject ray with respect to the pixel, differentiated numerically. The
/// pixel noise is isotropic with standard deviation sigma_px.
[[nodiscard]] Eigen::Matrix3d BearingCovariance(const Camera& camera, const TPoint2DF& pixel, double sigma_px);

}  // namespace voyahslam::geometry

#endif  // VOYAHSLAM_GEOMETRY_MLPNP_H
