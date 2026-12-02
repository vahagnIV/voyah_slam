#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "voyahslam/geometry/camera.h"
#include "voyahslam/geometry/mlpnp.h"
#include "voyahslam/geometry/pnp.h"
#include "voyahslam/geometry/rigid_transformation.h"

namespace voyahslam::geometry {
namespace {

constexpr double kDeg = M_PI / 180.0;

// TUM-VI cam0 intrinsics, pinhole (no distortion model).
Camera PinholeCamera() {
    Camera camera;
    camera.K << 380.81042871360756, 0.0, 510.29465304840727,
                0.0, 380.81194179427075, 514.3304630538506,
                0.0, 0.0, 1.0;
    return camera;
}

TVector3DF RandomUnit(std::mt19937& rng) {
    std::normal_distribution<double> normal(0.0, 1.0);
    return TVector3DF(normal(rng), normal(rng), normal(rng)).normalized();
}

RigidTransformation RandomPose(std::mt19937& rng) {
    std::uniform_real_distribution<double> angle(-M_PI, M_PI);
    std::uniform_real_distribution<double> offset(-2.0, 2.0);
    const TMatrix33F R = Eigen::AngleAxisd(angle(rng), RandomUnit(rng)).toRotationMatrix();
    return RigidTransformation(R, TVector3DF(offset(rng), offset(rng), offset(rng)));
}

// Unit ray at angle theta from the optical axis, uniform in [0, max_theta], random azimuth.
TVector3DF RandomRay(std::mt19937& rng, double max_theta) {
    std::uniform_real_distribution<double> theta_dist(0.0, max_theta);
    std::uniform_real_distribution<double> phi_dist(-M_PI, M_PI);
    const double theta = theta_dist(rng);
    const double phi = phi_dist(rng);
    return TVector3DF(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta));
}

double RotationErrorDeg(const RigidTransformation& a, const RigidTransformation& b) {
    return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle() / kDeg;
}

// Distance between the two camera centres in the world frame.
double CentreError(const RigidTransformation& a, const RigidTransformation& b) {
    return (a.Inverse().translation() - b.Inverse().translation()).norm();
}

constexpr double kSceneDepth = 3.0;  // Mean depth of the scenes below (uniform 1..5 m).

struct Scene {
    RigidTransformation T_cw;
    std::vector<TPoint3DF> world;
    std::vector<TPoint2DF> pixels;
    std::vector<double> sigmas;
    std::vector<TPoint3DF> bearings;  // unit, noise free
};

// n points in front of T_cw along rays up to max_theta, depth 1..5 m; Gaussian pixel noise with the
// given per-point sigma (sigma_of(i)).
template <typename SigmaOf>
Scene MakeScene(std::mt19937& rng, const Camera& camera, size_t n, double max_theta, SigmaOf sigma_of) {
    std::uniform_real_distribution<double> depth(1.0, 5.0);
    std::normal_distribution<double> noise(0.0, 1.0);
    Scene scene;
    scene.T_cw = RandomPose(rng);
    const RigidTransformation T_wc = scene.T_cw.Inverse();
    for (size_t i = 0; i < n; ++i) {
        const TPoint3DF Xc = depth(rng) * RandomRay(rng, max_theta);
        const double sigma = sigma_of(i);
        scene.world.push_back(T_wc.Transform(Xc));
        scene.pixels.push_back(camera.Project(Xc) + sigma * TPoint2DF(noise(rng), noise(rng)));
        scene.sigmas.push_back(sigma);
        scene.bearings.push_back(Xc.normalized());
    }
    return scene;
}

Scene MakeScene(std::mt19937& rng, const Camera& camera, size_t n, double max_theta, double noise_px) {
    return MakeScene(rng, camera, n, max_theta, [noise_px](size_t) { return noise_px; });
}

// A tracer: MLPnP chosen in the RANSAC recovers the pose of a pinhole scene with 20 % outliers.
TEST(MlpnpTest, RansacWithMlpnpRecoversPose) {
    const Camera camera = PinholeCamera();
    constexpr size_t kPoints = 60;
    constexpr size_t kOutliers = 12;
    std::mt19937 rng(7);
    Scene scene = MakeScene(rng, camera, kPoints, 40.0 * kDeg, 1.0);
    // The last 12 points are outliers: their pixel is the projection of an unrelated ray.
    for (size_t i = kPoints - kOutliers; i < kPoints; ++i) scene.pixels[i] = camera.Project(RandomRay(rng, 40.0 * kDeg));

    PnpOptions options;
    options.solver = PnpSolver::Mlpnp;
    options.seed = 3;

    // The inliers of the true pose under the options' own test.
    size_t true_inliers = 0;
    for (size_t i = 0; i < kPoints - kOutliers; ++i) {
        const TPoint3DF Xc = scene.T_cw.Transform(scene.world[i]);
        true_inliers += (camera.Project(Xc) - scene.pixels[i]).squaredNorm() < options.chi2 ? 1 : 0;
    }

    const PnpResult result = SolvePnPRansac(camera, scene.world, scene.pixels, scene.sigmas, options);
    ASSERT_TRUE(result.success);
    EXPECT_LT(RotationErrorDeg(result.T_cw, scene.T_cw), 0.5);
    EXPECT_LT(CentreError(result.T_cw, scene.T_cw), 0.01 * kSceneDepth);
    EXPECT_GE(static_cast<double>(result.num_inliers), 0.9 * static_cast<double>(true_inliers));

    const PnpResult again = SolvePnPRansac(camera, scene.world, scene.pixels, scene.sigmas, options);
    ASSERT_TRUE(again.success);
    EXPECT_EQ(again.iterations, result.iterations);
    EXPECT_EQ(again.num_inliers, result.num_inliers);
    EXPECT_EQ(again.inlier, result.inlier);
    EXPECT_TRUE(again.T_cw.rotation() == result.T_cw.rotation());
    EXPECT_TRUE(again.T_cw.translation() == result.T_cw.translation());
}

}  // namespace
}  // namespace voyahslam::geometry
