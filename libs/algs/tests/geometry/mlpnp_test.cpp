#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "voyahslam/geometry/camera.h"
#include "voyahslam/geometry/distortion_models/kannala_brandt_distortion_model.h"
#include "voyahslam/geometry/mlpnp.h"
#include "voyahslam/geometry/pnp.h"
#include "voyahslam/geometry/rigid_transformation.h"
#include "voyahslam/optimization/pose_optimization.h"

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

// TUM-VI cam0 (equidistant fisheye, 1024x1024).
Camera FisheyeCamera() {
    Camera camera = PinholeCamera();
    camera.distortion = std::make_shared<const distortion_models::KannalaBrandtDistortionModel>(
        0.010171079892421483, -0.010816440029919381, 0.005942781769412756, -0.001662284667857643);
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

double PoseError(const RigidTransformation& a, const RigidTransformation& b) {
    return (a.rotation() - b.rotation()).norm() + (a.translation() - b.translation()).norm();
}

double Median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const size_t n = values.size();
    return n % 2 == 1 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

double Mean(const std::vector<double>& values) {
    double sum = 0.0;
    for (const double v : values) sum += v;
    return sum / static_cast<double>(values.size());
}

// Unit bearings of the scene's (noisy) pixels.
std::vector<TPoint3DF> NoisyBearings(const Camera& camera, const Scene& scene) {
    std::vector<TPoint3DF> bearings;
    for (const TPoint2DF& pixel : scene.pixels) bearings.push_back(camera.Unproject(pixel).normalized());
    return bearings;
}

std::vector<Eigen::Matrix3d> Covariances(const Camera& camera, const Scene& scene) {
    std::vector<Eigen::Matrix3d> covariances;
    for (size_t i = 0; i < scene.pixels.size(); ++i) {
        covariances.push_back(BearingCovariance(camera, scene.pixels[i], scene.sigmas[i]));
    }
    return covariances;
}

// n coplanar points: a plane through (0, 0, 3) in the camera frame tilted by up to 40 degrees, the
// points spread over 2 x 2 m on it.
Scene MakePlanarScene(std::mt19937& rng, size_t n) {
    std::uniform_real_distribution<double> extent(-1.0, 1.0);
    std::uniform_real_distribution<double> tilt(-40.0 * kDeg, 40.0 * kDeg);
    Scene scene;
    scene.T_cw = RandomPose(rng);
    const RigidTransformation T_wc = scene.T_cw.Inverse();
    const TMatrix33F plane = (Eigen::AngleAxisd(tilt(rng), TVector3DF::UnitX()) *
                              Eigen::AngleAxisd(tilt(rng), TVector3DF::UnitY())).toRotationMatrix();
    for (size_t i = 0; i < n; ++i) {
        const TPoint3DF Xc = TPoint3DF(0.0, 0.0, 3.0) + plane * TPoint3DF(extent(rng), extent(rng), 0.0);
        scene.world.push_back(T_wc.Transform(Xc));
        scene.bearings.push_back(Xc.normalized());
        scene.sigmas.push_back(1.0);
    }
    return scene;
}

TEST(MlpnpTest, ExactDataRecoversPose) {
    const Camera camera = PinholeCamera();
    for (uint64_t seed = 0; seed < 30; ++seed) {
        std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
        const Scene scene = MakeScene(rng, camera, 20, 40.0 * kDeg, 0.0);
        for (const bool weighted : {false, true}) {
            // Noise-free pixels: Covariances would be zero for sigma 0, so give them a sigma of 1.
            Scene with_sigma = scene;
            with_sigma.sigmas.assign(with_sigma.pixels.size(), 1.0);
            const std::vector<Eigen::Matrix3d> covariances =
                weighted ? Covariances(camera, with_sigma) : std::vector<Eigen::Matrix3d>{};
            const std::optional<RigidTransformation> pose = SolveMlpnp(scene.world, scene.bearings, covariances);
            ASSERT_TRUE(pose.has_value()) << "seed " << seed << (weighted ? " weighted" : " unit");
            EXPECT_LT(PoseError(*pose, scene.T_cw), 1e-9) << "seed " << seed << (weighted ? " weighted" : " unit");
        }
    }
}

TEST(MlpnpTest, PlanarSceneRecoversPose) {
    for (const size_t n : {size_t{20}, size_t{4}}) {
        const double tolerance = n == 4 ? 1e-6 : 1e-9;
        for (uint64_t seed = 0; seed < 30; ++seed) {
            std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
            const Scene scene = MakePlanarScene(rng, n);
            const std::optional<RigidTransformation> pose = SolveMlpnp(scene.world, scene.bearings, {});
            ASSERT_TRUE(pose.has_value()) << n << " points, seed " << seed;
            EXPECT_LT(PoseError(*pose, scene.T_cw), tolerance) << n << " points, seed " << seed;
        }
    }
}

// The comparison of the D-15 study in miniature: MLPnP on all the points against the pipeline
// relocalization uses (P3P RANSAC, then OptimizePose on every match), same noisy data.
TEST(MlpnpTest, NoisyAccuracyComparableToP3P) {
    const Camera camera = FisheyeCamera();
    constexpr size_t kPoints = 100;
    constexpr uint64_t kSeeds = 20;
    std::vector<double> mlpnp_rotation, mlpnp_centre, p3p_rotation, p3p_centre;
    for (uint64_t seed = 0; seed < kSeeds; ++seed) {
        std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
        const Scene scene = MakeScene(rng, camera, kPoints, 60.0 * kDeg, 1.0);

        const std::optional<RigidTransformation> mlpnp =
            SolveMlpnp(scene.world, NoisyBearings(camera, scene), Covariances(camera, scene));
        ASSERT_TRUE(mlpnp.has_value()) << "seed " << seed;
        mlpnp_rotation.push_back(RotationErrorDeg(*mlpnp, scene.T_cw));
        mlpnp_centre.push_back(CentreError(*mlpnp, scene.T_cw));

        PnpOptions options;
        options.seed = seed;
        const PnpResult ransac = SolvePnPRansac(camera, scene.world, scene.pixels, scene.sigmas, options);
        ASSERT_TRUE(ransac.success) << "seed " << seed;
        std::vector<optimization::PoseObservation> observations;
        for (size_t i = 0; i < kPoints; ++i) {
            observations.push_back({scene.world[i], scene.pixels[i], std::nullopt, scene.sigmas[i]});
        }
        const optimization::PoseOptimizationResult refined =
            optimization::OptimizePose(ransac.T_cw, camera, std::nullopt, observations, {});
        ASSERT_TRUE(refined.success) << "seed " << seed;
        p3p_rotation.push_back(RotationErrorDeg(refined.T_cw, scene.T_cw));
        p3p_centre.push_back(CentreError(refined.T_cw, scene.T_cw));
    }
    const double mlpnp_rotation_median = Median(mlpnp_rotation);
    const double mlpnp_centre_median = Median(mlpnp_centre);
    const double p3p_rotation_median = Median(p3p_rotation);
    const double p3p_centre_median = Median(p3p_centre);
    RecordProperty("mlpnp_median_rotation_deg", std::to_string(mlpnp_rotation_median));
    RecordProperty("mlpnp_median_centre_m", std::to_string(mlpnp_centre_median));
    RecordProperty("p3p_median_rotation_deg", std::to_string(p3p_rotation_median));
    RecordProperty("p3p_median_centre_m", std::to_string(p3p_centre_median));
    std::printf("NoisyAccuracy: MLPnP median rotation %.5f deg, centre %.6f m; P3P+OptimizePose rotation %.5f deg, centre %.6f m\n",
                mlpnp_rotation_median, mlpnp_centre_median, p3p_rotation_median, p3p_centre_median);
    EXPECT_LE(mlpnp_rotation_median, 1.5 * p3p_rotation_median);
    EXPECT_LE(mlpnp_centre_median, 1.5 * p3p_centre_median);
}

// Half of the points are measured to 0.3 px, half to 8 px: weighting by the bearing covariance
// has to beat equal weights on average.
TEST(MlpnpTest, CovarianceWeightsMatter) {
    const Camera camera = PinholeCamera();
    constexpr uint64_t kSeeds = 40;
    std::vector<double> weighted_rotation, weighted_centre, unit_rotation, unit_centre;
    for (uint64_t seed = 0; seed < kSeeds; ++seed) {
        std::mt19937 rng(static_cast<std::mt19937::result_type>(seed));
        const Scene scene =
            MakeScene(rng, camera, 60, 40.0 * kDeg, [](size_t i) { return i % 2 == 0 ? 0.3 : 8.0; });
        const std::vector<TPoint3DF> bearings = NoisyBearings(camera, scene);
        const std::optional<RigidTransformation> weighted = SolveMlpnp(scene.world, bearings, Covariances(camera, scene));
        const std::optional<RigidTransformation> unit = SolveMlpnp(scene.world, bearings, {});
        ASSERT_TRUE(weighted.has_value() && unit.has_value()) << "seed " << seed;
        weighted_rotation.push_back(RotationErrorDeg(*weighted, scene.T_cw));
        weighted_centre.push_back(CentreError(*weighted, scene.T_cw));
        unit_rotation.push_back(RotationErrorDeg(*unit, scene.T_cw));
        unit_centre.push_back(CentreError(*unit, scene.T_cw));
    }
    std::printf("CovarianceWeights: weighted rotation %.5f deg centre %.6f m; unit rotation %.5f deg centre %.6f m\n",
                Mean(weighted_rotation), Mean(weighted_centre), Mean(unit_rotation), Mean(unit_centre));
    EXPECT_LT(Mean(weighted_rotation), Mean(unit_rotation));
    EXPECT_LT(Mean(weighted_centre), Mean(unit_centre));
}

TEST(MlpnpTest, DegenerateInputFails) {
    const Camera camera = PinholeCamera();
    std::mt19937 rng(11);
    const Scene scene = MakeScene(rng, camera, 20, 40.0 * kDeg, 0.0);
    const std::vector<Eigen::Matrix3d> covariances = Covariances(camera, [&] {
        Scene s = scene;
        s.sigmas.assign(s.pixels.size(), 1.0);
        return s;
    }());
    ASSERT_TRUE(SolveMlpnp(scene.world, scene.bearings, covariances).has_value());

    {  // Fewer than 6 non-planar points (5 points on no plane).
        const std::vector<TPoint3DF> world(scene.world.begin(), scene.world.begin() + 5);
        const std::vector<TPoint3DF> bearings(scene.bearings.begin(), scene.bearings.begin() + 5);
        EXPECT_FALSE(SolveMlpnp(world, bearings, {}).has_value());
    }
    {  // Fewer than 4 coplanar points.
        const Scene planar = MakePlanarScene(rng, 3);
        EXPECT_FALSE(SolveMlpnp(planar.world, planar.bearings, {}).has_value());
    }
    {  // Collinear world points (rotation about the line is unobservable).
        Scene line;
        line.T_cw = scene.T_cw;
        const RigidTransformation T_wc = scene.T_cw.Inverse();
        const TPoint3DF origin_c(-1.0, 0.5, 3.0);
        const TVector3DF direction_c = TVector3DF(1.0, -0.3, 0.4).normalized();
        for (int i = 0; i < 20; ++i) {
            const TPoint3DF Xc = origin_c + 0.1 * i * direction_c;
            line.world.push_back(T_wc.Transform(Xc));
            line.bearings.push_back(Xc.normalized());
        }
        EXPECT_FALSE(SolveMlpnp(line.world, line.bearings, {}).has_value());
    }
    {  // The same world point twenty times.
        const std::vector<TPoint3DF> world(20, scene.world.front());
        const std::vector<TPoint3DF> bearings(20, scene.bearings.front());
        EXPECT_FALSE(SolveMlpnp(world, bearings, {}).has_value());
    }
    {  // Mismatched sizes.
        std::vector<TPoint3DF> bearings = scene.bearings;
        bearings.pop_back();
        EXPECT_FALSE(SolveMlpnp(scene.world, bearings, {}).has_value());
        std::vector<Eigen::Matrix3d> short_covariances = covariances;
        short_covariances.pop_back();
        EXPECT_FALSE(SolveMlpnp(scene.world, scene.bearings, short_covariances).has_value());
    }
    {  // A non-finite value anywhere.
        std::vector<TPoint3DF> world = scene.world;
        world[3].x() = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(SolveMlpnp(world, scene.bearings, {}).has_value());
        std::vector<TPoint3DF> bearings = scene.bearings;
        bearings[7].y() = std::numeric_limits<double>::infinity();
        EXPECT_FALSE(SolveMlpnp(scene.world, bearings, {}).has_value());
        std::vector<Eigen::Matrix3d> bad_covariances = covariances;
        bad_covariances[2](0, 0) = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(SolveMlpnp(scene.world, scene.bearings, bad_covariances).has_value());
    }
    {  // A zero bearing and a covariance that is not positive definite.
        std::vector<TPoint3DF> bearings = scene.bearings;
        bearings[4] = TPoint3DF::Zero();
        EXPECT_FALSE(SolveMlpnp(scene.world, bearings, {}).has_value());
        std::vector<Eigen::Matrix3d> flat_covariances = covariances;
        flat_covariances[5].setZero();
        EXPECT_FALSE(SolveMlpnp(scene.world, scene.bearings, flat_covariances).has_value());
    }
}

}  // namespace
}  // namespace voyahslam::geometry
