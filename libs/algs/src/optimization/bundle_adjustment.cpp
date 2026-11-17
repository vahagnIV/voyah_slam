#include "voyahslam/optimization/bundle_adjustment.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <istream>
#include <memory>
#include <ostream>
#include <vector>

#include <g2o/core/base_binary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/hyper_graph_action.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

#include "optimization/projection.h"
#include "voyahslam/logging/logger.h"

namespace voyahslam::optimization {
namespace {

using geometry::Camera;
using geometry::RigidTransformation;
using geometry::TPoint2DF;
using geometry::TPoint3DF;

g2o::SE3Quat ToSE3Quat(const RigidTransformation& pose) {
    return g2o::SE3Quat(pose.rotation(), pose.translation());
}

RigidTransformation FromSE3Quat(const g2o::SE3Quat& pose) {
    return RigidTransformation(pose.rotation().toRotationMatrix(), pose.translation());
}

/// Edges refer to their cameras, never copy them: a Camera holds a shared_ptr to its distortion
/// model, so a copy per edge would cost two contended atomic operations. The cameras live in the
/// caller's const BaProblem (keyframe_cameras, keyframe_stereo): not modified, so not reallocated,
/// while the optimizer and its edges (locals of BundleAdjust) exist.

/// Raw-pixel reprojection error of a world point (vertex 0) seen by a T_cw pose (vertex 1)
/// through the keyframe's camera: e = camera.Project(R X + t) - measurement.
class EdgePixelProjection
    : public g2o::BaseBinaryEdge<2, Eigen::Vector2d, g2o::VertexPointXYZ, g2o::VertexSE3Expmap> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit EdgePixelProjection(const Camera& camera) : camera_(camera) {}

    bool read(std::istream& /*is*/) override { return false; }
    bool write(std::ostream& /*os*/) const override { return false; }

    void computeError() override {
        _error = ProjectPixel(camera_, Pose(), Point()) - _measurement;
    }

    void linearizeOplus() override {
        Eigen::Matrix<precision_t, 2, 6> pose_jacobian;
        Eigen::Matrix<precision_t, 2, 3> point_jacobian;
        PixelJacobians(camera_, Pose(), Point(), pose_jacobian, point_jacobian);
        _jacobianOplusXi = point_jacobian;
        _jacobianOplusXj = pose_jacobian;
    }

private:
    [[nodiscard]] TPoint3DF Point() const { return vertexXn<0>()->estimate(); }
    [[nodiscard]] RigidTransformation Pose() const {
        return FromSE3Quat(vertexXn<1>()->estimate());
    }

    const Camera& camera_;
};

/// Stereo error of a world point (vertex 0) seen by a T_cw pose (vertex 1): the rows of
/// EdgePixelProjection over right.Project(T_rl T_cw X).x() - right_x; measurement =
/// (u_l, v_l, u_r), raw px.
class EdgeStereoProjection
    : public g2o::BaseBinaryEdge<3, Eigen::Vector3d, g2o::VertexPointXYZ, g2o::VertexSE3Expmap> {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EdgeStereoProjection(const Camera& left, const StereoCameras& stereo)
        : left_(left), right_(stereo.right), T_rl_(stereo.T_rl) {}

    bool read(std::istream& /*is*/) override { return false; }
    bool write(std::ostream& /*os*/) const override { return false; }

    void computeError() override {
        _error = StereoPixel(left_, right_, Pose(), T_rl_, Point()) - _measurement;
    }

    void linearizeOplus() override {
        Eigen::Matrix<precision_t, 3, 6> pose_jacobian;
        Eigen::Matrix<precision_t, 3, 3> point_jacobian;
        StereoPixelJacobians(left_, right_, Pose(), T_rl_, Point(), pose_jacobian,
                             point_jacobian);
        _jacobianOplusXi = point_jacobian;
        _jacobianOplusXj = pose_jacobian;
    }

private:
    [[nodiscard]] TPoint3DF Point() const { return vertexXn<0>()->estimate(); }
    [[nodiscard]] RigidTransformation Pose() const {
        return FromSE3Quat(vertexXn<1>()->estimate());
    }

    const Camera& left_;
    const Camera& right_;
    RigidTransformation T_rl_;
};

/// The per-iteration hook of one BundleAdjust call. As a g2o post-iteration action it runs after
/// every finished LM iteration: it records the iteration's plain chi2 and wall time (BaResult::
/// iteration_stats, on_iteration), then evaluates should_stop and, only if that did not fire,
/// budget_exhausted. Check() evaluates should_stop alone before the first iteration. Both are
/// sticky; either one raises the optimizer's force-stop flag (Flag()). should_stop wins over the
/// budget at the same evaluation, so a budget never hides an interruption (the global BA publishes
/// a budget-reached run but never an interrupted one).
class IterationCheck : public g2o::HyperGraphAction {
public:
    IterationCheck(const BundleAdjustmentOptions& options, BaResult& result)
        : options_(options), result_(result) {}

    /// Must be called once the optimizer exists (it is constructed after this action).
    void Attach(g2o::SparseOptimizer* optimizer) { optimizer_ = optimizer; }

    /// Takes the start time of the next iteration (right before optimizer.optimize).
    void Mark() { mark_ = Clock::now(); }

    /// Evaluates should_stop unless it already returned true; true = stop.
    bool Check() {
        if (!stop_ && options_.should_stop) {
            stop_ = options_.should_stop();
            halt_ = halt_ || stop_;
        }
        return stop_;
    }

    [[nodiscard]] bool Stopped() const { return stop_; }
    /// Stopped or budget reached: nothing more is optimized.
    [[nodiscard]] bool Halted() const { return halt_; }
    [[nodiscard]] bool BudgetReached() const { return budget_ && !stop_; }
    bool* Flag() { return &halt_; }

    // initializeOptimization also fires the post-iteration actions, with iteration -1.
    g2o::HyperGraphAction* operator()(const g2o::HyperGraph* /*graph*/,
                                      Parameters* parameters) override {
        const auto* iteration = dynamic_cast<const ParametersIteration*>(parameters);
        if (iteration == nullptr || iteration->iteration < 0) {
            return this;
        }
        // Recomputed here: after a rejected last LM trial the cached errors are those of the
        // rejected step. (g2o's batch statistics stay off: their record is a process-wide
        // static, shared with the Mapper's concurrent local BA.)
        optimizer_->computeActiveErrors();
        const Clock::time_point now = Clock::now();
        BaIterationStats stats;
        stats.iteration = static_cast<int>(result_.iteration_stats.size());
        stats.chi2 = optimizer_->activeChi2();
        stats.milliseconds = 1e3 * std::chrono::duration<double>(now - mark_).count();
        mark_ = now;
        result_.iteration_stats.push_back(stats);
        if (options_.on_iteration) {
            options_.on_iteration(stats);
        }
        Check();
        if (!stop_ && !budget_ && options_.budget_exhausted) {
            budget_ = options_.budget_exhausted();
            halt_ = halt_ || budget_;
        }
        return this;
    }

private:
    using Clock = std::chrono::steady_clock;

    const BundleAdjustmentOptions& options_;
    BaResult& result_;
    g2o::SparseOptimizer* optimizer_ = nullptr;
    Clock::time_point mark_ = Clock::now();
    bool stop_ = false;
    bool budget_ = false;
    bool halt_ = false;
};

bool IsFinite(const RigidTransformation& pose) {
    return pose.rotation().allFinite() && pose.translation().allFinite();
}

bool IsValid(const BaProblem& problem) {
    if (problem.keyframe_poses.empty() || problem.points.cols() == 0 ||
        problem.observations.empty() ||
        problem.keyframe_fixed.size() != problem.keyframe_poses.size() ||
        problem.keyframe_cameras.size() != problem.keyframe_poses.size() ||
        (!problem.keyframe_stereo.empty() &&
         problem.keyframe_stereo.size() != problem.keyframe_poses.size()) ||
        !problem.points.allFinite()) {
        return false;
    }
    for (const std::optional<StereoCameras>& stereo : problem.keyframe_stereo) {
        if (stereo && (!IsFinite(stereo->T_rl) || !stereo->right.K.allFinite())) {
            return false;
        }
    }
    for (const Camera& camera : problem.keyframe_cameras) {
        if (!camera.K.allFinite()) {
            return false;
        }
    }
    for (const RigidTransformation& pose : problem.keyframe_poses) {
        if (!IsFinite(pose)) {
            return false;
        }
    }
    const auto num_points = static_cast<size_t>(problem.points.cols());
    for (const BaObservation& observation : problem.observations) {
        if (observation.keyframe >= problem.keyframe_poses.size() ||
            observation.point >= num_points || !observation.measurement.allFinite() ||
            !std::isfinite(observation.sigma) || observation.sigma <= 0.0) {
            return false;
        }
        if (observation.right_x &&
            (!std::isfinite(*observation.right_x) || problem.keyframe_stereo.empty() ||
             !problem.keyframe_stereo[observation.keyframe])) {
            return false;
        }
    }
    return true;
}

// One logger for all calls; created on first use (after the app set the level).
const std::shared_ptr<spdlog::logger>& Log() {
    static const std::shared_ptr<spdlog::logger> log = Logger::CreateLogger("BundleAdjust");
    return log;
}

}  // namespace

BaResult BundleAdjust(const BaProblem& problem, const BundleAdjustmentOptions& options) {
    BaResult result;
    if (!IsValid(problem) || options.robust_iterations < 0 || options.iterations < 0 ||
        !(options.huber_chi2 > 0.0) || !(options.stereo_chi2 > 0.0)) {
        Log()->debug("BA skipped: invalid problem or options ({} keyframes, {} cameras, {} points, "
                     "{} observations)",
                     problem.keyframe_poses.size(), problem.keyframe_cameras.size(),
                     problem.points.cols(), problem.observations.size());
        return result;
    }
    const auto num_fixed = static_cast<size_t>(
        std::count(problem.keyframe_fixed.begin(), problem.keyframe_fixed.end(), true));
    Log()->debug("BA: {} keyframes ({} fixed), {} points, {} observations, {} {}+{} iterations",
                 problem.keyframe_poses.size(), num_fixed, problem.points.cols(),
                 problem.observations.size(), options.robust ? "robust" : "plain",
                 options.robust_iterations, options.iterations);

    // Outlives the optimizer, which holds a pointer to it and to its flag.
    IterationCheck stop_check(options, result);
    using BlockSolver = g2o::BlockSolver_6_3;
    auto linear_solver = std::make_unique<g2o::LinearSolverEigen<BlockSolver::PoseMatrixType>>();
    g2o::SparseOptimizer optimizer;
    // The optimizer owns the algorithm, the vertices and the edges (and the edges their kernels).
    optimizer.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(
        std::make_unique<BlockSolver>(std::move(linear_solver))));
    optimizer.setVerbose(false);
    stop_check.Attach(&optimizer);
    if (options.should_stop || options.budget_exhausted || options.on_iteration) {
        optimizer.addPostIterationAction(&stop_check);
        optimizer.setForceStopFlag(stop_check.Flag());
    }

    // Only vertices that take part in an observation enter the graph.
    const size_t num_keyframes = problem.keyframe_poses.size();
    const auto num_points = static_cast<size_t>(problem.points.cols());
    std::vector<g2o::VertexSE3Expmap*> pose_vertices(num_keyframes, nullptr);
    std::vector<g2o::VertexPointXYZ*> point_vertices(num_points, nullptr);
    std::vector<g2o::OptimizableGraph::Edge*> edges;
    std::vector<double> edge_chi2_threshold;   // outlier test (and kernel delta^2) per edge
    edges.reserve(problem.observations.size());
    edge_chi2_threshold.reserve(problem.observations.size());
    for (const BaObservation& observation : problem.observations) {
        g2o::VertexSE3Expmap*& pose_vertex = pose_vertices[observation.keyframe];
        if (pose_vertex == nullptr) {
            pose_vertex = new g2o::VertexSE3Expmap();
            pose_vertex->setId(static_cast<int>(observation.keyframe));
            pose_vertex->setEstimate(ToSE3Quat(problem.keyframe_poses[observation.keyframe]));
            pose_vertex->setFixed(problem.keyframe_fixed[observation.keyframe]);
            optimizer.addVertex(pose_vertex);
        }
        g2o::VertexPointXYZ*& point_vertex = point_vertices[observation.point];
        if (point_vertex == nullptr) {
            point_vertex = new g2o::VertexPointXYZ();
            point_vertex->setId(static_cast<int>(num_keyframes + observation.point));
            point_vertex->setEstimate(
                problem.points.col(static_cast<Eigen::Index>(observation.point)));
            point_vertex->setMarginalized(true);
            optimizer.addVertex(point_vertex);
        }

        const Camera& camera = problem.keyframe_cameras[observation.keyframe];
        const double information = 1.0 / (observation.sigma * observation.sigma);
        g2o::OptimizableGraph::Edge* edge = nullptr;
        double chi2_threshold = options.huber_chi2;
        if (observation.right_x) {
            auto* stereo_edge = new EdgeStereoProjection(
                camera, *problem.keyframe_stereo[observation.keyframe]);
            stereo_edge->setVertex(0, point_vertex);
            stereo_edge->setVertex(1, pose_vertex);
            stereo_edge->setMeasurement(Eigen::Vector3d(
                observation.measurement.x(), observation.measurement.y(), *observation.right_x));
            stereo_edge->setInformation(Eigen::Matrix3d::Identity() * information);
            edge = stereo_edge;
            chi2_threshold = options.stereo_chi2;
        } else {
            auto* mono_edge = new EdgePixelProjection(camera);
            mono_edge->setVertex(0, point_vertex);
            mono_edge->setVertex(1, pose_vertex);
            mono_edge->setMeasurement(observation.measurement);
            mono_edge->setInformation(Eigen::Matrix2d::Identity() /
                                      (observation.sigma * observation.sigma));
            edge = mono_edge;
        }
        if (options.robust) {
            auto* kernel = new g2o::RobustKernelHuber();
            kernel->setDelta(std::sqrt(chi2_threshold));
            edge->setRobustKernel(kernel);
        }
        optimizer.addEdge(edge);
        edges.push_back(edge);
        edge_chi2_threshold.push_back(chi2_threshold);
    }

    // Positive depth of observation i at the current estimates (stereo: in both cameras).
    const auto in_front = [&](size_t i) {
        const BaObservation& observation = problem.observations[i];
        const TPoint3DF xc =
            FromSE3Quat(pose_vertices[observation.keyframe]->estimate())
                .Transform(TPoint3DF(point_vertices[observation.point]->estimate()));
        if (!(xc.z() > 0.0)) {
            return false;
        }
        return !observation.right_x ||
               problem.keyframe_stereo[observation.keyframe]->T_rl.Transform(xc).z() > 0.0;
    };

    // Plain chi2 sum over the edges the next pass optimizes (level 0).
    const auto active_cost = [&] {
        double cost = 0.0;
        for (g2o::OptimizableGraph::Edge* edge : edges) {
            if (edge->level() == 0) {
                edge->computeError();
                cost += edge->chi2();
            }
        }
        return cost;
    };

    // Runs one pass over the level-0 edges; false if the optimizer fails.
    const auto run_pass = [&](const char* stage, int iterations) {
        if (iterations == 0) {
            return true;
        }
        // g2o asserts (Debug) or is undefined (Release) in a problem without a free
        // pose block: every level-0 edge then touches only fixed keyframes (e.g. the
        // robust stage deactivated all the edges of the free ones). Nothing to optimize.
        bool any_free_pose = false;
        for (size_t i = 0; i < edges.size() && !any_free_pose; ++i) {
            any_free_pose = edges[i]->level() == 0 && !problem.keyframe_fixed[problem.observations[i].keyframe];
        }
        if (!any_free_pose) {
            Log()->debug("BA {} stage failed: no active edge touches a free keyframe", stage);
            return false;
        }
        const double cost_before = active_cost();
        if (!optimizer.initializeOptimization(0)) {
            Log()->debug("BA {} stage failed: optimizer could not initialize (no active edges?)", stage);
            return false;
        }
        stop_check.Mark();
        const int performed = optimizer.optimize(iterations);
        if (performed <= 0) {
            Log()->debug("BA {} stage failed: optimizer returned {}", stage, performed);
            return false;
        }
        result.iterations += performed;
        Log()->debug("BA {} stage: cost {:.4g} -> {:.4g} in {} iterations", stage, cost_before,
                     active_cost(), performed);
        return true;
    };

    for (g2o::OptimizableGraph::Edge* edge : edges) {
        edge->computeError();
        result.initial_cost += edge->chi2();
    }

    // The stage that runs next (0 robust, 1 plain); reported if should_stop interrupts it.
    int stage = 0;
    if (stop_check.Check()) {
        Log()->debug("BA interrupted before the first iteration");
    } else if (options.robust) {
        if (!run_pass("robust", options.robust_iterations)) {
            return result;
        }
        if (!stop_check.Halted()) {
            // Deactivate the outliers of the robust pass; the plain pass runs without a kernel.
            size_t num_deactivated = 0;
            for (size_t i = 0; i < edges.size(); ++i) {
                g2o::OptimizableGraph::Edge* edge = edges[i];
                edge->computeError();
                if (edge->chi2() > edge_chi2_threshold[i] || !in_front(i)) {
                    edge->setLevel(1);
                    ++num_deactivated;
                }
                edge->setRobustKernel(nullptr);
            }
            Log()->debug("BA deactivated {} of {} observations as outliers", num_deactivated,
                         edges.size());
            stage = 1;
            if (!run_pass("plain", options.iterations)) {
                return result;
            }
        }
    } else {
        stage = 1;
        if (!run_pass("plain", options.robust_iterations + options.iterations)) {
            return result;
        }
    }
    result.interrupted = stop_check.Stopped();
    result.budget_reached = stop_check.BudgetReached();
    result.stage_reached = result.interrupted ? stage : 2;
    if (result.interrupted) {
        Log()->debug("BA interrupted in stage {} after {} iterations", stage, result.iterations);
    } else if (result.budget_reached) {
        Log()->debug("BA budget reached in stage {} after {} iterations", stage, result.iterations);
    }

    // Fixed keyframes keep their input pose exactly; free ones are read back.
    result.keyframe_poses = problem.keyframe_poses;
    for (size_t k = 0; k < num_keyframes; ++k) {
        if (pose_vertices[k] != nullptr && !problem.keyframe_fixed[k]) {
            result.keyframe_poses[k] = FromSE3Quat(pose_vertices[k]->estimate());
        }
    }
    result.points = problem.points;
    for (size_t i = 0; i < num_points; ++i) {
        if (point_vertices[i] != nullptr) {
            result.points.col(static_cast<Eigen::Index>(i)) = point_vertices[i]->estimate();
        }
    }

    // chi2 / inlier for every edge, the deactivated ones included.
    result.chi2.reserve(edges.size());
    result.inlier.reserve(edges.size());
    for (size_t i = 0; i < edges.size(); ++i) {
        g2o::OptimizableGraph::Edge* edge = edges[i];
        edge->computeError();
        const double chi2 = edge->chi2();
        result.chi2.push_back(chi2);
        result.inlier.push_back(chi2 <= edge_chi2_threshold[i] && in_front(i));
        if (edge->level() == 0) {
            result.final_cost += chi2;
        }
    }

    result.success = result.points.allFinite();
    for (const RigidTransformation& pose : result.keyframe_poses) {
        result.success = result.success && IsFinite(pose);
    }
    if (!result.success) {
        Log()->debug("BA failed: non-finite result");
    }
    return result;
}

}  // namespace voyahslam::optimization
