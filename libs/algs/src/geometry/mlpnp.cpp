// MLPnP: Urban, Leitloff, Hinz. "MLPnP - A Real-Time Maximum Likelihood Solution to the
// Perspective-n-Point Problem". ISPRS Annals of the Photogrammetry, Remote Sensing and Spatial
// Information Sciences III-3, 2016.
//
// Written from the published method only. Method, in the paper's order:
//   1. every observation is a unit bearing v with a covariance (here propagated from the pixel noise
//      through the camera's unprojection, see BearingCovariance);
//   2. the two directions r, s orthogonal to v (its null space) give two collinearity equations
//      rᵀ(R X + t) = 0 and sᵀ(R X + t) = 0 that are linear in the entries of R and t;
//   3. the 2x2 covariance of the equations is [r s]ᵀ Σ_v [r s]; its inverse weights them;
//   4. the weighted homogeneous system is solved for the smallest singular vector: 12 unknowns (R
//      and t) for a general scene, 9 (two columns of R in the plane's frame, and t) for a planar one;
//   5. R is the closest rotation of the estimate (singular value decomposition) and the scale of
//      the singular values fixes t;
//   6. Gauss-Newton steps on the weighted null-space residuals refine the pose, with a Rodrigues
//      update of R.
// Implementation choices of this file: the point set is centred and scaled first (the system is
// then well conditioned whatever the world coordinates), the sign of the homogeneous solution is
// chosen so that the points lie in front of the camera, and the refinement residual is the null
// space projection of the unit direction of R X + t (an angular error), so that points at different
// depths are comparable under the bearing covariance.

#include "voyahslam/geometry/mlpnp.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace voyahslam::geometry {

namespace {

using Matrix2x3 = Eigen::Matrix<double, 2, 3>;
using Matrix3x2 = Eigen::Matrix<double, 3, 2>;
using Vector9 = Eigen::Matrix<double, 9, 1>;
using Vector12 = Eigen::Matrix<double, 12, 1>;
using Matrix9 = Eigen::Matrix<double, 9, 9>;
using Matrix12 = Eigen::Matrix<double, 12, 12>;
using Matrix2x6 = Eigen::Matrix<double, 2, 6>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

constexpr size_t kMinPointsGeneral = 6;
constexpr size_t kMinPointsPlanar = 4;
// Eigenvalues of the centred world points' covariance: below this share of the largest the points
// are planar (the smallest) or collinear (the middle one). The share is of variances (1e-3 of the
// spread in length).
constexpr double kPlanarEigenvalueShare = 1e-6;
// A weighted system whose second smallest eigenvalue is below this share of the largest has no
// unique solution (rank deficient).
constexpr double kRankEigenvalueShare = 1e-13;
// The recovered rotation estimate must have its smallest singular value above this share of the largest.
constexpr double kMinSingularValueShare = 1e-8;
constexpr int kMaxRefinementIterations = 10;
constexpr double kRefinementStepTolerance = 1e-13;
// Finite difference step of the bearing Jacobian, in pixels.
constexpr double kBearingJacobianStepPx = 0.25;

TVector3DF UnitBearingOf(const Camera& camera, const TPoint2DF& pixel) {
    return camera.Unproject(pixel).normalized();
}

// Two orthonormal directions orthogonal to the unit vector v.
Matrix3x2 NullSpaceOf(const TVector3DF& v) {
    // The cross product with the axis least aligned with v is well conditioned.
    int axis = 0;
    v.cwiseAbs().minCoeff(&axis);
    TVector3DF helper = TVector3DF::Zero();
    helper(axis) = 1.0;
    const TVector3DF r = v.cross(helper).normalized();
    const TVector3DF s = v.cross(r);
    Matrix3x2 basis;
    basis.col(0) = r;
    basis.col(1) = s;
    return basis;
}

}  // namespace

Eigen::Matrix3d BearingCovariance(const Camera& camera, const TPoint2DF& pixel, double sigma_px) {
    Eigen::Matrix<double, 3, 2> jacobian;
    for (int axis = 0; axis < 2; ++axis) {
        TPoint2DF step = TPoint2DF::Zero();
        step(axis) = kBearingJacobianStepPx;
        jacobian.col(axis) =
            (UnitBearingOf(camera, pixel + step) - UnitBearingOf(camera, pixel - step)) / (2.0 * kBearingJacobianStepPx);
    }
    return sigma_px * sigma_px * (jacobian * jacobian.transpose());
}

std::optional<RigidTransformation> SolveMlpnp(const std::vector<TPoint3DF>& world,
                                              const std::vector<TPoint3DF>& bearings,
                                              const std::vector<Eigen::Matrix3d>& bearing_covariances) {
    const size_t n = world.size();
    if (bearings.size() != n || n < kMinPointsPlanar) return std::nullopt;
    const bool weighted = !bearing_covariances.empty();
    if (weighted && bearing_covariances.size() != n) return std::nullopt;

    // Centre and scale the world points; their covariance tells planar from general from collinear.
    TPoint3DF centroid = TPoint3DF::Zero();
    for (const TPoint3DF& X : world) {
        if (!X.allFinite()) return std::nullopt;
        centroid += X;
    }
    centroid /= static_cast<double>(n);
    double spread = 0.0;
    for (const TPoint3DF& X : world) spread += (X - centroid).squaredNorm();
    spread = std::sqrt(spread / static_cast<double>(n));  // RMS distance to the centroid
    if (!(spread > 0.0) || !std::isfinite(spread)) return std::nullopt;
    std::vector<TPoint3DF> points(n);  // X' = (X - c) / spread
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < n; ++i) {
        points[i] = (world[i] - centroid) / spread;
        covariance += points[i] * points[i].transpose();
    }
    covariance /= static_cast<double>(n);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> point_eigen(covariance);
    if (point_eigen.info() != Eigen::Success) return std::nullopt;
    const Eigen::Vector3d point_variance = point_eigen.eigenvalues();  // ascending
    if (!(point_variance(2) > 0.0)) return std::nullopt;
    if (point_variance(1) < kPlanarEigenvalueShare * point_variance(2)) return std::nullopt;  // collinear
    const bool planar = point_variance(0) < kPlanarEigenvalueShare * point_variance(2);
    if (n < (planar ? kMinPointsPlanar : kMinPointsGeneral)) return std::nullopt;

    // Unit bearings and their weighted equations.
    std::vector<TPoint3DF> unit(n);
    std::vector<Matrix2x3> Q(n);
    for (size_t i = 0; i < n; ++i) {
        if (!bearings[i].allFinite()) return std::nullopt;
        const double length = bearings[i].norm();
        if (!(length > 0.0)) return std::nullopt;
        unit[i] = bearings[i] / length;
        const Matrix3x2 basis = NullSpaceOf(unit[i]);
        if (!weighted) {
            Q[i] = basis.transpose();
            continue;
        }
        if (!bearing_covariances[i].allFinite()) return std::nullopt;
        Eigen::Matrix2d equation_covariance = basis.transpose() * bearing_covariances[i] * basis;
        equation_covariance = 0.5 * (equation_covariance + equation_covariance.transpose());
        const Eigen::LLT<Eigen::Matrix2d> llt(equation_covariance);
        if (llt.info() != Eigen::Success) return std::nullopt;
        const Eigen::Matrix2d L_inverse = Eigen::Matrix2d(llt.matrixL()).inverse();
        if (!L_inverse.allFinite()) return std::nullopt;
        Q[i] = L_inverse * basis.transpose();
    }

    // Rotation and normalised translation (X_c / spread = R X' + t_n) from the linear system.
    TMatrix33F R;
    TVector3DF t_n;
    if (!planar) {
        // Unknowns x = [R row-major (9); t_n (3)]; equation q·(R X' + t_n) = 0 for each row q of Q.
        Matrix12 normal = Matrix12::Zero();
        for (size_t i = 0; i < n; ++i) {
            for (int k = 0; k < 2; ++k) {
                const Eigen::Vector3d q = Q[i].row(k).transpose();
                Vector12 row;
                for (int a = 0; a < 3; ++a) row.segment<3>(3 * a) = q(a) * points[i];
                row.segment<3>(9) = q;
                normal += row * row.transpose();
            }
        }
        const Eigen::SelfAdjointEigenSolver<Matrix12> eigen(normal);
        if (eigen.info() != Eigen::Success) return std::nullopt;
        if (!(eigen.eigenvalues()(1) > kRankEigenvalueShare * eigen.eigenvalues()(11))) return std::nullopt;
        Vector12 x = eigen.eigenvectors().col(0);
        TMatrix33F R_estimate;
        for (int a = 0; a < 3; ++a) R_estimate.row(a) = x.segment<3>(3 * a).transpose();
        TVector3DF t_estimate = x.segment<3>(9);
        double depth_sum = 0.0;
        for (size_t i = 0; i < n; ++i) depth_sum += unit[i].dot(R_estimate * points[i] + t_estimate);
        if (!(depth_sum != 0.0)) return std::nullopt;
        if (depth_sum < 0.0) {
            R_estimate = -R_estimate;
            t_estimate = -t_estimate;
        }
        if (!(R_estimate.determinant() > 0.0)) return std::nullopt;
        const Eigen::JacobiSVD<TMatrix33F> svd(R_estimate, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const TVector3DF singular = svd.singularValues();
        if (!(singular(2) > kMinSingularValueShare * singular(0))) return std::nullopt;
        const double scale = singular.mean();
        R = svd.matrixU() * svd.matrixV().transpose();
        t_n = t_estimate / scale;
    } else {
        // The plane's frame E = [e1 e2 e3] (e1, e2 spanning the points, e3 = e1 x e2); the point
        // has the plane coordinates (a, b) = (e1·X', e2·X') and X_c ∝ (R e1) a + (R e2) b + t_n.
        const TVector3DF e1 = point_eigen.eigenvectors().col(2);
        const TVector3DF e2 = point_eigen.eigenvectors().col(1);
        TMatrix33F E;
        E.col(0) = e1;
        E.col(1) = e2;
        E.col(2) = e1.cross(e2);
        Matrix9 normal = Matrix9::Zero();
        for (size_t i = 0; i < n; ++i) {
            const double a = e1.dot(points[i]);
            const double b = e2.dot(points[i]);
            for (int k = 0; k < 2; ++k) {
                const Eigen::Vector3d q = Q[i].row(k).transpose();
                Vector9 row;
                row.segment<3>(0) = a * q;
                row.segment<3>(3) = b * q;
                row.segment<3>(6) = q;
                normal += row * row.transpose();
            }
        }
        const Eigen::SelfAdjointEigenSolver<Matrix9> eigen(normal);
        if (eigen.info() != Eigen::Success) return std::nullopt;
        if (!(eigen.eigenvalues()(1) > kRankEigenvalueShare * eigen.eigenvalues()(8))) return std::nullopt;
        Vector9 x = eigen.eigenvectors().col(0);
        double depth_sum = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double a = e1.dot(points[i]);
            const double b = e2.dot(points[i]);
            depth_sum += unit[i].dot(a * x.segment<3>(0) + b * x.segment<3>(3) + x.segment<3>(6));
        }
        if (!(depth_sum != 0.0)) return std::nullopt;
        if (depth_sum < 0.0) x = -x;
        const TVector3DF c1 = x.segment<3>(0);
        const TVector3DF c2 = x.segment<3>(3);
        const double scale = 0.5 * (c1.norm() + c2.norm());
        if (!(scale > 0.0) || !std::isfinite(scale)) return std::nullopt;
        TMatrix33F R_estimate;  // = scale * R E
        R_estimate.col(0) = c1;
        R_estimate.col(1) = c2;
        R_estimate.col(2) = c1.cross(c2) / scale;
        const Eigen::JacobiSVD<TMatrix33F> svd(R_estimate, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const TVector3DF singular = svd.singularValues();
        if (!(singular(2) > kMinSingularValueShare * singular(0))) return std::nullopt;
        R = svd.matrixU() * svd.matrixV().transpose() * E.transpose();
        t_n = x.segment<3>(6) / scale;
    }
    if (!(R.allFinite() && t_n.allFinite())) return std::nullopt;

    // Gauss-Newton on the weighted null-space residuals of the unit direction of R X' + t_n, a step
    // accepted only when it lowers the cost. Left update: R <- exp([δ]x) R, t_n <- t_n + τ.
    const auto cost_of = [&](const TMatrix33F& R_i, const TVector3DF& t_i, double& out_cost) {
        out_cost = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const TVector3DF Xc = R_i * points[i] + t_i;
            const double norm = Xc.norm();
            if (!(norm > 0.0) || !std::isfinite(norm)) return false;
            out_cost += (Q[i] * (Xc / norm)).squaredNorm();
        }
        return std::isfinite(out_cost);
    };
    double cost = 0.0;
    if (!cost_of(R, t_n, cost)) return std::nullopt;
    for (int iteration = 0; iteration < kMaxRefinementIterations && cost > 0.0; ++iteration) {
        Matrix6 H = Matrix6::Zero();
        Vector6 g = Vector6::Zero();
        for (size_t i = 0; i < n; ++i) {
            const TVector3DF RX = R * points[i];
            const TVector3DF Xc = RX + t_n;
            const double norm = Xc.norm();
            const TVector3DF u = Xc / norm;
            const Eigen::Vector2d e = Q[i] * u;
            const Matrix2x3 dr = Q[i] * (Eigen::Matrix3d::Identity() - u * u.transpose()) / norm;
            Matrix2x6 J;
            Eigen::Matrix3d skew;
            skew << 0.0, -RX.z(), RX.y(), RX.z(), 0.0, -RX.x(), -RX.y(), RX.x(), 0.0;
            J.leftCols<3>() = -dr * skew;
            J.rightCols<3>() = dr;
            H += J.transpose() * J;
            g += J.transpose() * e;
        }
        const Eigen::LDLT<Matrix6> ldlt(H);
        if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) break;
        const Vector6 step = -ldlt.solve(g);
        if (!step.allFinite()) break;
        const TVector3DF delta = step.head<3>();
        const double angle = delta.norm();
        const TMatrix33F update =
            angle > 0.0 ? Eigen::AngleAxisd(angle, delta / angle).toRotationMatrix() : TMatrix33F::Identity();
        const TMatrix33F R_next = update * R;
        const TVector3DF t_next = t_n + step.tail<3>();
        double cost_next = 0.0;
        if (!cost_of(R_next, t_next, cost_next) || !(cost_next < cost)) break;
        R = R_next;
        t_n = t_next;
        cost = cost_next;
        if (step.norm() < kRefinementStepTolerance) break;
    }

    // Back to the world frame: X_c = R X + t with t = spread t_n - R c.
    const TVector3DF t = spread * t_n - R * centroid;
    if (!(R.allFinite() && t.allFinite())) return std::nullopt;
    return RigidTransformation(R, t);
}

}  // namespace voyahslam::geometry
