#ifndef FAST_LIVO_LIO_DEGENERACY_H
#define FAST_LIVO_LIO_DEGENERACY_H

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

namespace fast_livo
{

using Matrix6d = Eigen::Matrix<double, 6, 6>;

struct LioObservabilityMetrics
{
  bool valid = false;
  Eigen::Vector3d rotation_eigenvalues = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation_eigenvectors = Eigen::Matrix3d::Identity();
  Eigen::Vector3d weak_rotation_direction_body = Eigen::Vector3d::UnitX();
  double rotation_eigenvalue_ratio = 0.0;
  double rotation_condition_number = std::numeric_limits<double>::infinity();
  Eigen::Vector3d translation_eigenvalues = Eigen::Vector3d::Zero();
  Eigen::Matrix3d translation_eigenvectors = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d conditional_translation_information = Eigen::Matrix3d::Zero();
  Eigen::Vector3d weak_translation_direction_world = Eigen::Vector3d::UnitX();
  double translation_eigenvalue_ratio = 0.0;
  double translation_condition_number = std::numeric_limits<double>::infinity();
};

inline LioObservabilityMetrics analyzeLioPoseInformation(
    const Matrix6d &pose_information,
    double rotation_regularization,
    bool use_conditional_translation_information)
{
  LioObservabilityMetrics result;
  if (!pose_information.allFinite()) return result;

  // StatesGroup is [right SO(3), world translation, exposure, velocity, ...].
  // The corresponding point-to-plane Jacobian uses the same first-six order.
  const Matrix6d information = 0.5 * (pose_information + pose_information.transpose());
  if (!information.allFinite()) return result;
  const Eigen::Matrix3d h_rr = information.block<3, 3>(0, 0);
  const Eigen::Matrix3d h_rt = information.block<3, 3>(0, 3);
  const Eigen::Matrix3d h_tr = information.block<3, 3>(3, 0);
  const Eigen::Matrix3d h_tt = information.block<3, 3>(3, 3);

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rotation_solver(h_rr);
  const double rotation_negative_tolerance =
      1e-10 * std::max(1.0, h_rr.cwiseAbs().maxCoeff());
  if (rotation_solver.info() != Eigen::Success) return result;
  if (!rotation_solver.eigenvalues().allFinite() ||
      rotation_solver.eigenvalues()[0] < -rotation_negative_tolerance)
    return result;

  Eigen::Matrix3d translation_information = h_tt;
  if (use_conditional_translation_information)
  {
    const Eigen::Matrix3d regularized_rotation =
        h_rr + Eigen::Matrix3d::Identity() * std::max(rotation_regularization, 1e-12);
    const Eigen::LDLT<Eigen::Matrix3d> rotation_ldlt(regularized_rotation);
    if (rotation_ldlt.info() != Eigen::Success || !rotation_ldlt.vectorD().allFinite() ||
        rotation_ldlt.vectorD().minCoeff() <= 0.0)
      return result;
    const Eigen::Matrix3d rotation_to_translation = rotation_ldlt.solve(h_rt);
    if (!rotation_to_translation.allFinite()) return result;
    translation_information -= h_tr * rotation_to_translation;
  }
  translation_information = 0.5 * (translation_information + translation_information.transpose());
  if (!translation_information.allFinite()) return result;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> translation_solver(translation_information);
  const double translation_negative_tolerance =
      1e-10 * std::max(1.0, translation_information.cwiseAbs().maxCoeff());
  if (translation_solver.info() != Eigen::Success) return result;
  if (!translation_solver.eigenvalues().allFinite() ||
      translation_solver.eigenvalues()[0] < -translation_negative_tolerance)
    return result;

  result.rotation_eigenvalues = rotation_solver.eigenvalues().cwiseMax(0.0);
  result.rotation_eigenvectors = rotation_solver.eigenvectors();
  result.weak_rotation_direction_body = result.rotation_eigenvectors.col(0).normalized();
  result.translation_eigenvalues = translation_solver.eigenvalues().cwiseMax(0.0);
  result.translation_eigenvectors = translation_solver.eigenvectors();
  result.conditional_translation_information = translation_information;
  const double weak_direction_norm = result.translation_eigenvectors.col(0).norm();
  if (!std::isfinite(weak_direction_norm) || weak_direction_norm <= 1e-12) return result;
  result.weak_translation_direction_world =
      result.translation_eigenvectors.col(0) / weak_direction_norm;

  const double lambda_min = result.translation_eigenvalues[0];
  const double lambda_max = result.translation_eigenvalues[2];
  const double rotation_lambda_min = result.rotation_eigenvalues[0];
  const double rotation_lambda_max = result.rotation_eigenvalues[2];
  if (rotation_lambda_max > 1e-12)
  {
    result.rotation_eigenvalue_ratio = rotation_lambda_min / rotation_lambda_max;
    result.rotation_condition_number = rotation_lambda_min > 1e-12 ?
        rotation_lambda_max / rotation_lambda_min : std::numeric_limits<double>::infinity();
  }
  if (lambda_max > 1e-12)
  {
    result.translation_eigenvalue_ratio = lambda_min / lambda_max;
    result.translation_condition_number =
        lambda_min > 1e-12 ? lambda_max / lambda_min : std::numeric_limits<double>::infinity();
  }
  result.valid = result.rotation_eigenvalues.allFinite() &&
                 result.rotation_eigenvectors.allFinite() &&
                 result.weak_rotation_direction_body.allFinite() &&
                 result.translation_eigenvalues.allFinite() &&
                 result.weak_translation_direction_world.allFinite();
  return result;
}

// Restrict the Schur complement to the plane normal to measured gravity.
// Projecting a tilted 3-D eigenvector onto that plane can suppress a strong axis.
inline Eigen::Matrix3d lioWeakHorizontalProjector(
    const LioObservabilityMetrics &metrics, const Eigen::Vector3d &gravity,
    double ratio, double absolute_floor = 0.0)
{
  if (!metrics.valid || !gravity.allFinite() || gravity.norm() < 1e-6)
    return Eigen::Matrix3d::Zero();
  const Eigen::Vector3d up = gravity.normalized();
  Eigen::Matrix<double, 3, 2> basis;
  basis.col(0) = up.unitOrthogonal();
  basis.col(1) = up.cross(basis.col(0));
  const Eigen::Matrix2d horizontal =
      basis.transpose() * metrics.conditional_translation_information * basis;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver;
  solver.computeDirect(horizontal);
  if (solver.info() != Eigen::Success) return Eigen::Matrix3d::Zero();
  const double cutoff = std::max(absolute_floor, ratio * metrics.translation_eigenvalues[2]);
  Eigen::Matrix3d weak = Eigen::Matrix3d::Zero();
  for (int i = 0; i < 2; ++i)
    if (solver.eigenvalues()[i] < cutoff || solver.eigenvalues()[i] <= 1e-12)
    {
      const Eigen::Vector3d axis = basis * solver.eigenvectors().col(i);
      weak += axis * axis.transpose();
    }
  return weak;
}

// Only consecutive accepted, clear scans count towards recovery. A timeout
// cannot supply evidence that the map is safe to write again.
inline bool updateLioMapFreeze(bool frozen, bool request, bool healthy,
                               int recovery_required, int &recovery)
{
  if (request || !frozen || !healthy)
  {
    recovery = 0;
    return request || frozen;
  }
  if (++recovery < recovery_required) return true;
  recovery = 0;
  return false;
}

struct LioDegeneracyMapFreezeInput
{
  bool map_guard_enabled = false;
  bool freeze_on_degeneracy = true;
  bool is_severely_degenerate = false;
  bool direction_conflict = false;
  bool committed = false;
  int committed_map_inserts = 0;
  int min_warmup_map_inserts = 15;
  double predicted_speed_mps = std::numeric_limits<double>::quiet_NaN();
  double step_displacement_m = std::numeric_limits<double>::quiet_NaN();
  double stationary_speed_threshold_mps = 0.05;
  double stationary_step_threshold_m = 0.01;
};

// Three-state severe-degeneracy map freeze request policy:
// 1. Initial map warmup (< min_warmup_map_inserts committed inserts): allow
//    base map construction unless an explicit direction conflict is present.
// 2. Verified stationary (finite speed < stationary_speed_threshold_mps AND
//    finite inter-scan displacement < stationary_step_threshold_m, no conflict):
//    allow stationary scans without pointless freeze.
// 3. Moving (including slow crawling, e.g. 0.10-0.25 m/s) or non-finite motion:
//    request severe-degeneracy freeze.
inline bool shouldRequestLioDegeneracyMapFreeze(const LioDegeneracyMapFreezeInput &input)
{
  if (!input.map_guard_enabled || !input.freeze_on_degeneracy || !input.is_severely_degenerate)
    return false;
  if (input.direction_conflict)
    return true;
  if (!input.committed)
    return false;
  if (input.committed_map_inserts < std::max(0, input.min_warmup_map_inserts))
    return false;
  const bool motion_finite =
      std::isfinite(input.predicted_speed_mps) && std::isfinite(input.step_displacement_m);
  const bool verified_stationary =
      motion_finite &&
      input.predicted_speed_mps >= 0.0 &&
      input.step_displacement_m >= 0.0 &&
      input.predicted_speed_mps < input.stationary_speed_threshold_mps &&
      input.step_displacement_m < input.stationary_step_threshold_m;
  return !verified_stationary;
}

inline Eigen::Vector3d lioTranslationInformationWeights(
    const LioObservabilityMetrics &metrics,
    double damping_eigenvalue)
{
  Eigen::Vector3d weights = Eigen::Vector3d::Ones();
  if (!metrics.valid || damping_eigenvalue <= 0.0) return weights;
  for (int i = 0; i < 3; ++i)
  {
    const double eigenvalue = std::max(0.0, metrics.translation_eigenvalues[i]);
    weights[i] = eigenvalue / (eigenvalue + damping_eigenvalue);
  }
  return weights;
}

inline Eigen::Vector3d lioRelativeEigenDirectionWeights(
    const Eigen::Vector3d &eigenvalues,
    double relative_threshold)
{
  Eigen::Vector3d weights = Eigen::Vector3d::Ones();
  if (!eigenvalues.allFinite() || relative_threshold <= 0.0) return weights;
  const double lambda_max = eigenvalues.maxCoeff();
  if (!(lambda_max > 1e-12)) return Eigen::Vector3d::Zero();
  for (int i = 0; i < 3; ++i)
  {
    const double ratio = std::max(0.0, eigenvalues[i]) / lambda_max;
    if (ratio < 0.25 * relative_threshold)
      weights[i] = 0.0;
    else if (ratio < relative_threshold)
      weights[i] = std::sqrt(ratio / relative_threshold);
  }
  return weights;
}

struct LioNormalEquation
{
  Matrix6d information = Matrix6d::Zero();
  Eigen::Matrix<double, 6, 1> rhs = Eigen::Matrix<double, 6, 1>::Zero();
};

// Shadow-only pose-column projection. This is the same parameter-space form
// used by the visual observability gate: J_shadow = J * diag(P_r, P_t), so the
// normal equation remains symmetric and retains rotation/translation coupling.
inline LioNormalEquation applyLioDirectionalProjectors(
    const Matrix6d &pose_information,
    const Eigen::Matrix<double, 6, 1> &pose_rhs,
    const LioObservabilityMetrics &metrics,
    const Eigen::Vector3d &rotation_weights,
    const Eigen::Vector3d &translation_weights)
{
  LioNormalEquation result{pose_information, pose_rhs};
  if (!metrics.valid || !pose_information.allFinite() || !pose_rhs.allFinite() ||
      !rotation_weights.allFinite() || !translation_weights.allFinite())
    return result;

  const Eigen::Vector3d bounded_rotation =
      rotation_weights.cwiseMax(0.0).cwiseMin(1.0);
  const Eigen::Vector3d bounded_translation =
      translation_weights.cwiseMax(0.0).cwiseMin(1.0);
  if (bounded_rotation.isOnes(1e-15) && bounded_translation.isOnes(1e-15))
    return result;

  Matrix6d projector = Matrix6d::Zero();
  projector.block<3, 3>(0, 0) =
      metrics.rotation_eigenvectors * bounded_rotation.asDiagonal() *
      metrics.rotation_eigenvectors.transpose();
  projector.block<3, 3>(3, 3) =
      metrics.translation_eigenvectors * bounded_translation.asDiagonal() *
      metrics.translation_eigenvectors.transpose();
  result.information = projector.transpose() * pose_information * projector;
  result.information =
      0.5 * (result.information + result.information.transpose()).eval();
  result.rhs = projector.transpose() * pose_rhs;
  return result;
}

// EXPERIMENTAL: retained for offline research only. The stable runtime path
// does not call this information-matrix reconstruction.
inline LioNormalEquation applyLioConditionalTranslationWeights(
    const Matrix6d &pose_information,
    const Eigen::Matrix<double, 6, 1> &pose_rhs,
    const LioObservabilityMetrics &metrics,
    const Eigen::Vector3d &translation_weights,
    double rotation_regularization)
{
  LioNormalEquation result{pose_information, pose_rhs};
  if (!metrics.valid || !pose_information.allFinite() || !pose_rhs.allFinite() ||
      !translation_weights.allFinite())
    return result;

  const Matrix6d information = 0.5 * (pose_information + pose_information.transpose());
  const Eigen::Matrix3d h_rr = information.block<3, 3>(0, 0);
  const Eigen::Matrix3d h_rt = information.block<3, 3>(0, 3);
  const Eigen::Matrix3d h_tr = information.block<3, 3>(3, 0);
  const Eigen::Matrix3d h_tt = information.block<3, 3>(3, 3);
  const Eigen::Matrix3d regularized_rotation =
      h_rr + Eigen::Matrix3d::Identity() * std::max(rotation_regularization, 1e-12);
  const Eigen::LDLT<Eigen::Matrix3d> rotation_ldlt(regularized_rotation);
  if (rotation_ldlt.info() != Eigen::Success || !rotation_ldlt.vectorD().allFinite() ||
      rotation_ldlt.vectorD().minCoeff() <= 0.0)
    return result;

  const Eigen::Matrix3d rotation_to_translation = rotation_ldlt.solve(h_rt);
  if (!rotation_to_translation.allFinite()) return result;
  Eigen::Matrix3d conditional_information =
      h_tt - h_tr * rotation_to_translation;
  conditional_information =
      0.5 * (conditional_information + conditional_information.transpose());

  const Eigen::Vector3d weights = translation_weights.cwiseMax(0.0).cwiseMin(1.0);
  const Eigen::Matrix3d weight_projection =
      metrics.translation_eigenvectors * weights.asDiagonal() *
      metrics.translation_eigenvectors.transpose();
  const Eigen::Matrix3d sqrt_weight_projection =
      metrics.translation_eigenvectors * weights.cwiseSqrt().asDiagonal() *
      metrics.translation_eigenvectors.transpose();
  const Eigen::Matrix3d weighted_conditional_information =
      sqrt_weight_projection * conditional_information * sqrt_weight_projection;

  result.information.block<3, 3>(0, 0) = h_rr;
  result.information.block<3, 3>(0, 3) = h_rt;
  result.information.block<3, 3>(3, 0) = h_tr;
  result.information.block<3, 3>(3, 3) =
      h_tr * rotation_to_translation + weighted_conditional_information;
  result.information = 0.5 * (result.information + result.information.transpose()).eval();

  const Eigen::Vector3d rotation_rhs_solution = rotation_ldlt.solve(pose_rhs.head<3>());
  const Eigen::Vector3d conditional_rhs =
      pose_rhs.tail<3>() - h_tr * rotation_rhs_solution;
  result.rhs.tail<3>() =
      h_tr * rotation_rhs_solution + weight_projection * conditional_rhs;
  return result;
}

} // namespace fast_livo

#endif
