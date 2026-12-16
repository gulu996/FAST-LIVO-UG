#include "uwb_alignment.h"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace fast_livo_backend {
namespace {
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::Matrix4d;

double median(std::vector<double> &v) {
  auto middle = v.begin() + v.size() / 2;
  std::nth_element(v.begin(), middle, v.end());
  return *middle;
}

Eigen::Matrix3d yawRotation(double yaw) {
  return Eigen::AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
}
}  // namespace

bool UwbAlignment::add(const Observation &obs, double stamp, int min_samples,
                       double min_span_m, double max_median_m) {
  if (locked_at >= 0 || !obs.tag.allFinite() || !obs.anchor.allFinite() ||
      !std::isfinite(stamp) || !std::isfinite(obs.distance) || obs.distance <= 0)
    return false;
  // Repeated observations of the same geometry during a long stop should
  // not outvote motion. Retain independent viewpoints for each anchor.
  const auto last = std::find_if(samples.rbegin(), samples.rend(),
      [&](const Observation &s) { return s.id == obs.id; });
  if (last != samples.rend() && (last->tag - obs.tag).norm() < max_median_m)
    return false;
  // ponytail: bounded startup batch. For longer static starts, discard the
  // oldest ranges so new motion can still make the transform observable.
  samples.push_back(obs);
  if (samples.size() > 2048) samples.pop_front();
  if (samples.size() < static_cast<size_t>(min_samples) ||
      stamp - last_attempt < 1.0) return false;
  last_attempt = stamp;

  Vector3d low = samples.front().tag, high = low;
  Vector3d center = Vector3d::Zero(), mean_tag = Vector3d::Zero();
  std::map<int, Vector3d> anchors;
  for (const auto &s : samples) {
    low = low.cwiseMin(s.tag);
    high = high.cwiseMax(s.tag);
    center += s.anchor;
    mean_tag += s.tag;
    anchors.emplace(s.id, s.anchor);
  }
  if (anchors.size() < 3 || (high-low).head<2>().norm() < min_span_m) return false;
  center /= samples.size();
  mean_tag /= samples.size();
  // Coplanar anchors and a constant-height trajectory admit two mirror solutions.
  double z_span = 0.0, radius = 0.0;
  Eigen::Matrix2d scatter = Eigen::Matrix2d::Zero();
  for (const auto &a : anchors) {
    const Vector3d delta = a.second - center;
    radius = std::max(radius, delta.head<2>().norm());
    scatter += delta.head<2>() * delta.head<2>().transpose();
    z_span = std::max(z_span, std::abs(delta.z()));
  }
  if (scatter.determinant() <= 1e-4 * scatter.trace() * scatter.trace() ||
      (z_span < 1e-6 && high.z()-low.z() < max_median_m)) return false;

  // Centering avoids a yaw/translation conditioning penalty for surveyed
  // coordinates far from the origin. Huber IRLS uses an analytic range Jacobian.
  auto linearize = [&](const Vector4d &x, Matrix4d &h, Vector4d &g) {
    h.setZero();
    g.setZero();
    double loss = 0.0;
    const auto R = yawRotation(x[0]);
    for (const auto &s : samples) {
      const Vector3d a = R * (s.anchor - center);
      const Vector3d d = a + x.tail<3>() - s.tag;
      const double length = d.norm();
      const double r = length - s.distance;
      const double scale = std::max(max_median_m, std::abs(r));
      loss += std::abs(r) <= max_median_m ? 0.5*r*r : max_median_m*(std::abs(r) - 0.5*max_median_m);
      if (length < 1e-9) continue;
      Vector4d j;
      j << a.x()*d.y() - a.y()*d.x(), d;
      j /= length;
      const double weight = max_median_m / scale;
      h.noalias() += weight * j * j.transpose();
      g.noalias() += weight * r * j;
    }
    return loss;
  };

  double best_loss = std::numeric_limits<double>::infinity();
  Vector4d best = Vector4d::Zero();
  for (int i = 0; i < 12; ++i) {
    for (double dz : {-1.0, 1.0}) {
      Vector4d x;
      x << i * (std::acos(-1.0) / 6.0), mean_tag;
      x[3] += dz;
      Matrix4d h;
      Vector4d g;
      for (int n = 0; n < 30; ++n) {
        const double loss = linearize(x, h, g);
        if (loss < best_loss) {
          best_loss = loss;
          best = x;
        }
        h.diagonal().array() += 1e-3;
        const Vector4d step = h.ldlt().solve(g);
        if (!step.allFinite() || step.norm() < 1e-6) break;
        x -= step;
      }
    }
  }
  if (!std::isfinite(best_loss)) return false;
  const auto R = yawRotation(best[0]);
  const Vector3d t = best.tail<3>() - R * center;
  Matrix4d information = Matrix4d::Zero();
  std::map<int, std::vector<double>> errors;
  std::vector<double> all;
  double squared_error = 0.0;
  for (const auto &s : samples) {
    const Vector3d d = R*s.anchor + t - s.tag;
    const double error = std::abs(d.norm() - s.distance);
    squared_error += error * error;
    all.push_back(error);
    errors[s.id].push_back(error);
    if (error > 3 * max_median_m || d.norm() < 1e-9) continue;
    const Vector3d a = R * (s.anchor - center);
    Vector4d j;
    j << a.x()*d.y() - a.y()*d.x(), d;
    j /= d.norm();
    information.noalias() += j * j.transpose();
  }
  for (auto &entry : errors)
    if (entry.second.size() < 4 || median(entry.second) > max_median_m) return false;
  median_m = median(all);
  if (median_m > max_median_m || information.diagonal().minCoeff() < 1e-6)
    return false;
  // Measure yaw error in metres at the furthest anchor. Even the
  // least-constrained combination should be supported by one range-equivalent
  // of information. Normalizing each column independently hides weak yaw.
  Vector4d scale = Vector4d::Ones();
  scale[0] = 1.0 / radius;
  Eigen::SelfAdjointEigenSolver<Matrix4d> spectrum(
      scale.asDiagonal() * information * scale.asDiagonal());
  if (spectrum.info() != Eigen::Success || spectrum.eigenvalues()[0] < 1.0)
    return false;
  rotation = R;
  translation = t;
  locked_at = stamp;
  rmse_m = std::sqrt(squared_error / samples.size());
  span_m = (high-low).head<2>().norm();
  return true;
}

void UwbResidualWindow::record(int id, double stamp, double residual,
                               const Eigen::Vector3d &ray) {
  auto &window = history[id];
  window.push_back({stamp, residual, ray});
  if (window.size() > 16) window.pop_front();
}

double UwbResidualWindow::noiseScale(int id, double stamp, double nominal_sigma,
                                     double healthy_scale, double lag_seconds) const {
  // A clock offset or common range bias can move several links together.
  // Require persistent opposite signs on different anchors before attributing
  // their differential innovation to motion. One clean sample resets support.
  double positive = 0.0, negative = 0.0, own = 0.0;
  // Compare r = ray.dot(position_error) against an independent constant
  // bias on each link. One range-equivalent prior bounds weak directions.
  Eigen::Matrix3d information = Eigen::Matrix3d::Identity();
  Vector3d gradient = Vector3d::Zero();
  double energy = 0.0, bias_cost = 0.0;
  int supporting_links = 0;
  for (const auto &entry : history) {
    double low = std::numeric_limits<double>::infinity(), high = -low;
    int count = 0;
    double sum = 0.0, squares = 0.0;
    Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
    Vector3d g = Vector3d::Zero();
    for (const auto &sample : entry.second) {
      if (sample.stamp >= stamp || stamp - sample.stamp > 4.0) continue;
      low = std::min(low, sample.residual);
      high = std::max(high, sample.residual);
      sum += sample.residual;
      squares += sample.residual * sample.residual;
      h.noalias() += sample.ray * sample.ray.transpose();
      g += sample.ray * sample.residual;
      ++count;
    }
    if (count < 6) continue;
    information += h;
    gradient += g;
    energy += squares;
    bias_cost += squares - sum * sum / count;
    if (squares > nominal_sigma * nominal_sigma) ++supporting_links;
    positive = std::max(positive, low);
    negative = std::max(negative, -high);
    if (entry.first == id) own = std::max(low, -high);
  }
  // Require a significant shared displacement and at least a twofold
  // reduction over the bias model. Static offsets cannot pass this test.
  if (supporting_links >= 2) {
    const double explained = gradient.dot(information.ldlt().solve(gradient));
    if (explained > 9.0 * nominal_sigma * nominal_sigma &&
        energy - explained < 0.5 * bias_cost) return 1.0;
  }
  // During healthy tracking cap the information rate of a correlated
  // link at one conservative observation per lag. Relax only on sustained
  // multi-anchor drift. Never exceed nominal precision.
  double rate_scale = 1.0;
  const auto previous = history.find(id);
  if (previous != history.end() && !previous->second.empty()) {
    const double dt = stamp - previous->second.back().stamp;
    rate_scale = std::sqrt(std::max(1.0, lag_seconds / std::max(1e-3, dt)));
  }
  const double drift = std::clamp(std::min({own, positive, negative}) /
                                  nominal_sigma - 1.0, 0.0, 2.0);
  // From 1 to 2 sigma relax the healthy margin. From 2 to 3 sigma
  // progressively remove the rate penalty, bounded by the sensor model.
  if (drift > 1.0) return std::pow(rate_scale, 2.0 - drift);
  return rate_scale * (1.0 + (healthy_scale - 1.0) * (1.0 - drift));
}
}  // namespace fast_livo_backend
