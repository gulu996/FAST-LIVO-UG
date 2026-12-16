#pragma once

#include <Eigen/Core>
#include <deque>
#include <map>
#include <utility>

namespace fast_livo_backend {

struct UwbAlignment {
  struct Observation {
    int id;
    Eigen::Vector3d tag, anchor;
    double distance;
  };
  std::deque<Observation> samples;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  double rmse_m = 0.0;
  double span_m = 0.0;
  double median_m = 0.0;
  double locked_at = -1.0;
  double last_attempt = -1.0;
  bool add(const Observation &obs, double stamp, int min_samples,
           double min_span_m, double max_median_m);
};

struct UwbResidualWindow {
  struct Sample {
    double stamp, residual;
    Eigen::Vector3d ray;
  };
  std::map<int, std::deque<Sample>> history;
  double noiseScale(int id, double stamp, double nominal_sigma,
                    double healthy_scale, double lag_seconds) const;
  void record(int id, double stamp, double residual, const Eigen::Vector3d &ray);
};

}  // namespace fast_livo_backend
