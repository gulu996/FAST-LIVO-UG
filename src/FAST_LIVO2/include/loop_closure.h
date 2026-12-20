#pragma once

#include <Eigen/Geometry>
#include <sensor_msgs/PointCloud2.h>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fast_livo_backend {

struct LoopOptions {
  bool enable = false;
  double voxel_m = 0.35;
  int max_points = 2500;
  double min_time_separation_s = 30;
  double min_travel_distance_m = 30;
  double search_radius_m = 15;
  double min_similarity = 0.55;
  int submap_half_window = 5;
  double inlier_dist_m = 0.5;
  double max_fitness_score = 0.25;
  double min_inlier_ratio = 0.60;
  double min_normal_ratio = 0.04;
  int min_loop_interval_keyframes = 20;
  double max_correction_m = 4.0;
  double max_rotation_deg = 25;
  double loop_rot_sigma = 0.035;
  double loop_trans_sigma = 0.20;
  void validate() const;
};

struct LoopScan {
  uint64_t key;
  double time, travel;
  Eigen::Isometry3d world_from_key, key_from_scan;
  sensor_msgs::PointCloud2ConstPtr cloud;
  bool has_gnss_factors = false;
};

struct LoopEdge {
  uint64_t old_key, current_key;
  Eigen::Isometry3d old_from_current;
};

// The graph owns the consumer. No solver pointer or mutable state crosses threads.
class LoopClosure {
 public:
  LoopClosure(const LoopOptions &options, const std::string &csv_path);
  ~LoopClosure();
  bool submit(LoopScan scan);
  std::vector<LoopEdge> takeEdges();
  void stop();
 private:
  struct Worker;
  std::unique_ptr<Worker> worker_;
};
}  // namespace fast_livo_backend

