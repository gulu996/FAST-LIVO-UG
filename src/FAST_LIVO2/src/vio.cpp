/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "vio.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace
{
bool g_vio_pixel_snap_for_determinism_enabled = true;
bool g_vio_camera_point_snap_for_determinism_enabled = true;

bool finiteVisualState(const StatesGroup &value)
{
  return value.rot_end.allFinite() && value.pos_end.allFinite() &&
      value.vel_end.allFinite() && value.bias_a.allFinite() &&
      value.bias_g.allFinite() && value.gravity.allFinite() &&
      value.cov.allFinite() && std::isfinite(value.inv_expo_time) &&
      value.inv_expo_time > 0.0;
}

std::string formatLocalTime(const char *fmt)
{
  const std::time_t now = std::time(nullptr);
  std::tm tm_now;
  localtime_r(&now, &tm_now);
  char buf[64] = {0};
  std::strftime(buf, sizeof(buf), fmt, &tm_now);
  return std::string(buf);
}

std::string currentTimeForFilename()
{
  return formatLocalTime("%Y-%m-%d-%H%M%S");
}

std::string formatDouble6(double value)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6) << value;
  return oss.str();
}

std::string makeTableRow(const std::string &left, const std::string &right)
{
  std::ostringstream oss;
  oss << "| " << std::left << std::setw(29) << left
      << " | " << std::left << std::setw(27) << right << " |";
  return oss.str();
}

bool voxelLocationLess(const VOXEL_LOCATION &a, const VOXEL_LOCATION &b)
{
  if (a.x != b.x) return a.x < b.x;
  if (a.y != b.y) return a.y < b.y;
  return a.z < b.z;
}

bool pointLessLexicographic(const V3D &a, const V3D &b)
{
  constexpr double eps = 1e-9;
  if (std::fabs(a[0] - b[0]) > eps) return a[0] < b[0];
  if (std::fabs(a[1] - b[1]) > eps) return a[1] < b[1];
  return a[2] < b[2] - eps;
}

bool shouldReplaceGridPoint(double candidate_score, const V3D &candidate_point, double current_score, const V3D &current_point)
{
  constexpr double eps = 1e-6;
  if (candidate_score > current_score + eps) return true;
  if (std::fabs(candidate_score - current_score) <= eps) return pointLessLexicographic(candidate_point, current_point);
  return false;
}

V2D snapPixelForDeterminism(const V2D &px)
{
  if (!g_vio_pixel_snap_for_determinism_enabled) return px;

  constexpr double kPixelSnapScale = 1e2; // 0.01 px, below image measurement noise.
  V2D snapped = px;
  snapped[0] = snapDoubleForDeterminism(snapped[0], kPixelSnapScale);
  snapped[1] = snapDoubleForDeterminism(snapped[1], kPixelSnapScale);
  return snapped;
}

V3D snapCameraPointForDeterminism(const V3D &point)
{
  if (!g_vio_camera_point_snap_for_determinism_enabled) return point;

  constexpr double kPointSnapScale = 1e8;
  V3D snapped = point;
  snapped[0] = snapDoubleForDeterminism(snapped[0], kPointSnapScale);
  snapped[1] = snapDoubleForDeterminism(snapped[1], kPointSnapScale);
  snapped[2] = snapDoubleForDeterminism(snapped[2], kPointSnapScale);
  return snapped;
}

bool isPatchBilinearInsideImage(int u_ref_i, int v_ref_i, int scale, int cols, int rows, int patch_size, int patch_size_half)
{
  if (scale <= 0 || cols <= 0 || rows <= 0 || patch_size <= 0) return false;
  const int min_u = u_ref_i - patch_size_half * scale;
  const int min_v = v_ref_i - patch_size_half * scale;
  const int max_u = u_ref_i + (patch_size - patch_size_half) * scale;
  const int max_v = v_ref_i + (patch_size - patch_size_half) * scale;
  return min_u >= 0 && min_v >= 0 && max_u < cols && max_v < rows;
}

bool isPatchGradientInsideImage(int u_ref_i, int v_ref_i, int scale, int cols, int rows, int patch_size, int patch_size_half)
{
  if (scale <= 0 || cols <= 0 || rows <= 0 || patch_size <= 0) return false;
  const int min_u = u_ref_i - (patch_size_half + 1) * scale;
  const int min_v = v_ref_i - (patch_size_half + 1) * scale;
  const int max_u = u_ref_i + (patch_size - patch_size_half + 1) * scale;
  const int max_v = v_ref_i + (patch_size - patch_size_half + 1) * scale;
  return min_u >= 0 && min_v >= 0 && max_u < cols && max_v < rows;
}

bool isPatchPhotometricallyUsable(const float *patch, int patch_size, int saturation_threshold,
                                  double max_saturated_fraction, double min_intensity_std,
                                  const char **reject_reason = nullptr)
{
  auto reject = [&](const char *reason)
  {
    if (reject_reason != nullptr) *reject_reason = reason;
    return false;
  };
  if (patch == nullptr || patch_size <= 0) return reject("invalid_input");

  double sum = 0.0;
  double sum_sq = 0.0;
  int saturated = 0;
  for (int i = 0; i < patch_size; ++i)
  {
    const double value = patch[i];
    if (!std::isfinite(value)) return reject("non_finite");
    sum += value;
    sum_sq += value * value;
    if (value >= saturation_threshold) ++saturated;
  }

  const double count = static_cast<double>(patch_size);
  const double saturated_fraction = static_cast<double>(saturated) / count;
  const double mean = sum / count;
  const double variance = std::max(0.0, sum_sq / count - mean * mean);
  const double stddev = std::sqrt(variance);

  if (saturated_fraction > max_saturated_fraction) return reject("saturation");
  if (stddev < min_intensity_std) return reject("low_contrast");
  if (reject_reason != nullptr) *reject_reason = "none";
  return true;
}

VisualScalarDistribution summarizeVisualScalars(std::vector<double> values)
{
  VisualScalarDistribution result;
  result.count = static_cast<int>(values.size());
  if (values.empty()) return result;

  std::sort(values.begin(), values.end());
  const double sum = std::accumulate(values.begin(), values.end(), 0.0);
  result.mean = sum / values.size();
  auto percentile = [&](double q)
  {
    const double index = q * (values.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(index));
    const size_t hi = static_cast<size_t>(std::ceil(index));
    const double fraction = index - lo;
    return values[lo] * (1.0 - fraction) + values[hi] * fraction;
  };
  result.p10 = percentile(0.10);
  result.median = percentile(0.50);
  result.p90 = percentile(0.90);
  result.p95 = percentile(0.95);
  result.max = values.back();
  return result;
}
}

VIOManager::VIOManager()
{
  // downSizeFilter.setLeafSize(0.2, 0.2, 0.2);
  G.setZero();
  H_T_H.setZero();
}

VIOManager::~VIOManager()
{
  shutdownPersistentLandmarkBackend();
  if (landmark_diagnostics_file_.is_open())
    landmark_diagnostics_file_.close();
  if (legacy_association_file_.is_open())
    legacy_association_file_.close();
  if (timing_log_file.is_open()) timing_log_file.close();
  if (visual_patch_quality_file.is_open()) visual_patch_quality_file.close();
  if (visual_funnel_file.is_open()) visual_funnel_file.close();
  if (visual_map_supply_file.is_open()) visual_map_supply_file.close();
  if (visual_adaptive_covariance_shadow_file.is_open())
    visual_adaptive_covariance_shadow_file.close();
  if (visual_adaptive_covariance_relaxed_file.is_open())
    visual_adaptive_covariance_relaxed_file.close();
  delete visual_submap;
  for (auto& pair : warp_map) delete pair.second;
  warp_map.clear();
  for (auto& pair : feat_map) delete pair.second;
  feat_map.clear();
}

void VIOManager::shutdownPersistentLandmarkBackend()
{
  if (!persistent_landmark_backend_ || landmark_backend_final_summary_written_)
    return;
  persistent_landmark_backend_->shutdown();
  const auto t = persistent_landmark_backend_->telemetry();
  std::ostringstream summary;
  summary << "LANDMARK_BACKEND_FINAL"
          << " worker_started=" << t.worker_started
          << " worker_start_count=" << t.worker_start_count
          << " shutdown_requested=" << t.shutdown_requested
          << " drain_started=" << t.drain_started
          << " drain_completed=" << t.drain_completed
          << " worker_stopped=" << t.worker_stopped
          << " worker_stop_count=" << t.worker_stop_count
          << " join_completed=" << t.join_completed
          << " queue_capacity=" << t.queue_capacity
          << " queue_current_size=" << t.queue_current_size
          << " queue_peak_size=" << t.queue_peak_size
          << " queue_size_at_shutdown=" << t.queue_size_at_shutdown
          << " submitted=" << t.counters.submitted
          << " accepted=" << t.counters.accepted
          << " processed=" << t.counters.processed
          << " duplicate=" << t.counters.duplicate
          << " overflow=" << t.counters.overflow
          << " out_of_order=" << t.counters.out_of_order
          << " invalid=" << t.counters.invalid
          << " rejected=" << t.rejected;
  summary << persistent_landmark_backend_->graphSummary();
  const std::string line = summary.str();
  std::cerr << line << std::endl;
  if (!timing_log_dir.empty())
  {
    std::string path = timing_log_dir;
    if (path.back() != '/') path += '/';
    std::ofstream out(path + "landmark_backend_final.txt", std::ios::out);
    if (out) { out << line << '\n'; out.flush(); }
    else std::cerr << "LANDMARK_BACKEND_FINAL_FILE_ERROR path=" << path << std::endl;
    std::ofstream diagnostics(path + "landmark_reobservation_diagnostics.csv");
    persistent_landmark_backend_->writeReobservationDiagnosticsCsv(diagnostics);
    diagnostics.flush();
    if (!diagnostics)
      std::cerr << "LANDMARK_REOBSERVATION_CSV_FILE_ERROR path=" << path << std::endl;
    try { persistent_landmark_backend_->writeCounterfactualSnapshots(path); }
    catch (const std::exception &e)
    { std::cerr << "LANDMARK_COUNTERFACTUAL_SNAPSHOT_FILE_ERROR " << e.what() << std::endl; }
  }
  landmark_backend_final_summary_written_ = true;
}

void VIOManager::clearVisualMap()
{
  for (auto &pair : warp_map) delete pair.second;
  warp_map.clear();
  for (auto &pair : feat_map) delete pair.second;
  feat_map.clear();
  sub_feat_map.clear();
  protected_visual_points_.clear();
  retrieve_voxel_points.clear();
  append_voxel_points.clear();
  if (visual_submap != nullptr) visual_submap->reset();
  has_last_visual_guard_pos = false;
  last_visual_guard_time = -1.0;
  has_ref_patch_cache = false;
}

void VIOManager::setImuToLidarExtrinsic(const V3D &transl, const M3D &rot)
{
  Pli = -rot.transpose() * transl;
  Rli = rot.transpose();
}

void VIOManager::setLidarToCameraExtrinsic(vector<double> &R, vector<double> &P)
{
  Rcl << MAT_FROM_ARRAY(R);
  Pcl << VEC_FROM_ARRAY(P);
}

void VIOManager::initializeVIO(ros::NodeHandle &nh)
{
  g_vio_pixel_snap_for_determinism_enabled = deterministic_pixel_snap_en;
  g_vio_camera_point_snap_for_determinism_enabled = deterministic_camera_point_snap_en;

  visual_submap = new SubSparseMap;

  // Initialize camera matrix
  fx = cam->fx();
  fy = cam->fy();
  cx = cam->cx();
  cy = cam->cy();
  cameraMatrix_ = (cv::Mat_<float>(3, 3) << fx, 0, cx,
                                            0, fy, cy,
                                            0,  0,  1);
  printf("intrinsic: %.6lf, %.6lf, %.6lf, %.6lf\n", fx, fy, cx, cy);

  // Initialize distortion coefficients
  pinhole_cam = dynamic_cast<vk::PinholeCamera*>(cam);
  d0 = pinhole_cam->d0();
  d1 = pinhole_cam->d1();
  d2 = pinhole_cam->d2();
  d3 = pinhole_cam->d3();
  distCoeffs_ = (cv::Mat_<float>(1, 5) << d0, d1, d2, d3, 0);
  printf("distCoeffs: %.6lf, %.6lf, %.6lf, %.6lf\n", d0, d1, d2, d3);

  parameters_ = cv::aruco::DetectorParameters::create();

  if (!nh.hasParam("/aruco_landmarks") || !aruco_landmarks_en) 
  {
    if (!nh.hasParam("/aruco_landmarks")) ROS_WARN("[Aruco] No aruco_landmarks parameter found");
    if (!aruco_landmarks_en) ROS_INFO("[Aruco] Not Enable");
  }
  else
  {
    std::string fusion_mode_name = "observe_only";
    nh.param<std::string>("/aruco_landmarks/fusion_mode", fusion_mode_name,
                          fusion_mode_name);
    if (!landmark::parseFusionMode(fusion_mode_name, &landmark_fusion_mode_))
      throw std::runtime_error(
          "[Aruco] fusion_mode must be observe_only, legacy_esikf or global_backend");
    landmark_observation_router_.setMode(landmark_fusion_mode_);
    if (landmark_fusion_mode_ == landmark::FusionMode::GlobalBackend)
    {
      landmark::PersistentBackendConfig backend_config;
      nh.param<bool>("/aruco_landmarks/global_backend/counterfactual_snapshot_enable",
                     backend_config.counterfactual_snapshot_enable, false);
      int queue_capacity = 128;
      nh.param<int>("/aruco_landmarks/global_backend/queue_capacity",
                    queue_capacity, queue_capacity);
      nh.param<double>("/aruco_landmarks/global_backend/keypose_translation_m",
                       backend_config.keypose_policy.translation_threshold_m,
                       backend_config.keypose_policy.translation_threshold_m);
      nh.param<double>("/aruco_landmarks/global_backend/keypose_rotation_deg",
                       backend_config.keypose_policy.rotation_threshold_deg,
                       backend_config.keypose_policy.rotation_threshold_deg);
      nh.param<double>("/aruco_landmarks/global_backend/keypose_max_interval_s",
                       backend_config.keypose_policy.maximum_interval_s,
                       backend_config.keypose_policy.maximum_interval_s);
      nh.param<double>("/aruco_landmarks/global_backend/coalesce_time_s",
                       backend_config.keypose_policy.coalesce_time_s,
                       backend_config.keypose_policy.coalesce_time_s);
      nh.param<double>("/aruco_landmarks/global_backend/coalesce_translation_m",
                       backend_config.keypose_policy.coalesce_translation_m,
                       backend_config.keypose_policy.coalesce_translation_m);
      nh.param<double>("/aruco_landmarks/global_backend/coalesce_rotation_deg",
                       backend_config.keypose_policy.coalesce_rotation_deg,
                       backend_config.keypose_policy.coalesce_rotation_deg);
      nh.param<double>("/aruco_landmarks/global_backend/episode_gap_s",
                       backend_config.keypose_policy.episode_gap_s,
                       backend_config.keypose_policy.episode_gap_s);
      auto &motion = backend_config.motion_uncertainty;
      nh.param<double>("/aruco_landmarks/global_backend/motion_rotation_floor_rad",
                       motion.rotation_floor_rad, motion.rotation_floor_rad);
      nh.param<double>("/aruco_landmarks/global_backend/motion_rotation_per_second_rad",
                       motion.rotation_per_second_rad, motion.rotation_per_second_rad);
      nh.param<double>("/aruco_landmarks/global_backend/motion_rotation_per_meter_rad",
                       motion.rotation_per_meter_rad, motion.rotation_per_meter_rad);
      nh.param<double>("/aruco_landmarks/global_backend/motion_rotation_ceiling_rad",
                       motion.rotation_ceiling_rad, motion.rotation_ceiling_rad);
      nh.param<double>("/aruco_landmarks/global_backend/motion_translation_floor_m",
                       motion.translation_floor_m, motion.translation_floor_m);
      nh.param<double>("/aruco_landmarks/global_backend/motion_translation_per_second_m",
                       motion.translation_per_second_m, motion.translation_per_second_m);
      nh.param<double>("/aruco_landmarks/global_backend/motion_translation_per_meter_m",
                       motion.translation_per_meter_m, motion.translation_per_meter_m);
      nh.param<double>("/aruco_landmarks/global_backend/motion_translation_per_radian_m",
                       motion.translation_per_radian_m, motion.translation_per_radian_m);
      nh.param<double>("/aruco_landmarks/global_backend/motion_translation_ceiling_m",
                       motion.translation_ceiling_m, motion.translation_ceiling_m);
      nh.param<double>("/aruco_landmarks/global_backend/motion_weak_geometry_multiplier",
                       motion.weak_geometry_multiplier, motion.weak_geometry_multiplier);
      if (queue_capacity <= 0)
        throw std::runtime_error("[Aruco] global backend queue_capacity must be positive");
      backend_config.queue_capacity = static_cast<std::size_t>(queue_capacity);
      persistent_landmark_backend_.reset(
          new landmark::PersistentLandmarkBackend(backend_config));
      ROS_INFO("[Aruco] global_backend=PERSISTENT_INFRASTRUCTURE_ONLY correction_output=0 queue_capacity=%d",
               queue_capacity);
    }

    std::string dictionary_name;
    if (!nh.getParam("/aruco_landmarks/dictionary", dictionary_name))
      throw std::runtime_error("[Aruco] enabled configuration requires dictionary");
    int dictionary_id = -1;
    if (!landmark::arucoDictionaryIdFromName(dictionary_name, &dictionary_id))
      throw std::runtime_error("[Aruco] unsupported dictionary: " + dictionary_name);
    dictionary_ = cv::aruco::getPredefinedDictionary(dictionary_id);

    bool corner_refinement = true;
    int corner_refinement_win_size = 5;
    int corner_refinement_max_iterations = 30;
    double corner_refinement_min_accuracy = 0.1;
    nh.param<bool>("/aruco_landmarks/corner_refinement", corner_refinement, true);
    nh.param<int>("/aruco_landmarks/corner_refinement_win_size", corner_refinement_win_size, 5);
    nh.param<int>("/aruco_landmarks/corner_refinement_max_iterations", corner_refinement_max_iterations, 30);
    nh.param<double>("/aruco_landmarks/corner_refinement_min_accuracy", corner_refinement_min_accuracy, 0.1);
    parameters_->cornerRefinementMethod = corner_refinement ?
        cv::aruco::CORNER_REFINE_SUBPIX : cv::aruco::CORNER_REFINE_NONE;
    parameters_->cornerRefinementWinSize = std::max(1, corner_refinement_win_size);
    parameters_->cornerRefinementMaxIterations = std::max(1, corner_refinement_max_iterations);
    parameters_->cornerRefinementMinAccuracy =
        std::max(1e-9, corner_refinement_min_accuracy);

    nh.param<double>("/aruco_landmarks/min_depth_m", aruco_min_marker_depth, 0.1);
    nh.param<double>("/aruco_landmarks/max_distance_m", aruco_max_marker_depth, 10.0);
    nh.param<double>("/aruco_landmarks/max_reprojection_rmse_px", aruco_max_reprojection_rmse_px, 8.0);
    nh.param<int>("/aruco_landmarks/process_stride", aruco_process_stride, 4);
    nh.param<double>("/aruco_landmarks/max_position_residual_m", aruco_max_position_residual, 0.6);
    nh.param<double>("/aruco_landmarks/max_orientation_residual_deg", aruco_max_orientation_residual_deg, 25.0);
    nh.param<bool>("/aruco_landmarks/use_orientation_update", aruco_use_orientation_update, false);
    nh.param<double>("/aruco_landmarks/normal_gate_deg", aruco_normal_gate_deg, 35.0);
    nh.param<double>("/aruco_landmarks/update_max_rot_step_deg", aruco_update_max_rot_step_deg, 1.0);
    nh.param<double>("/aruco_landmarks/update_max_trans_step_m", aruco_update_max_trans_step_m, 0.08);
    nh.param<bool>("/aruco_landmarks/partial_fusion_enable", aruco_partial_fusion_en, false);
    nh.param<int>("/aruco_landmarks/partial_min_markers", aruco_partial_min_markers, 3);
    nh.param<int>("/aruco_landmarks/initialization_min_markers", aruco_initialization_min_markers, 4);
    nh.param<double>("/aruco_landmarks/max_view_angle_deg", aruco_max_view_angle_deg, 70.0);
    nh.param<double>("/aruco_landmarks/min_visible_hull_area_px2", aruco_min_visible_hull_area_px2, 100.0);
    nh.param<double>("/aruco_landmarks/nis_confidence", aruco_nis_confidence, 0.99);
    nh.param<double>("/aruco_landmarks/nis_max_condition", aruco_nis_max_condition, 1e10);
    nh.param<double>("/aruco_landmarks/initialized_rotation_variance_rad2", aruco_initialized_rotation_variance_rad2, 0.01);
    nh.param<double>("/aruco_landmarks/initialized_translation_variance_m2", aruco_initialized_translation_variance_m2, 0.04);
    nh.param<bool>("/aruco_landmarks/diagnostics_csv_enable", aruco_diagnostics_csv_en, false);
    nh.param<std::string>("/aruco_landmarks/diagnostics_csv_path", aruco_diagnostics_csv_path, "landmark_diagnostics.csv");
    nh.param<int>("/aruco_landmarks/diagnostics_flush_rows", aruco_diagnostics_flush_rows, 20);
    aruco_process_stride = std::max(1, aruco_process_stride);
    if (!std::isfinite(aruco_min_marker_depth) || aruco_min_marker_depth <= 0.0 ||
        !std::isfinite(aruco_max_marker_depth) ||
        aruco_max_marker_depth <= aruco_min_marker_depth ||
        !std::isfinite(aruco_max_reprojection_rmse_px) ||
        aruco_max_reprojection_rmse_px <= 0.0)
      throw std::runtime_error("[Aruco] invalid pose validation thresholds");
    aruco_partial_min_markers = std::clamp(aruco_partial_min_markers, 1, 4);
    aruco_initialization_min_markers =
        std::clamp(aruco_initialization_min_markers, 1, 4);
    aruco_diagnostics_flush_rows = std::max(1, aruco_diagnostics_flush_rows);
    if (!std::isfinite(aruco_max_view_angle_deg) ||
        aruco_max_view_angle_deg <= 0.0 || aruco_max_view_angle_deg >= 90.0 ||
        !std::isfinite(aruco_min_visible_hull_area_px2) ||
        aruco_min_visible_hull_area_px2 < 0.0 ||
        !std::isfinite(aruco_nis_max_condition) ||
        aruco_nis_max_condition <= 1.0 ||
        !std::isfinite(aruco_initialized_rotation_variance_rad2) ||
        aruco_initialized_rotation_variance_rad2 <= 0.0 ||
        !std::isfinite(aruco_initialized_translation_variance_m2) ||
        aruco_initialized_translation_variance_m2 <= 0.0 ||
        !std::isfinite(landmark::chiSquareThreshold(3, aruco_nis_confidence)) ||
        !std::isfinite(landmark::chiSquareThreshold(6, aruco_nis_confidence)))
      throw std::runtime_error(
          "[Aruco] invalid L2 quality/NIS configuration; confidence must be 0.95, 0.99 or 0.999");

    landmark::PoseValidationOptions validation_options;
    validation_options.min_depth_m = aruco_min_marker_depth;
    validation_options.max_distance_m = aruco_max_marker_depth;
    validation_options.max_reprojection_rmse_px = aruco_max_reprojection_rmse_px;
    landmark_frontend_.setPoseValidationOptions(validation_options);

    landmark::UncertaintyOptions uncertainty_options;
    nh.param<double>("/aruco_landmarks/covariance/corner_sigma_px", uncertainty_options.corner_sigma_px, 0.5);
    nh.param<double>("/aruco_landmarks/covariance/rotation_difference_rad", uncertainty_options.rotation_difference_rad, 1e-5);
    nh.param<double>("/aruco_landmarks/covariance/translation_difference_m", uncertainty_options.translation_difference_m, 1e-4);
    nh.param<double>("/aruco_landmarks/covariance/min_rotation_variance_rad2", uncertainty_options.min_rotation_variance_rad2, 1e-8);
    nh.param<double>("/aruco_landmarks/covariance/max_rotation_variance_rad2", uncertainty_options.max_rotation_variance_rad2, 0.25);
    nh.param<double>("/aruco_landmarks/covariance/min_translation_variance_m2", uncertainty_options.min_translation_variance_m2, 1e-8);
    nh.param<double>("/aruco_landmarks/covariance/max_translation_variance_m2", uncertainty_options.max_translation_variance_m2, 4.0);
    nh.param<double>("/aruco_landmarks/covariance/max_information_condition", uncertainty_options.max_information_condition, 1e12);
    nh.param<double>("/aruco_landmarks/covariance/fallback_rotation_sigma_rad", uncertainty_options.fallback_rotation_sigma_rad, 0.03);
    nh.param<double>("/aruco_landmarks/covariance/fallback_translation_sigma_m", uncertainty_options.fallback_translation_sigma_m, 0.03);
    if (!std::isfinite(uncertainty_options.corner_sigma_px) ||
        uncertainty_options.corner_sigma_px <= 0.0 ||
        uncertainty_options.rotation_difference_rad <= 0.0 ||
        uncertainty_options.translation_difference_m <= 0.0 ||
        uncertainty_options.min_rotation_variance_rad2 <= 0.0 ||
        uncertainty_options.max_rotation_variance_rad2 <
            uncertainty_options.min_rotation_variance_rad2 ||
        uncertainty_options.min_translation_variance_m2 <= 0.0 ||
        uncertainty_options.max_translation_variance_m2 <
            uncertainty_options.min_translation_variance_m2 ||
        uncertainty_options.max_information_condition <= 1.0 ||
        uncertainty_options.fallback_rotation_sigma_rad <= 0.0 ||
        uncertainty_options.fallback_translation_sigma_m <= 0.0)
      throw std::runtime_error("[Aruco] invalid covariance configuration");
    landmark_frontend_.setUncertaintyOptions(uncertainty_options);

    board_world_positions_.clear();
    board_world_orientations_.clear();
    board_world_flag_.clear();
    board_world_covariances_.clear();

    auto xmlNumber = [](const XmlRpc::XmlRpcValue &value) -> double {
      if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
        return static_cast<int>(value);
      if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
        return static_cast<double>(value);
      throw std::runtime_error("expected numeric XML-RPC value");
    };
    auto xmlVector3 = [&](const XmlRpc::XmlRpcValue &value,
                          const std::string &field) -> Eigen::Vector3d {
      if (value.getType() != XmlRpc::XmlRpcValue::TypeArray || value.size() != 3)
        throw std::runtime_error("[Aruco] " + field + " must contain three numbers");
      return Eigen::Vector3d(xmlNumber(value[0]), xmlNumber(value[1]),
                             xmlNumber(value[2]));
    };

    std::string identity_mode;
    nh.param<std::string>("/aruco_landmarks/board_identity_mode", identity_mode,
                          "unique_child_ids");
    if (identity_mode != "unique_child_ids" &&
        identity_mode != "legacy_same_id_board")
      throw std::runtime_error("[Aruco] invalid board_identity_mode");
    legacy_same_id_mode_ = identity_mode == "legacy_same_id_board";
    if (legacy_same_id_mode_ &&
        landmark_fusion_mode_ != landmark::FusionMode::GlobalBackend)
      throw std::runtime_error(
          "[Aruco] legacy same-ID replay requires shadow global_backend");
    std::vector<landmark::LandmarkDefinition> definitions;
    std::size_t configured_landmarks = 0;
    if (!legacy_same_id_mode_)
    {
    XmlRpc::XmlRpcValue landmarks;
    if (!nh.getParam("/aruco_landmarks/landmarks", landmarks) ||
        landmarks.getType() != XmlRpc::XmlRpcValue::TypeArray)
      throw std::runtime_error("[Aruco] unique-ID mode requires landmarks");
    definitions.reserve(landmarks.size());
    for (int i = 0; i < landmarks.size(); ++i)
    {
      XmlRpc::XmlRpcValue entry = landmarks[i];
      if (!entry.hasMember("landmark_id") || !entry.hasMember("markers"))
        throw std::runtime_error("[Aruco] each landmark requires landmark_id and markers");
      landmark::LandmarkDefinition definition;
      definition.landmark_id = static_cast<int>(entry["landmark_id"]);
      XmlRpc::XmlRpcValue markers = entry["markers"];
      if (markers.getType() != XmlRpc::XmlRpcValue::TypeArray)
        throw std::runtime_error("[Aruco] landmark markers must be a list");

      for (int marker_index = 0; marker_index < markers.size(); ++marker_index)
      {
        XmlRpc::XmlRpcValue marker = markers[marker_index];
        if (!marker.hasMember("marker_id") || !marker.hasMember("size_m") ||
            !marker.hasMember("T_landmark_marker"))
          throw std::runtime_error(
              "[Aruco] each marker requires marker_id, size_m and T_landmark_marker");
        landmark::MarkerGeometry geometry;
        geometry.marker_id = static_cast<int>(marker["marker_id"]);
        geometry.size_m = xmlNumber(marker["size_m"]);
        XmlRpc::XmlRpcValue transform = marker["T_landmark_marker"];
        if (!transform.hasMember("translation") ||
            !transform.hasMember("rotation_rpy_deg"))
          throw std::runtime_error(
              "[Aruco] T_landmark_marker requires translation and rotation_rpy_deg");
        const Eigen::Vector3d translation =
            xmlVector3(transform["translation"], "translation");
        const Eigen::Vector3d rpy_deg =
            xmlVector3(transform["rotation_rpy_deg"], "rotation_rpy_deg");
        const Eigen::Vector3d rpy = rpy_deg * M_PI / 180.0;
        geometry.T_landmark_marker = Eigen::Isometry3d::Identity();
        geometry.T_landmark_marker.linear() =
            (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
        geometry.T_landmark_marker.translation() = translation;
        definition.markers.push_back(geometry);
      }
      definitions.push_back(definition);

      bool initialized = false;
      if (entry.hasMember("initialized"))
        initialized = static_cast<bool>(entry["initialized"]);
      board_world_flag_[definition.landmark_id] = initialized;
      board_world_positions_[definition.landmark_id] = Eigen::Vector3d::Zero();
      board_world_orientations_[definition.landmark_id] = Eigen::Matrix3d::Identity();
      board_world_covariances_[definition.landmark_id] =
          landmark::Matrix6d::Constant(
              std::numeric_limits<double>::quiet_NaN());
      if (initialized)
      {
        if (!entry.hasMember("world_position") ||
            !entry.hasMember("world_rotation_rpy_deg"))
          throw std::runtime_error(
              "[Aruco] initialized landmark requires world position and rotation");
        board_world_positions_[definition.landmark_id] =
            xmlVector3(entry["world_position"], "world_position");
        const Eigen::Vector3d world_rpy =
            xmlVector3(entry["world_rotation_rpy_deg"],
                       "world_rotation_rpy_deg") * M_PI / 180.0;
        board_world_orientations_[definition.landmark_id] =
            (Eigen::AngleAxisd(world_rpy.z(), Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(world_rpy.y(), Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(world_rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
        board_world_covariances_[definition.landmark_id].setZero();
        board_world_covariances_[definition.landmark_id].diagonal().head<3>()
            .setConstant(aruco_initialized_rotation_variance_rad2);
        board_world_covariances_[definition.landmark_id].diagonal().tail<3>()
            .setConstant(aruco_initialized_translation_variance_m2);
      }
    }
    std::string config_error;
    if (!landmark_frontend_.configure(definitions, &config_error))
      throw std::runtime_error("[Aruco] invalid landmark geometry: " + config_error);
    configured_landmarks = definitions.size();
    }
    else
    {
      XmlRpc::XmlRpcValue ids;
      if (!nh.getParam("/aruco_landmarks/legacy_board_ids", ids) ||
          ids.getType() != XmlRpc::XmlRpcValue::TypeArray)
        throw std::runtime_error("[Aruco] legacy replay requires board ID list");
      std::vector<int> board_ids;
      for (int i = 0; i < ids.size(); ++i)
      {
        if (ids[i].getType() != XmlRpc::XmlRpcValue::TypeInt)
          throw std::runtime_error("[Aruco] legacy board IDs must be integers");
        board_ids.push_back(static_cast<int>(ids[i]));
      }
      landmark::LegacyBoardGeometry geometry;
      nh.param<double>("/aruco_landmarks/legacy_geometry/marker_size_m",
                       geometry.marker_size_m, 0.0);
      nh.param<double>("/aruco_landmarks/legacy_geometry/half_center_x_m",
                       geometry.half_center_x_m, 0.0);
      nh.param<double>("/aruco_landmarks/legacy_geometry/half_center_y_m",
                       geometry.half_center_y_m, 0.0);
      std::string config_error;
      if (!legacy_board_adapter_.configure(
              board_ids, geometry, validation_options, uncertainty_options,
              &config_error))
        throw std::runtime_error("[Aruco] invalid legacy replay geometry: " +
                                 config_error);
      configured_landmarks = board_ids.size();
      std::string path = timing_log_dir;
      if (path.empty())
        throw std::runtime_error("[Aruco] legacy replay requires output directory");
      if (!path.empty() && path.back() != '/') path += '/';
      legacy_association_file_.open(path + "legacy_association.csv",
                                    std::ios::out | std::ios::trunc);
      if (!legacy_association_file_)
        throw std::runtime_error("[Aruco] cannot open legacy association CSV");
      legacy_association_file_
          << "timestamp,landmark_id,detected_markers,assignment_count,"
             "feasible_assignments,selected_slots,best_rmse_px,"
             "second_assignment_rmse_px,assignment_gap_px,assignment_ratio,"
             "pnp_feasible,factor_admitted,reason\n";
      ROS_WARN("[Aruco] isolated legacy_same_id_board replay IDs=%zu; formal unique-ID mode remains default",
               configured_landmarks);
    }
    ROS_INFO("[Aruco] L1 frontend: dictionary=%s landmarks=%zu corner_refinement=%s win=%d iterations=%d accuracy=%.3g",
             dictionary_name.c_str(), configured_landmarks,
             corner_refinement ? "SUBPIX" : "NONE",
             parameters_->cornerRefinementWinSize,
             parameters_->cornerRefinementMaxIterations,
             parameters_->cornerRefinementMinAccuracy);
    ROS_INFO("[Aruco] L2 policy: init_min=%d partial=%d partial_min=%d NIS_confidence=%.3f orientation=%d",
             aruco_initialization_min_markers,
             static_cast<int>(aruco_partial_fusion_en),
             aruco_partial_min_markers, aruco_nis_confidence,
             static_cast<int>(aruco_use_orientation_update));
    ROS_INFO("[Aruco] L2.5 fusion_mode=%s primary_consumer=exclusive",
             landmark::fusionModeName(landmark_fusion_mode_));
    if (aruco_diagnostics_csv_en)
    {
      if (legacy_same_id_mode_ && !aruco_diagnostics_csv_path.empty() &&
          aruco_diagnostics_csv_path.front() != '/')
      {
        aruco_diagnostics_csv_path = timing_log_dir + aruco_diagnostics_csv_path;
      }
      landmark_diagnostics_file_.open(
          aruco_diagnostics_csv_path, std::ios::out | std::ios::trunc);
      if (!landmark_diagnostics_file_)
        throw std::runtime_error(
            "[Aruco] cannot open diagnostics CSV: " +
            aruco_diagnostics_csv_path);
      landmark_diagnostics_file_
          << "timestamp,landmark_id,visible_marker_ids,marker_count,corner_count,"
             "tx_m,ty_m,tz_m,qw,qx,qy,qz,normal_x,normal_y,normal_z,"
             "distance_m,view_angle_deg,visible_corner_hull_area_px2,rmse_px,"
             "pnp_method,candidate_count,selected_candidate,best_rmse_px,"
             "second_rmse_px,rmse_gap_px,rmse_ratio,positive_depth,front_facing,"
             "pose_valid,covariance_valid,covariance_method,cov_rot_trace_rad2,"
             "cov_trans_trace_m2,stage,reason,nis,dof\n";
    }
  }

  width = cam->width();
  height = cam->height();
  image_resize_factor = cam->scale();

  nh.param<bool>("debug/vio_console_timing_print_en", console_timing_print_en, true);
  nh.param<int>("debug/vio_console_timing_print_stride", console_timing_print_stride, 1);
  console_timing_print_stride = std::max(1, console_timing_print_stride);

  printf("width: %d, height: %d, scale: %f\n", width, height, image_resize_factor);
  Rci = Rcl * Rli;
  Pci = Rcl * Pli + Pcl;

  V3D Pic;
  M3D tmp;
  Jdphi_dR = Rci;
  Pic = -Rci.transpose() * Pci;
  tmp << SKEW_SYM_MATRX(Pic);
  Jdp_dR = -Rci * tmp;

  if (grid_size > 10)
  {
    grid_n_width = ceil(static_cast<double>(width / grid_size));
    grid_n_height = ceil(static_cast<double>(height / grid_size));
  }
  else
  {
    grid_size = static_cast<int>(height / grid_n_height);
    grid_n_height = ceil(static_cast<double>(height / grid_size));
    grid_n_width = ceil(static_cast<double>(width / grid_size));
  }
  length = grid_n_width * grid_n_height;

  if(raycast_en)
  {
    // cv::Mat img_test = cv::Mat::zeros(height, width, CV_8UC1);
    // uchar* it = (uchar*)img_test.data;

    border_flag.resize(length, 0);

    std::vector<std::vector<V3D>>().swap(rays_with_sample_points);
    rays_with_sample_points.reserve(length);
    printf("grid_size: %d, grid_n_height: %d, grid_n_width: %d, length: %d\n", grid_size, grid_n_height, grid_n_width, length);

    float d_min = 0.1;
    float d_max = 3.0;
    float step = 0.2;
    for (int grid_row = 1; grid_row <= grid_n_height; grid_row++)
    {
      for (int grid_col = 1; grid_col <= grid_n_width; grid_col++)
      {
        std::vector<V3D> SamplePointsEachGrid;
        int index = (grid_row - 1) * grid_n_width + grid_col - 1;

        if (grid_row == 1 || grid_col == 1 || grid_row == grid_n_height || grid_col == grid_n_width) border_flag[index] = 1;

        int u = grid_size / 2 + (grid_col - 1) * grid_size;
        int v = grid_size / 2 + (grid_row - 1) * grid_size;
        // it[ u + v * width ] = 255;
        for (float d_temp = d_min; d_temp <= d_max; d_temp += step)
        {
          V3D xyz;
          xyz = cam->cam2world(u, v);
          xyz *= d_temp / xyz[2];
          // xyz[0] = (u - cx) / fx * d_temp;
          // xyz[1] = (v - cy) / fy * d_temp;
          // xyz[2] = d_temp;
          SamplePointsEachGrid.push_back(xyz);
        }
        rays_with_sample_points.push_back(SamplePointsEachGrid);
      }
    }
    // printf("rays_with_sample_points: %d, RaysWithSamplePointsCapacity: %d,
    // rays_with_sample_points[0].capacity(): %d, rays_with_sample_points[0]: %d\n",
    // rays_with_sample_points.size(), rays_with_sample_points.capacity(),
    // rays_with_sample_points[0].capacity(), rays_with_sample_points[0].size()); for
    // (const auto & it : rays_with_sample_points[0]) cout << it.transpose() << endl;
    // cv::imshow("img_test", img_test);
    // cv::waitKey(1);
  }

  if(colmap_output_en)
  {
    fout_colmap.open(DEBUG_FILE_DIR("Colmap/sparse/0/images.txt"), ios::out);
    fout_colmap << "# Image list with two lines of data per image:\n";
    fout_colmap << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n";
    fout_colmap << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
    fout_camera.open(DEBUG_FILE_DIR("Colmap/sparse/0/cameras.txt"), ios::out);
    fout_camera << "# Camera list with one line of data per camera:\n";
    fout_camera << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
    fout_camera << "1 PINHOLE " << width << " " << height << " "
        << std::fixed << std::setprecision(6)  // 控制浮点数精度为10位
        << fx << " " << fy << " "
        << cx << " " << cy << std::endl;
    fout_camera.close();
  }

  grid_num.resize(length);
  map_index.resize(length);
  map_dist.resize(length);
  update_flag.resize(length);
  scan_value.resize(length);

  patch_size_total = patch_size * patch_size;
  patch_size_half = static_cast<int>(patch_size / 2);
  warp_len = patch_size_total * patch_pyrimid_level;
  // ponytail: search levels are independently bounded to 0..2; even a
  // one-level optimizer needs scratch space for the level-2 image patch.
  patch_buffer.resize(patch_size_total * std::max(patch_pyrimid_level, 3));
  border = (patch_size_half + 1) * (1 << patch_pyrimid_level);

  retrieve_voxel_points.reserve(length);
  append_voxel_points.reserve(length);

  sub_feat_map.clear();
}

void VIOManager::initializeTimingLogFileIfNeeded()
{
  if (!timing_log_enable || timing_log_ready) return;
  if (timing_log_dir.empty()) return;

  std::string dir = timing_log_dir;
  if (dir.back() != '/') dir += '/';

  timing_log_file_path = dir + currentTimeForFilename() + ".log";
  timing_log_file.open(timing_log_file_path, std::ios::out | std::ios::app);
  if (!timing_log_file.is_open())
  {
    printf("[ VIO ] Warning: failed to open timing log file: %s\n", timing_log_file_path.c_str());
    timing_log_enable = false;
    return;
  }

  timing_log_ready = true;
  printf("[ VIO ] Timing log file: %s\n", timing_log_file_path.c_str());
}

void VIOManager::appendTimingLogLines(const vector<string> &lines)
{
  if (!timing_log_enable || lines.empty()) return;
  if (!timing_log_ready) initializeTimingLogFileIfNeeded();
  if (!timing_log_ready || !timing_log_file.is_open()) return;

  for (const auto &line : lines)
  {
    timing_log_file << line << "\n";
  }
  timing_log_file << "\n";
  timing_log_pending_frames++;
  if (timing_log_flush_stride <= 1 || timing_log_pending_frames >= timing_log_flush_stride)
  {
    timing_log_file.flush();
    timing_log_pending_frames = 0;
  }
}

void VIOManager::logVisualPatchQuality(double photometric_mse, double ncc,
                                       const char *decision, int ref_age,
                                       int search_level, double warp_determinant,
                                       bool warp_valid, double ref_inv_exposure,
                                       double current_inv_exposure)
{
  if (!timing_log_enable || timing_log_dir.empty()) return;
  if (!visual_patch_quality_file.is_open())
  {
    std::string dir = timing_log_dir;
    if (dir.back() != '/') dir += '/';
    visual_patch_quality_file.open(dir + "visual_patch_quality.csv", std::ios::out);
    if (!visual_patch_quality_file.is_open()) return;
    visual_patch_quality_file
        << "timestamp,frame_mode,photometric_mse,ncc,decision,ref_age,search_level,"
           "warp_determinant,warp_valid,ref_inv_exposure,current_inv_exposure,"
           "observation_count,last_seen_age,reference_level,grid_index,source,"
           "view_angle_deg,warp_condition,warp_frobenius,warp_max_singular,"
           "depth_z,range_m,image_u,image_v,current_view_x,current_view_y,current_view_z,"
           "reference_view_x,reference_view_y,reference_view_z\n";
  }
  visual_patch_quality_file << std::setprecision(12) << current_visual_time << ','
                            << current_visual_frame_mode << ','
                            << photometric_mse << ',' << ncc << ','
                            << (decision ? decision : "unknown") << ','
                            << ref_age << ',' << search_level << ','
                            << warp_determinant << ',' << static_cast<int>(warp_valid) << ','
                            << ref_inv_exposure << ',' << current_inv_exposure << ','
                            << current_visual_candidate_diagnostics.observation_count << ','
                            << current_visual_candidate_diagnostics.last_seen_age << ','
                            << current_visual_candidate_diagnostics.reference_level << ','
                            << current_visual_candidate_diagnostics.grid_index << ','
                            << (current_visual_candidate_diagnostics.from_fov_fallback ? "fov_fallback" : "lidar_submap") << ','
                            << current_visual_candidate_diagnostics.view_angle_deg << ','
                            << current_visual_candidate_diagnostics.warp_condition << ','
                            << current_visual_candidate_diagnostics.warp_frobenius << ','
                            << current_visual_candidate_diagnostics.warp_max_singular << ','
                            << current_visual_candidate_diagnostics.depth_z << ','
                            << current_visual_candidate_diagnostics.range_m << ','
                            << current_visual_candidate_diagnostics.image_u << ','
                            << current_visual_candidate_diagnostics.image_v << ','
                            << current_visual_candidate_diagnostics.current_view_direction[0] << ','
                            << current_visual_candidate_diagnostics.current_view_direction[1] << ','
                            << current_visual_candidate_diagnostics.current_view_direction[2] << ','
                            << current_visual_candidate_diagnostics.reference_view_direction[0] << ','
                            << current_visual_candidate_diagnostics.reference_view_direction[1] << ','
                            << current_visual_candidate_diagnostics.reference_view_direction[2] << '\n';
  if (++visual_patch_quality_pending_rows >= 100)
  {
    visual_patch_quality_file.flush();
    visual_patch_quality_pending_rows = 0;
  }
}

bool VIOManager::isPixelInUsableTile(const V2D &px) const
{
  if (!image_quality_tile_mask_en || image_quality_usable_tiles.empty()) return true;
  if (!std::isfinite(px[0]) || !std::isfinite(px[1]) ||
      image_quality_mask_width <= 0 || image_quality_mask_height <= 0)
    return false;

  const int tile_rows = std::max(1, image_quality_tile_rows);
  const int tile_cols = std::max(1, image_quality_tile_cols);
  // A patch crossing a tile boundary is usable only when every touched tile is
  // usable, so pixels from a rejected tile never enter a photometric residual.
  for (const int v : {static_cast<int>(px[1]) - patch_size_half,
                      static_cast<int>(px[1]) + patch_size_half})
  {
    for (const int u : {static_cast<int>(px[0]) - patch_size_half,
                        static_cast<int>(px[0]) + patch_size_half})
    {
      const int col = std::min(tile_cols - 1,
                               std::max(0, u * tile_cols / image_quality_mask_width));
      const int row = std::min(tile_rows - 1,
                               std::max(0, v * tile_rows / image_quality_mask_height));
      if (image_quality_usable_tiles[row * tile_cols + col] == 0) return false;
    }
  }
  return true;
}

void VIOManager::updateTrackedSpatialCoverage()
{
  last_visual_occupied_good_tiles = 0;
  last_visual_occupied_tile_ratio = 0.0;
  last_visual_horizontal_coverage = 0.0;
  last_visual_vertical_coverage = 0.0;
  const int tile_rows = std::max(1, image_quality_tile_rows);
  const int tile_cols = std::max(1, image_quality_tile_cols);
  tracked_occupied_tiles.assign(tile_rows * tile_cols, 0);

  double min_u = std::numeric_limits<double>::infinity();
  double max_u = -std::numeric_limits<double>::infinity();
  double min_v = std::numeric_limits<double>::infinity();
  double max_v = -std::numeric_limits<double>::infinity();
  int valid_points = 0;
  for (const VisualPoint *pt : visual_submap->voxel_points)
  {
    if (pt == nullptr) continue;
    const V2D px = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
    if (!new_frame_->cam_->isInFrame(px.cast<int>(), border) || !isPixelInUsableTile(px)) continue;
    const int col = std::min(tile_cols - 1,
                             std::max(0, static_cast<int>(px[0]) * tile_cols / image_quality_mask_width));
    const int row = std::min(tile_rows - 1,
                             std::max(0, static_cast<int>(px[1]) * tile_rows / image_quality_mask_height));
    tracked_occupied_tiles[row * tile_cols + col] = 1;
    min_u = std::min(min_u, px[0]);
    max_u = std::max(max_u, px[0]);
    min_v = std::min(min_v, px[1]);
    max_v = std::max(max_v, px[1]);
    ++valid_points;
  }
  last_visual_occupied_good_tiles =
      static_cast<int>(std::count(tracked_occupied_tiles.begin(), tracked_occupied_tiles.end(), uint8_t{1}));
  if (last_image_usable_tiles > 0)
    last_visual_occupied_tile_ratio =
        static_cast<double>(last_visual_occupied_good_tiles) / last_image_usable_tiles;
  if (valid_points >= 2)
  {
    last_visual_horizontal_coverage = (max_u - min_u) / std::max(1, image_quality_mask_width);
    last_visual_vertical_coverage = (max_v - min_v) / std::max(1, image_quality_mask_height);
  }
}

void VIOManager::refreshTrackedReferencePatches(cv::Mat img)
{
  if (!visual_reference_refresh_en || total_points < visual_reference_refresh_min_tracked_points ||
      last_visual_occupied_good_tiles < visual_reference_refresh_min_occupied_good_tiles ||
      last_visual_horizontal_coverage < visual_reference_refresh_min_horizontal_coverage ||
      last_visual_vertical_coverage < visual_reference_refresh_min_vertical_coverage)
    return;

  const int max_refresh = std::max(1, visual_reference_refresh_max_per_frame);
  const int min_age = std::max(1, visual_reference_refresh_max_age_frames);
  for (int i = 0; i < total_points && last_visual_reference_refreshes < max_refresh; ++i)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr || pt->ref_patch == nullptr) continue;
    if (new_frame_->id_ - pt->ref_patch->id_ < min_age) continue;

    const V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
    if (!new_frame_->cam_->isInFrame(pc.cast<int>(), border) || !isPixelInUsableTile(pc)) continue;

    float *patch = new float[patch_size_total];
    getImagePatch(img, pc, patch, 0);
    if (visual_patch_quality_gate_en)
    {
      const int sat_threshold = std::min(255, std::max(0, image_quality_saturated_pixel_value));
      if (!isPatchPhotometricallyUsable(patch, patch_size_total, sat_threshold,
                                        visual_patch_max_saturated_fraction,
                                        visual_patch_min_intensity_std))
      {
        delete[] patch;
        continue;
      }
    }

    const int search_level = i < static_cast<int>(visual_submap->search_levels.size())
        ? visual_submap->search_levels[i] : 0;
    Feature *replacement = new Feature(pt, patch, pc, cam->cam2world(pc),
                                       new_frame_->T_f_w_, search_level);
    replacement->img_ = img;
    replacement->id_ = new_frame_->id_;
    replacement->inv_expo_time_ = state->inv_expo_time;

    std::vector<Feature *> old_observations(pt->obs_.begin(), pt->obs_.end());
    pt->addFrameRef(replacement);
    pt->ref_patch = replacement;
    pt->has_ref_patch_ = true;
    for (Feature *old_observation : old_observations)
      pt->deleteFeatureRef(old_observation);
    ++last_visual_reference_refreshes;
  }
}

void VIOManager::logVisualFunnel(const std::string &skip_reason, bool ekf_attempted,
                                 bool final_guard_rejected, bool accepted)
{
  logVisualAdaptiveCovarianceShadow();
  logVisualMapSupply();
  if (!timing_log_enable || timing_log_dir.empty()) return;
  if (!visual_funnel_file.is_open())
  {
    std::string dir = timing_log_dir;
    if (dir.back() != '/') dir += '/';
    visual_funnel_file.open(dir + "visual_funnel.csv", std::ios::out);
    if (!visual_funnel_file.is_open()) return;
    visual_funnel_file
        << "timestamp,frame_mode,image_quality_pass,quality_reject_reason,saturated_fraction,max_tile_saturated_fraction,"
           "dark_fraction,contrast,global_saturation_fail,global_dark_fail,global_contrast_fail,"
           "usable_tiles,unusable_tiles,overexposed_tiles,underexposed_tiles,low_contrast_tiles,"
           "good_tile_ratio,good_tile_horizontal_coverage,good_tile_vertical_coverage,"
           "map_points,map_voxels,projected_candidates,inside_image_candidates,good_tile_candidates,grid_candidates,"
           "depth_discontinuity_rejected,normal_uninitialized_rejected,warp_invalid_candidates,"
           "warp_invalid_image_rejected,warp_nonfinite_matrix_rejected,"
           "warp_nonfinite_coordinate_rejected,warp_oob_rejected,"
           "patch_quality_input,patch_quality_rejected,search_level_low_contrast_retried,"
           "search_level_low_contrast_recovered,patch_valid,ncc_rejected,ncc_pass,"
           "photometric_rejected,tracked_points,ref_input_mean_age,ref_input_max_age,"
           "ncc_pass_mean_ref_age,ncc_pass_max_ref_age,tracked_mean_ref_age,tracked_max_ref_age,"
           "converged_ref_candidate_ratio,reference_refreshes,occupied_good_tiles,occupied_tile_ratio,"
           "horizontal_coverage,vertical_coverage,lidar_degenerated,tracked_gate_pass,relaxed_track_gate_pass,"
           "degeneracy_relaxed_track_gate_pass,degeneracy_constrained_step_m,measurement_dof,ekf_attempted,"
           "nis_rejected,observability_rejected,observability_suppressed,final_guard_rejected,skip_reason,accepted,"
           "map_points_after,map_voxels_after,evicted_points,evicted_voxels,mean_visual_point_age,max_visual_point_age\n";
  }

  double age_sum = 0.0;
  int age_count = 0;
  int max_age = 0;
  for (const auto &entry : feat_map)
  {
    if (entry.second == nullptr) continue;
    for (const VisualPoint *pt : entry.second->voxel_points)
    {
      if (pt == nullptr) continue;
      const int oldest_frame_id = getVisualPointOldestFrameId(pt);
      if (oldest_frame_id == std::numeric_limits<int>::max()) continue;
      const int age = std::max(0, new_frame_->id_ - oldest_frame_id);
      age_sum += age;
      max_age = std::max(max_age, age);
      ++age_count;
    }
  }
  const double mean_age = age_count > 0 ? age_sum / age_count : 0.0;
  const int patch_quality_input = last_visual_candidate_patches + last_visual_patch_quality_rejects;
  const int ncc_pass = std::max(0, last_visual_candidate_patches - last_visual_ncc_rejects);
  const size_t map_points_after = getVisualPointCount();
  const double mean_ref_age = last_visual_ref_age_count > 0
      ? static_cast<double>(last_visual_ref_age_sum) / last_visual_ref_age_count : 0.0;
  const double mean_ncc_pass_ref_age = last_visual_ncc_pass_ref_age_count > 0
      ? static_cast<double>(last_visual_ncc_pass_ref_age_sum) / last_visual_ncc_pass_ref_age_count : 0.0;
  const double mean_tracked_ref_age = last_visual_tracked_ref_age_count > 0
      ? static_cast<double>(last_visual_tracked_ref_age_sum) / last_visual_tracked_ref_age_count : 0.0;
  const double converged_ref_candidate_ratio = last_visual_ref_age_count > 0
      ? static_cast<double>(last_visual_converged_ref_candidates) / last_visual_ref_age_count : 0.0;

  visual_funnel_file << std::setprecision(12)
      << current_visual_time << ','
      << current_visual_frame_mode << ','
      << static_cast<int>(last_image_quality_reject_reason == "none") << ','
      << last_image_quality_reject_reason << ','
      << last_image_saturated_fraction << ',' << last_image_max_tile_saturated_fraction << ','
      << last_image_dark_fraction << ',' << last_image_contrast << ','
      << static_cast<int>(last_image_global_saturation_fail) << ','
      << static_cast<int>(last_image_global_dark_fail) << ','
      << static_cast<int>(last_image_global_contrast_fail) << ','
      << last_image_usable_tiles << ',' << last_image_unusable_tiles << ','
      << last_image_overexposed_tiles << ',' << last_image_underexposed_tiles << ','
      << last_image_low_contrast_tiles << ',' << last_image_usable_tile_ratio << ','
      << last_image_usable_horizontal_coverage << ',' << last_image_usable_vertical_coverage << ','
      << last_visual_map_points_at_retrieve << ',' << last_visual_map_voxels_at_retrieve << ','
      << last_visual_projected_candidates << ',' << last_visual_inside_image_candidates << ','
      << last_visual_good_tile_candidates << ',' << last_visual_grid_candidates << ','
      << last_visual_depth_discontinuity_rejects << ','
      << last_visual_normal_uninitialized_rejects << ','
      << last_visual_warp_invalid_candidates << ','
      << last_visual_warp_invalid_image_rejects << ','
      << last_visual_warp_nonfinite_matrix_rejects << ','
      << last_visual_warp_nonfinite_coordinate_rejects << ','
      << last_visual_warp_oob_rejects << ','
      << patch_quality_input << ',' << last_visual_patch_quality_rejects << ','
      << last_visual_search_level_low_contrast_retries << ','
      << last_visual_search_level_low_contrast_recovered << ','
      << last_visual_candidate_patches << ',' << last_visual_ncc_rejects << ',' << ncc_pass << ','
      << last_visual_photometric_rejects << ',' << total_points << ','
      << mean_ref_age << ',' << last_visual_ref_age_max << ','
      << mean_ncc_pass_ref_age << ',' << last_visual_ncc_pass_ref_age_max << ','
      << mean_tracked_ref_age << ',' << last_visual_tracked_ref_age_max << ','
      << converged_ref_candidate_ratio << ',' << last_visual_reference_refreshes << ','
      << last_visual_occupied_good_tiles << ',' << last_visual_occupied_tile_ratio << ','
      << last_visual_horizontal_coverage << ',' << last_visual_vertical_coverage << ','
      << static_cast<int>(lidar_degenerated) << ','
      << static_cast<int>(last_visual_tracked_gate_pass) << ','
      << static_cast<int>(last_visual_relaxed_track_gate_pass) << ','
      << static_cast<int>(last_visual_degeneracy_relaxed_track_gate_pass) << ','
      << last_visual_degeneracy_constrained_step_m << ',' << last_visual_measurement_dof << ','
      << static_cast<int>(ekf_attempted) << ',' << static_cast<int>(last_visual_nis_rejected) << ','
      << static_cast<int>(last_visual_observability_rejected) << ','
      << last_visual_observability_suppressed_directions << ',' << static_cast<int>(final_guard_rejected) << ','
      << (skip_reason.empty() ? "none" : skip_reason) << ',' << static_cast<int>(accepted) << ','
      << map_points_after << ',' << feat_map.size() << ',' << last_visual_map_evicted_points << ','
      << last_visual_map_evicted_voxels << ',' << mean_age << ',' << max_age << '\n';
  if (++visual_funnel_pending_rows >= 100)
  {
    visual_funnel_file.flush();
    visual_funnel_pending_rows = 0;
  }
}

void VIOManager::logVisualMapSupply()
{
  if (!visual_map_supply_diagnostics_en || !timing_log_enable || timing_log_dir.empty()) return;
  if (!visual_map_supply_file.is_open())
  {
    std::string dir = timing_log_dir;
    if (dir.back() != '/') dir += '/';
    visual_map_supply_file.open(dir + "visual_map_supply.csv", std::ios::out);
    if (!visual_map_supply_file.is_open()) return;

    visual_map_supply_file
        << "timestamp,frame_mode,processing_time_s,map_points_total,map_voxels_total,"
           "global_in_front,global_inside_image,global_border_valid,global_usable_tile,global_grid_cells,"
           "spatial_voxels,spatial_map_points,spatial_in_front,spatial_inside_image,spatial_border_valid,"
           "spatial_usable_tile,spatial_grid_cells,combined_grid_cells,fallback_added_grid_cells,"
           "depth_valid,normal_valid,patch_input,";
    auto append_header = [&](const char *name)
    {
      visual_map_supply_file << name << "_count," << name << "_mean," << name << "_p10,"
                             << name << "_median," << name << "_p90," << name << "_p95,";
    };
    append_header("global_all_distance_m");
    append_header("global_view_distance_m");
    append_header("spatial_all_distance_m");
    append_header("spatial_view_distance_m");
    append_header("global_view_abs_cos");
    append_header("spatial_view_abs_cos");
    append_header("global_view_reference_age_frames");
    append_header("spatial_view_reference_age_frames");
    append_header("global_view_last_seen_age_frames");
    append_header("spatial_view_last_seen_age_frames");
    append_header("global_view_observation_count");
    append_header("spatial_view_observation_count");
    visual_map_supply_file
        << "map_pg_size,map_candidate_slots,map_patch_rejects,map_added_points,map_evicted_points,"
           "map_evicted_voxels,map_insert_reject_invalid,map_insert_reject_voxel_full,"
           "map_insert_reject_voxel_cap\n";
  }

  const int depth_valid = std::max(0, last_visual_grid_candidates - last_visual_depth_discontinuity_rejects);
  const int normal_valid = std::max(0, depth_valid - last_visual_normal_uninitialized_rejects);
  const int patch_input = last_visual_candidate_patches + last_visual_patch_quality_rejects;
  const double processing_time = current_visual_process_begin_wall_time > 0.0
      ? omp_get_wtime() - current_visual_process_begin_wall_time : 0.0;
  visual_map_supply_file << std::setprecision(12)
      << current_visual_time << ',' << current_visual_frame_mode << ',' << processing_time << ','
      << last_visual_map_points_at_retrieve << ',' << last_visual_map_voxels_at_retrieve << ','
      << last_visual_map_supply.global_in_front << ','
      << last_visual_map_supply.global_inside_image << ','
      << last_visual_map_supply.global_border_valid << ','
      << last_visual_map_supply.global_usable_tile << ','
      << last_visual_map_supply.global_grid_cells << ','
      << last_visual_map_supply.spatial_voxels << ','
      << last_visual_map_supply.spatial_map_points << ','
      << last_visual_map_supply.spatial_in_front << ','
      << last_visual_map_supply.spatial_inside_image << ','
      << last_visual_map_supply.spatial_border_valid << ','
      << last_visual_map_supply.spatial_usable_tile << ','
      << last_visual_map_supply.spatial_grid_cells << ','
      << last_visual_grid_candidates << ',' << last_visual_fov_fallback_added_grid_candidates << ','
      << depth_valid << ',' << normal_valid << ',' << patch_input << ',';
  auto append_distribution = [&](const VisualScalarDistribution &distribution)
  {
    visual_map_supply_file << distribution.count << ',' << distribution.mean << ',' << distribution.p10 << ','
                           << distribution.median << ',' << distribution.p90 << ',' << distribution.p95 << ',';
  };
  append_distribution(last_visual_map_supply.global_all_distance);
  append_distribution(last_visual_map_supply.global_view_distance);
  append_distribution(last_visual_map_supply.spatial_all_distance);
  append_distribution(last_visual_map_supply.spatial_view_distance);
  append_distribution(last_visual_map_supply.global_view_abs_cos);
  append_distribution(last_visual_map_supply.spatial_view_abs_cos);
  append_distribution(last_visual_map_supply.global_view_reference_age);
  append_distribution(last_visual_map_supply.spatial_view_reference_age);
  append_distribution(last_visual_map_supply.global_view_last_seen_age);
  append_distribution(last_visual_map_supply.spatial_view_last_seen_age);
  append_distribution(last_visual_map_supply.global_view_observation_count);
  append_distribution(last_visual_map_supply.spatial_view_observation_count);
  visual_map_supply_file
      << last_visual_map_pg_size << ',' << last_visual_map_candidate_slots << ','
      << last_visual_map_patch_rejects << ',' << last_visual_map_added_points << ','
      << last_visual_map_evicted_points << ',' << last_visual_map_evicted_voxels << ','
      << last_visual_map_insert_reject_invalid << ',' << last_visual_map_insert_reject_voxel_full << ','
      << last_visual_map_insert_reject_voxel_cap << '\n';
  if (++visual_map_supply_pending_rows >= 100)
  {
    visual_map_supply_file.flush();
    visual_map_supply_pending_rows = 0;
  }
}

void VIOManager::applyPatchRobustWeights(Eigen::VectorXd &residuals,
                                         Eigen::MatrixXd &jacobian) const
{
  if (!visual_robust_kernel_en || patch_size_total <= 0) return;
  const double delta = std::max(1e-6, visual_robust_delta);
  for (Eigen::Index start = 0; start < residuals.rows(); start += patch_size_total)
  {
    const Eigen::Index count = std::min<Eigen::Index>(patch_size_total,
                                                       residuals.rows() - start);
    const double rms = std::sqrt(residuals.segment(start, count).squaredNorm() /
                                 std::max<Eigen::Index>(1, count));
    if (!std::isfinite(rms) || rms <= delta) continue;
    // One Huber weight is shared by the correlated pixels in a patch, so a
    // bad patch cannot contribute dozens of independently full-weight rows.
    const double sqrt_weight = std::sqrt(delta / rms);
    residuals.segment(start, count) *= sqrt_weight;
    jacobian.middleRows(start, count) *= sqrt_weight;
  }
}

void VIOManager::prepareVisualAdaptiveCovarianceDiagnostics(bool compute_scales)
{
  current_visual_adaptive_point_scales.clear();
  last_visual_adaptive_search_level_hist = {{0, 0, 0}};
  last_visual_adaptive_scale_distribution = VisualScalarDistribution();
  last_visual_adaptive_ncc_distribution = VisualScalarDistribution();
  last_visual_adaptive_photo_distribution = VisualScalarDistribution();
  last_visual_adaptive_depth_distribution = VisualScalarDistribution();
  if (visual_submap == nullptr || total_points <= 0) return;

  const int count = std::min(
      total_points,
      static_cast<int>(std::min(visual_submap->search_levels.size(),
                                std::min(visual_submap->ncc_scores.size(),
                                         std::min(visual_submap->photometric_mses.size(),
                                                  visual_submap->depths.size())))));
  if (count <= 0) return;

  std::vector<double> ncc_values;
  std::vector<double> photo_values;
  std::vector<double> depth_values;
  ncc_values.reserve(count);
  photo_values.reserve(count);
  depth_values.reserve(count);
  current_visual_adaptive_point_scales.reserve(count);
  const double ncc_denominator = std::max(1e-6, 1.0 - ncc_thre);
  const double photo_denominator = std::max(1e-6, outlier_threshold);
  const double level_denominator = std::max(1, patch_pyrimid_level - 1);

  for (int i = 0; i < count; ++i)
  {
    const double ncc = visual_submap->ncc_scores[i];
    const double photo_mse = visual_submap->photometric_mses[i];
    const int search_level = visual_submap->search_levels[i];
    ncc_values.push_back(ncc);
    photo_values.push_back(photo_mse);
    depth_values.push_back(visual_submap->depths[i]);
    ++last_visual_adaptive_search_level_hist[std::min(2, std::max(0, search_level))];

    double scale = 1.0;
    if (compute_scales)
    {
      const double q_ncc = std::min(1.0, std::max(0.0, (1.0 - ncc) / ncc_denominator));
      const double q_photo = std::min(1.0, std::max(0.0, photo_mse / photo_denominator));
      const double q_level = std::min(1.0, std::max(0.0,
          static_cast<double>(search_level) / level_denominator));
      // Poorer correspondence quality may only reduce information. The plus
      // signs are required; subtraction followed by clamp(scale, 1, max)
      // would silently make every scale exactly one.
      scale = 1.0 + visual_adaptive_covariance_k_ncc * q_ncc +
              visual_adaptive_covariance_k_level * q_level +
              visual_adaptive_covariance_k_photo * q_photo;
      scale = std::min(visual_adaptive_covariance_scale_max, std::max(1.0, scale));
    }
    assert(std::isfinite(scale) && scale >= 1.0 &&
           scale <= std::max(1.0, visual_adaptive_covariance_scale_max));
    current_visual_adaptive_point_scales.push_back(scale);
  }

  last_visual_adaptive_scale_distribution =
      summarizeVisualScalars(current_visual_adaptive_point_scales);
  last_visual_adaptive_ncc_distribution = summarizeVisualScalars(ncc_values);
  last_visual_adaptive_photo_distribution = summarizeVisualScalars(photo_values);
  last_visual_adaptive_depth_distribution = summarizeVisualScalars(depth_values);
}

void VIOManager::applyVisualAdaptiveCovarianceWhitening(
    Eigen::VectorXd &residuals, Eigen::MatrixXd &jacobian) const
{
  if (!current_visual_adaptive_covariance_relaxed_update) return;
  if (patch_size_total <= 0 ||
      current_visual_adaptive_point_scales.size() < static_cast<size_t>(total_points))
  {
    ROS_ERROR_THROTTLE(1.0,
        "[VIO_ADAPTIVE_COV] Missing per-point scales for RELAXED update; rejecting rows.");
    residuals.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }

  for (int i = 0; i < total_points; ++i)
  {
    const Eigen::Index start = static_cast<Eigen::Index>(i) * patch_size_total;
    if (start >= residuals.rows()) break;
    const Eigen::Index count = std::min<Eigen::Index>(
        patch_size_total, residuals.rows() - start);
    const double scale = current_visual_adaptive_point_scales[i];
    const double whitening = 1.0 / std::sqrt(scale);
    residuals.segment(start, count) *= whitening;
    jacobian.middleRows(start, count) *= whitening;
  }
}

void VIOManager::logVisualAdaptiveCovarianceRelaxed(
    const std::string &decision, bool ekf_attempted, bool accepted,
    bool guard_rejected, bool rollback, const StatesGroup &before,
    const StatesGroup &attempted)
{
  if (!timing_log_enable || timing_log_dir.empty() ||
      current_visual_tracking_only_dry_run || total_points < 15)
    return;
  if (!visual_adaptive_covariance_relaxed_file.is_open())
  {
    std::string dir = timing_log_dir;
    if (dir.back() != '/') dir += '/';
    visual_adaptive_covariance_relaxed_file.open(
        dir + "visual_adaptive_covariance_relaxed.csv", std::ios::out);
    if (!visual_adaptive_covariance_relaxed_file.is_open()) return;
    visual_adaptive_covariance_relaxed_file
        << "timestamp,branch,feature_enabled,relaxed_candidate,spatial_gate_pass,"
           "whitening_applied,ekf_attempted,accepted,decision,tracked_points,"
           "occupied_good_tiles,occupied_tile_ratio,image_usable_tile_ratio,"
           "horizontal_coverage,vertical_coverage,scale_mean,scale_p50,scale_p90,"
           "scale_max,ncc_mean,ncc_p10,photo_mse_mean,photo_mse_p90,search_level_0,"
           "search_level_1,search_level_2,observability_suppressed,observability_rejected,"
           "measurement_dof,total_nis,normalized_nis,nis_pass,guard_rejected,rollback,"
           "delta_px,delta_py,delta_pz,delta_p_norm,delta_rotation_deg,processing_time_s,"
           "depth_p10,depth_p50,depth_p90,delta_rotvec_x,delta_rotvec_y,delta_rotvec_z,"
           "delta_roll_deg,delta_pitch_deg,delta_yaw_deg,huber_pose_information_trace,"
           "weighted_pose_information_trace,suppressed_pose_information_trace,"
           "rotation_eigenvalue_0,rotation_eigenvalue_1,rotation_eigenvalue_2,rotation_condition,"
           "rotation_weight_0,rotation_weight_1,rotation_weight_2,"
           "rotation_eigenvector_0_x,rotation_eigenvector_0_y,rotation_eigenvector_0_z,"
           "rotation_eigenvector_1_x,rotation_eigenvector_1_y,rotation_eigenvector_1_z,"
           "rotation_eigenvector_2_x,rotation_eigenvector_2_y,rotation_eigenvector_2_z,"
           "translation_eigenvalue_0,translation_eigenvalue_1,translation_eigenvalue_2,translation_condition,"
           "translation_weight_0,translation_weight_1,translation_weight_2,"
           "translation_eigenvector_0_x,translation_eigenvector_0_y,translation_eigenvector_0_z,"
           "translation_eigenvector_1_x,translation_eigenvector_1_y,translation_eigenvector_1_z,"
           "translation_eigenvector_2_x,translation_eigenvector_2_y,translation_eigenvector_2_z,"
           "translation_weak_vertical_abs,delta_rotation_weak0,delta_position_weak0,"
           "observability_relative_threshold,observability_absolute_threshold\n";
  }

  std::string branch = "NORMAL_GE30";
  if (total_points < 20) branch = "RELAXED_15_19";
  else if (total_points < 25) branch = "RELAXED_20_24";
  else if (total_points < 30) branch = "RELAXED_25_29";

  const V3D delta_position = attempted.pos_end - before.pos_end;
  const M3D delta_rotation = before.rot_end.transpose() * attempted.rot_end;
  const V3D delta_rotation_vector = Log(delta_rotation);
  const double rad_to_deg = 57.29577951308232;
  const double delta_rotation_deg = delta_rotation_vector.norm() * rad_to_deg;
  const double delta_pitch = std::asin(std::min(1.0, std::max(-1.0, -delta_rotation(2, 0))));
  const double delta_roll = std::atan2(delta_rotation(2, 1), delta_rotation(2, 2));
  const double delta_yaw = std::atan2(delta_rotation(1, 0), delta_rotation(0, 0));
  const bool nis_pass = !last_visual_nis_rejected &&
      (visual_update_normalized_nis_max <= 0.0 ||
       (std::isfinite(last_visual_normalized_nis) &&
        last_visual_normalized_nis <= visual_update_normalized_nis_max));
  const auto &scale = last_visual_adaptive_scale_distribution;
  const auto &ncc = last_visual_adaptive_ncc_distribution;
  const auto &photo = last_visual_adaptive_photo_distribution;
  const auto &depth = last_visual_adaptive_depth_distribution;
  const auto &observability = last_visual_pose_observability;
  const double delta_rotation_weak0 = observability.valid
      ? delta_rotation_vector.dot(observability.rotation_eigenvectors.col(0))
      : std::numeric_limits<double>::quiet_NaN();
  const double delta_position_weak0 = observability.valid
      ? delta_position.dot(observability.translation_eigenvectors.col(0))
      : std::numeric_limits<double>::quiet_NaN();
  const double translation_weak_vertical_abs = observability.valid
      ? std::abs(observability.translation_eigenvectors(2, 0))
      : std::numeric_limits<double>::quiet_NaN();
  const double processing_time = current_visual_process_begin_wall_time > 0.0
      ? omp_get_wtime() - current_visual_process_begin_wall_time : 0.0;

  visual_adaptive_covariance_relaxed_file << std::setprecision(12)
      << current_visual_time << ',' << branch << ','
      << static_cast<int>(visual_adaptive_covariance_relaxed_en) << ','
      << static_cast<int>(last_visual_adaptive_covariance_relaxed_candidate) << ','
      << static_cast<int>(last_visual_adaptive_covariance_relaxed_gate_pass) << ','
      << static_cast<int>(current_visual_adaptive_covariance_relaxed_update) << ','
      << static_cast<int>(ekf_attempted) << ',' << static_cast<int>(accepted) << ','
      << decision << ',' << total_points << ',' << last_visual_occupied_good_tiles << ','
      << last_visual_occupied_tile_ratio << ',' << last_image_usable_tile_ratio << ','
      << last_visual_horizontal_coverage << ',' << last_visual_vertical_coverage << ','
      << scale.mean << ',' << scale.median << ',' << scale.p90 << ',' << scale.max << ','
      << ncc.mean << ',' << ncc.p10 << ',' << photo.mean << ',' << photo.p90 << ','
      << last_visual_adaptive_search_level_hist[0] << ','
      << last_visual_adaptive_search_level_hist[1] << ','
      << last_visual_adaptive_search_level_hist[2] << ','
      << last_visual_observability_suppressed_directions << ','
      << static_cast<int>(last_visual_observability_rejected) << ','
      << last_visual_measurement_dof << ',' << last_visual_total_nis << ','
      << last_visual_normalized_nis << ',' << static_cast<int>(nis_pass) << ','
      << static_cast<int>(guard_rejected) << ',' << static_cast<int>(rollback) << ','
      << delta_position[0] << ',' << delta_position[1] << ',' << delta_position[2] << ','
      << delta_position.norm() << ',' << delta_rotation_deg << ',' << processing_time << ','
      << depth.p10 << ',' << depth.median << ',' << depth.p90 << ','
      << delta_rotation_vector[0] << ',' << delta_rotation_vector[1] << ','
      << delta_rotation_vector[2] << ',' << delta_roll * rad_to_deg << ','
      << delta_pitch * rad_to_deg << ',' << delta_yaw * rad_to_deg << ','
      << last_visual_huber_pose_information_trace << ','
      << last_visual_weighted_pose_information_trace << ','
      << last_visual_suppressed_pose_information_trace << ','
      << observability.rotation_eigenvalues[0] << ','
      << observability.rotation_eigenvalues[1] << ','
      << observability.rotation_eigenvalues[2] << ','
      << last_visual_rotation_condition << ','
      << observability.rotation_direction_weights[0] << ','
      << observability.rotation_direction_weights[1] << ','
      << observability.rotation_direction_weights[2] << ','
      << observability.rotation_eigenvectors(0, 0) << ','
      << observability.rotation_eigenvectors(1, 0) << ','
      << observability.rotation_eigenvectors(2, 0) << ','
      << observability.rotation_eigenvectors(0, 1) << ','
      << observability.rotation_eigenvectors(1, 1) << ','
      << observability.rotation_eigenvectors(2, 1) << ','
      << observability.rotation_eigenvectors(0, 2) << ','
      << observability.rotation_eigenvectors(1, 2) << ','
      << observability.rotation_eigenvectors(2, 2) << ','
      << observability.translation_eigenvalues[0] << ','
      << observability.translation_eigenvalues[1] << ','
      << observability.translation_eigenvalues[2] << ','
      << last_visual_translation_condition << ','
      << observability.translation_direction_weights[0] << ','
      << observability.translation_direction_weights[1] << ','
      << observability.translation_direction_weights[2] << ','
      << observability.translation_eigenvectors(0, 0) << ','
      << observability.translation_eigenvectors(1, 0) << ','
      << observability.translation_eigenvectors(2, 0) << ','
      << observability.translation_eigenvectors(0, 1) << ','
      << observability.translation_eigenvectors(1, 1) << ','
      << observability.translation_eigenvectors(2, 1) << ','
      << observability.translation_eigenvectors(0, 2) << ','
      << observability.translation_eigenvectors(1, 2) << ','
      << observability.translation_eigenvectors(2, 2) << ','
      << translation_weak_vertical_abs << ',' << delta_rotation_weak0 << ','
      << delta_position_weak0 << ',' << activeVisualObservabilityRelativeThreshold() << ','
      << visual_observability_absolute_eigen_threshold << '\n';
  if (++visual_adaptive_covariance_relaxed_pending_rows >= 100)
  {
    visual_adaptive_covariance_relaxed_file.flush();
    visual_adaptive_covariance_relaxed_pending_rows = 0;
  }
}

void VIOManager::evaluateVisualAdaptiveCovarianceShadow(const cv::Mat &img)
{
  last_visual_adaptive_covariance_shadow = VisualAdaptiveCovarianceShadowDiagnostics();
  auto &diagnostics = last_visual_adaptive_covariance_shadow;
  diagnostics.evaluated = true;
  diagnostics.tracked_points = total_points;
  diagnostics.pyramid_level = std::max(0, patch_pyrimid_level - 1);
  if (state == nullptr || visual_submap == nullptr || img.empty() || total_points <= 0 ||
      patch_size_total <= 0)
    return;

  // ponytail: use the exact first (coarsest) linearization that a relaxed
  // branch would encounter. Simulating later iterative levels would require a
  // state update, which is deliberately outside this read-only shadow pass.
  StatesGroup shadow_state(*state);
  snapStateForDeterminism(shadow_state);
  const int measurement_columns = exposure_estimate_en ? 7 : 6;
  const int H_DIM = total_points * patch_size_total;
  Eigen::VectorXd residuals = Eigen::VectorXd::Zero(H_DIM);
  Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(H_DIM, measurement_columns);
  const int img_step = static_cast<int>(img.step);
  const int level = diagnostics.pyramid_level;

  const M3D Rwi(shadow_state.rot_end);
  const V3D Pwi(shadow_state.pos_end);
  const M3D shadow_Rcw = Rci * Rwi.transpose();
  const V3D shadow_Pcw = -Rci * Rwi.transpose() * Pwi + Pci;
  const M3D shadow_Jdp_dt = Rci * Rwi.transpose();

  int n_meas = 0;
  for (int i = 0; i < total_points; ++i)
  {
    if (i >= static_cast<int>(visual_submap->voxel_points.size()) ||
        i >= static_cast<int>(visual_submap->search_levels.size()) ||
        i >= static_cast<int>(visual_submap->warp_patch.size()) ||
        i >= static_cast<int>(visual_submap->inv_expo_list.size()))
      continue;
    const VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr) continue;

    const int search_level = visual_submap->search_levels[i];
    const int pyramid_level = level + search_level;
    if (pyramid_level < 0 || pyramid_level >= 30) continue;
    const int scale = 1 << pyramid_level;
    const float inv_scale = 1.0f / scale;
    const std::vector<float> &reference_patch = visual_submap->warp_patch[i];
    const int reference_offset = patch_size_total * level;
    if (reference_offset < 0 ||
        reference_offset + patch_size_total > static_cast<int>(reference_patch.size()))
      continue;

    const V3D camera_point =
        snapCameraPointForDeterminism(shadow_Rcw * pt->pos_ + shadow_Pcw);
    if (!camera_point.allFinite() || std::fabs(camera_point[2]) < 1e-12) continue;
    const V2D pixel = snapPixelForDeterminism(cam->world2cam(camera_point));
    if (!pixel.allFinite()) continue;

    MD(2, 3) projection_jacobian;
    computeProjectionJacobian(camera_point, projection_jacobian);
    M3D camera_point_hat;
    camera_point_hat << SKEW_SYM_MATRX(camera_point);

    const float u_ref = pixel[0];
    const float v_ref = pixel[1];
    const int u_ref_i = floorf(pixel[0] / scale) * scale;
    const int v_ref_i = floorf(pixel[1] / scale) * scale;
    if (!isPatchGradientInsideImage(u_ref_i, v_ref_i, scale, img.cols, img.rows,
                                    patch_size, patch_size_half))
      continue;

    const float subpix_u_ref = (u_ref - u_ref_i) / scale;
    const float subpix_v_ref = (v_ref - v_ref_i) / scale;
    const float w_ref_tl = (1.0f - subpix_u_ref) * (1.0f - subpix_v_ref);
    const float w_ref_tr = subpix_u_ref * (1.0f - subpix_v_ref);
    const float w_ref_bl = (1.0f - subpix_u_ref) * subpix_v_ref;
    const float w_ref_br = subpix_u_ref * subpix_v_ref;
    const double inv_ref_expo = visual_submap->inv_expo_list[i];
    ExposurePhotometricModel photometry;
    if (!photometry.initialize(shadow_state.inv_expo_time, inv_ref_expo)) return;

    for (int x = 0; x < patch_size; ++x)
    {
      const uint8_t *img_ptr = img.data +
          (v_ref_i + x * scale - patch_size_half * scale) * img_step +
          u_ref_i - patch_size_half * scale;
      for (int y = 0; y < patch_size; ++y, img_ptr += scale)
      {
        const float du = 0.5f *
            ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] +
              w_ref_bl * img_ptr[scale * img_step + scale] +
              w_ref_br * img_ptr[scale * img_step + scale * 2]) -
             (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] +
              w_ref_bl * img_ptr[scale * img_step - scale] +
              w_ref_br * img_ptr[scale * img_step]));
        const float dv = 0.5f *
            ((w_ref_tl * img_ptr[scale * img_step] +
              w_ref_tr * img_ptr[scale + scale * img_step] +
              w_ref_bl * img_ptr[img_step * scale * 2] +
              w_ref_br * img_ptr[img_step * scale * 2 + scale]) -
             (w_ref_tl * img_ptr[-scale * img_step] +
              w_ref_tr * img_ptr[-scale * img_step + scale] +
              w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

        MD(1, 2) image_jacobian;
        image_jacobian << du, dv;
        image_jacobian *= photometry.current_weight * inv_scale;
        const MD(1, 3) Jdphi = image_jacobian * projection_jacobian * camera_point_hat;
        const MD(1, 3) Jdp = -image_jacobian * projection_jacobian;
        const MD(1, 3) JdR = Jdphi * Jdphi_dR + Jdp * Jdp_dR;
        const MD(1, 3) Jdt = Jdp * shadow_Jdp_dt;

        const double current_value =
            w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] +
            w_ref_bl * img_ptr[scale * img_step] +
            w_ref_br * img_ptr[scale * img_step + scale];
        const int row = i * patch_size_total + x * patch_size + y;
        residuals[row] = photometry.residual(
            current_value, reference_patch[reference_offset + x * patch_size + y]);
        if (exposure_estimate_en)
          jacobian.block<1, 7>(row, 0) << JdR, Jdt,
              photometry.exposureJacobian(current_value, residuals[row]);
        else
          jacobian.block<1, 6>(row, 0) << JdR, Jdt;
        ++n_meas;
      }
    }
  }

  diagnostics.measurement_dof = n_meas;
  diagnostics.min_measurement_pass = n_meas >= min_update_meas;
  if (n_meas <= 0 || !residuals.allFinite() || !jacobian.allFinite()) return;
  diagnostics.residual_rms = std::sqrt(residuals.squaredNorm() / n_meas);
  applyPatchRobustWeights(residuals, jacobian);
  diagnostics.robust_residual_rms = std::sqrt(residuals.squaredNorm() / n_meas);

  const Eigen::Matrix<double, 6, 6> pose_information =
      jacobian.leftCols(6).transpose() * jacobian.leftCols(6);
  const M3D Irr = pose_information.block<3, 3>(0, 0);
  const M3D Irt = pose_information.block<3, 3>(0, 3);
  const M3D Itt = pose_information.block<3, 3>(3, 3);
  const double regularizer =
      1e-9 * std::max(1.0, pose_information.diagonal().maxCoeff());
  const M3D rotation_information =
      (Irr - Irt * (Itt + regularizer * M3D::Identity()).ldlt().solve(Irt.transpose())).eval();
  const M3D translation_information =
      (Itt - Irt.transpose() * (Irr + regularizer * M3D::Identity()).ldlt().solve(Irt)).eval();

  auto analyze = [&](const M3D &raw_information, M3D &projector,
                     double &min_eigenvalue, double &max_eigenvalue,
                     double &condition) -> bool
  {
    const M3D information = 0.5 * (raw_information + raw_information.transpose());
    Eigen::SelfAdjointEigenSolver<M3D> solver(information);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) return false;
    const V3D eigenvalues = solver.eigenvalues().cwiseMax(0.0);
    min_eigenvalue = eigenvalues[0];
    max_eigenvalue = eigenvalues[2];
    condition = max_eigenvalue / std::max(1e-12, min_eigenvalue);
    if (!(max_eigenvalue > 1e-12)) return false;

    V3D direction_weights = V3D::Ones();
    for (int i = 0; i < 3; ++i)
    {
      const double ratio = eigenvalues[i] / max_eigenvalue;
      if ((visual_observability_absolute_eigen_threshold > 0.0 &&
           eigenvalues[i] < visual_observability_absolute_eigen_threshold) ||
          (visual_observability_relative_eigen_threshold > 0.0 &&
           ratio < 0.25 * visual_observability_relative_eigen_threshold))
      {
        direction_weights[i] = 0.0;
        ++diagnostics.suppressed_directions;
      }
      else if (visual_observability_relative_eigen_threshold > 0.0 &&
               ratio < visual_observability_relative_eigen_threshold)
      {
        direction_weights[i] =
            std::sqrt(ratio / visual_observability_relative_eigen_threshold);
        ++diagnostics.suppressed_directions;
      }
    }
    projector = solver.eigenvectors() * direction_weights.asDiagonal() *
                solver.eigenvectors().transpose();
    return true;
  };

  M3D rotation_projector = M3D::Identity();
  M3D translation_projector = M3D::Identity();
  const bool finite_observability =
      analyze(rotation_information, rotation_projector,
              diagnostics.rotation_min_eigenvalue,
              diagnostics.rotation_max_eigenvalue,
              diagnostics.rotation_condition) &&
      analyze(translation_information, translation_projector,
              diagnostics.translation_min_eigenvalue,
              diagnostics.translation_max_eigenvalue,
              diagnostics.translation_condition);
  diagnostics.observability_pass = !visual_observability_gate_en || finite_observability;
  if (!diagnostics.observability_pass) return;
  if (visual_observability_gate_en)
  {
    jacobian.block(0, 0, jacobian.rows(), 3) *= rotation_projector;
    jacobian.block(0, 3, jacobian.rows(), 3) *= translation_projector;
  }

  const Eigen::MatrixXd jacobian_transpose = jacobian.transpose();
  MD(DIM_STATE, DIM_STATE) information = MD(DIM_STATE, DIM_STATE)::Zero();
  information.block(0, 0, measurement_columns, measurement_columns) =
      jacobian_transpose * jacobian;
  const double measurement_variance = std::max(img_point_cov, 1e-12);
  const MD(DIM_STATE, DIM_STATE) K1 =
      (information + (shadow_state.cov / measurement_variance).inverse()).inverse();
  const Eigen::VectorXd HTz = jacobian_transpose * residuals;
  const double total_nis =
      (residuals.squaredNorm() -
       HTz.dot(K1.block(0, 0, measurement_columns, measurement_columns) * HTz)) /
      measurement_variance;
  diagnostics.total_nis = std::max(0.0, total_nis);
  diagnostics.normalized_nis = diagnostics.total_nis / n_meas;
  diagnostics.nis_pass =
      visual_update_normalized_nis_max <= 0.0 ||
      (std::isfinite(diagnostics.normalized_nis) &&
       diagnostics.normalized_nis <= visual_update_normalized_nis_max);
  diagnostics.valid = std::isfinite(diagnostics.normalized_nis);
}

void VIOManager::logVisualAdaptiveCovarianceShadow()
{
  if (!visual_adaptive_covariance_shadow_en || current_visual_tracking_only_dry_run ||
      !timing_log_enable || timing_log_dir.empty())
    return;
  if (!visual_adaptive_covariance_shadow_file.is_open())
  {
    std::string dir = timing_log_dir;
    if (dir.back() != '/') dir += '/';
    visual_adaptive_covariance_shadow_file.open(
        dir + "visual_adaptive_covariance_shadow.csv", std::ios::out);
    if (!visual_adaptive_covariance_shadow_file.is_open()) return;
    visual_adaptive_covariance_shadow_file
        << "timestamp,frame_mode,evaluated,valid,pyramid_level,tracked_points,measurement_dof,"
           "min_measurement_pass,residual_rms,robust_residual_rms,observability_pass,"
           "observability_suppressed,rotation_min_eigenvalue,rotation_max_eigenvalue,"
           "rotation_condition,translation_min_eigenvalue,translation_max_eigenvalue,"
           "translation_condition,total_nis,normalized_nis,nis_pass,img_point_cov\n";
  }
  const auto &d = last_visual_adaptive_covariance_shadow;
  visual_adaptive_covariance_shadow_file << std::setprecision(12)
      << current_visual_time << ',' << current_visual_frame_mode << ','
      << static_cast<int>(d.evaluated) << ',' << static_cast<int>(d.valid) << ','
      << d.pyramid_level << ',' << d.tracked_points << ',' << d.measurement_dof << ','
      << static_cast<int>(d.min_measurement_pass) << ',' << d.residual_rms << ','
      << d.robust_residual_rms << ',' << static_cast<int>(d.observability_pass) << ','
      << d.suppressed_directions << ',' << d.rotation_min_eigenvalue << ','
      << d.rotation_max_eigenvalue << ',' << d.rotation_condition << ','
      << d.translation_min_eigenvalue << ',' << d.translation_max_eigenvalue << ','
      << d.translation_condition << ',' << d.total_nis << ',' << d.normalized_nis << ','
      << static_cast<int>(d.nis_pass) << ',' << img_point_cov << '\n';
  if (++visual_adaptive_covariance_shadow_pending_rows >= 100)
  {
    visual_adaptive_covariance_shadow_file.flush();
    visual_adaptive_covariance_shadow_pending_rows = 0;
  }
}

void VIOManager::recordHuberMeasurementInformation(const Eigen::MatrixXd &jacobian)
{
  last_visual_huber_pose_information_trace =
      jacobian.cols() >= 6 && jacobian.rows() > 0
          ? jacobian.leftCols(6).squaredNorm()
          : std::numeric_limits<double>::quiet_NaN();
}

double VIOManager::activeVisualObservabilityRelativeThreshold() const
{
  return current_visual_adaptive_covariance_relaxed_update
      ? visual_relaxed_observability_relative_eigen_threshold
      : visual_observability_relative_eigen_threshold;
}

bool VIOManager::applyPoseObservabilityGate(Eigen::MatrixXd &jacobian)
{
  if (!visual_observability_gate_en)
  {
    if (jacobian.cols() >= 6 && jacobian.rows() > 0)
    {
      last_visual_weighted_pose_information_trace = jacobian.leftCols(6).squaredNorm();
      last_visual_suppressed_pose_information_trace = last_visual_weighted_pose_information_trace;
    }
    return true;
  }
  if (jacobian.cols() < 6 || jacobian.rows() == 0) return false;

  const Eigen::Matrix<double, 6, 6> pose_information =
      jacobian.leftCols(6).transpose() * jacobian.leftCols(6);
  last_visual_weighted_pose_information_trace = pose_information.trace();
  last_visual_suppressed_pose_information_trace = pose_information.trace();
  last_visual_pose_observability = VisualPoseObservabilityDiagnostics();
  const M3D Irr = pose_information.block<3, 3>(0, 0);
  const M3D Irt = pose_information.block<3, 3>(0, 3);
  const M3D Itt = pose_information.block<3, 3>(3, 3);
  const double regularizer = 1e-9 * std::max(1.0, pose_information.diagonal().maxCoeff());
  const M3D rotation_information =
      (Irr - Irt * (Itt + regularizer * M3D::Identity()).ldlt().solve(Irt.transpose())).eval();
  const M3D translation_information =
      (Itt - Irt.transpose() * (Irr + regularizer * M3D::Identity()).ldlt().solve(Irt)).eval();

  auto analyze = [&](const M3D &raw_information, M3D &projector,
                     double &min_eigenvalue, double &max_eigenvalue,
                     double &condition, V3D &eigenvalues_out,
                     M3D &eigenvectors_out, V3D &direction_weights_out) -> bool
  {
    const M3D information = 0.5 * (raw_information + raw_information.transpose());
    Eigen::SelfAdjointEigenSolver<M3D> solver(information);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) return false;

    const V3D eigenvalues = solver.eigenvalues().cwiseMax(0.0);
    eigenvalues_out = eigenvalues;
    eigenvectors_out = solver.eigenvectors();
    min_eigenvalue = eigenvalues[0];
    max_eigenvalue = eigenvalues[2];
    condition = max_eigenvalue / std::max(1e-12, min_eigenvalue);
    if (!(max_eigenvalue > 1e-12)) return false;

    V3D direction_weights = V3D::Ones();
    const double relative_threshold = activeVisualObservabilityRelativeThreshold();
    const double absolute_threshold = visual_observability_absolute_eigen_threshold;
    for (int i = 0; i < 3; ++i)
    {
      const double ratio = eigenvalues[i] / max_eigenvalue;
      if ((absolute_threshold > 0.0 && eigenvalues[i] < absolute_threshold) ||
          (relative_threshold > 0.0 && ratio < 0.25 * relative_threshold))
      {
        direction_weights[i] = 0.0;
        ++last_visual_observability_suppressed_directions;
      }
      else if (relative_threshold > 0.0 && ratio < relative_threshold)
      {
        direction_weights[i] = std::sqrt(ratio / relative_threshold);
        ++last_visual_observability_suppressed_directions;
      }
    }
    projector = solver.eigenvectors() * direction_weights.asDiagonal() *
                solver.eigenvectors().transpose();
    direction_weights_out = direction_weights;
    return true;
  };

  M3D rotation_projector = M3D::Identity();
  M3D translation_projector = M3D::Identity();
  // ponytail: keep rotation and translation as separate 3D subspaces to avoid
  // mixing radians and metres; use calibrated whitening before any coupled 6D gate.
  if (!analyze(rotation_information, rotation_projector,
               last_visual_rotation_min_eigenvalue,
               last_visual_rotation_max_eigenvalue,
               last_visual_rotation_condition,
               last_visual_pose_observability.rotation_eigenvalues,
               last_visual_pose_observability.rotation_eigenvectors,
               last_visual_pose_observability.rotation_direction_weights) ||
      !analyze(translation_information, translation_projector,
               last_visual_translation_min_eigenvalue,
               last_visual_translation_max_eigenvalue,
               last_visual_translation_condition,
               last_visual_pose_observability.translation_eigenvalues,
               last_visual_pose_observability.translation_eigenvectors,
               last_visual_pose_observability.translation_direction_weights))
    return false;

  last_visual_pose_observability.valid = true;
  jacobian.block(0, 0, jacobian.rows(), 3) *= rotation_projector;
  jacobian.block(0, 3, jacobian.rows(), 3) *= translation_projector;
  last_visual_suppressed_pose_information_trace = jacobian.leftCols(6).squaredNorm();
  return true;
}

void VIOManager::logVisualDelta(double timestamp, int tracked_point_count,
                                double image_saturated_fraction,
                                double image_tile_saturated_fraction,
                                double image_contrast,
                                const std::string &skip_reason,
                                const StatesGroup &before,
                                const StatesGroup &attempted,
                                double visual_total_nis, bool accepted)
{
  const V3D delta_position = attempted.pos_end - before.pos_end;
  const M3D relative_rotation = before.rot_end.transpose() * attempted.rot_end;
  const V3D delta_rotation = Log(relative_rotation);
  const V3D delta_velocity = attempted.vel_end - before.vel_end;
  const V3D delta_acc_bias = attempted.bias_a - before.bias_a;
  const V3D delta_gyro_bias = attempted.bias_g - before.bias_g;
  const double covariance_max_change =
      (attempted.cov - before.cov).cwiseAbs().maxCoeff();
  std::ostringstream oss;
  oss << std::setprecision(9)
      << "[VIO_DELTA] timestamp=" << timestamp
      << " tracked_point_count=" << tracked_point_count
      << " measurement_dof=" << last_visual_measurement_dof
      << " image_saturated_fraction=" << image_saturated_fraction
      << " image_tile_saturated_fraction=" << image_tile_saturated_fraction
      << " image_contrast=" << image_contrast
      << " skip_reason=" << (skip_reason.empty() ? "none" : skip_reason)
      << " before_position=(" << before.pos_end.transpose() << ")"
      << " candidate_position=(" << attempted.pos_end.transpose() << ")"
      << " before_velocity=(" << before.vel_end.transpose() << ")"
      << " candidate_velocity=(" << attempted.vel_end.transpose() << ")"
      << " delta_position=(" << delta_position.transpose() << ")"
      << " delta_rotation=(" << delta_rotation.transpose() << ")"
      << " delta_velocity=(" << delta_velocity.transpose() << ")"
      << " delta_acc_bias=(" << delta_acc_bias.transpose() << ")"
      << " delta_gyro_bias=(" << delta_gyro_bias.transpose() << ")"
      << " covariance_max_change=" << covariance_max_change
      << " total_nis=" << visual_total_nis
      << " normalized_nis=" << last_visual_normalized_nis
      << " candidate_patches=" << last_visual_candidate_patches
      << " patch_quality_rejected=" << last_visual_patch_quality_rejects
      << " ncc_rejected=" << last_visual_ncc_rejects
      << " photometric_rejected=" << last_visual_photometric_rejects
      << " rotation_min_eigenvalue=" << last_visual_rotation_min_eigenvalue
      << " rotation_max_eigenvalue=" << last_visual_rotation_max_eigenvalue
      << " rotation_condition=" << last_visual_rotation_condition
      << " translation_min_eigenvalue=" << last_visual_translation_min_eigenvalue
      << " translation_max_eigenvalue=" << last_visual_translation_max_eigenvalue
      << " translation_condition=" << last_visual_translation_condition
      << " observability_suppressed=" << last_visual_observability_suppressed_directions
      << " accepted=" << static_cast<int>(accepted);
  if ((frame_count % std::max(1, diagnostics_console_interval_frames)) == 0)
  {
    std::cout << oss.str() << std::endl;
  }
  appendTimingLogLines({oss.str()});
}

void VIOManager::resetGrid()
{
  fill(grid_num.begin(), grid_num.end(), TYPE_UNKNOWN);
  fill(map_index.begin(), map_index.end(), 0);
  fill(map_dist.begin(), map_dist.end(), 10000.0f);
  fill(update_flag.begin(), update_flag.end(), 0);
  fill(scan_value.begin(), scan_value.end(), 0.0f);

  retrieve_voxel_points.clear();
  retrieve_voxel_points.resize(length);
  retrieve_voxel_from_fov_fallback.assign(length, 0);

  append_voxel_points.clear();
  append_voxel_points.resize(length);

  total_points = 0;
}

// void VIOManager::resetRvizDisplay()
// {
  // sub_map_ray.clear();
  // sub_map_ray_fov.clear();
  // visual_sub_map_cur.clear();
  // visual_converged_point.clear();
  // map_cur_frame.clear();
  // sample_points.clear();
// }

void VIOManager::computeProjectionJacobian(V3D p, MD(2, 3) & J)
{
  if (cam == nullptr || !p.allFinite())
  {
    J.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  const double step = std::cbrt(std::numeric_limits<double>::epsilon()) *
      p.cwiseAbs().maxCoeff();
  if (!(step > 0.0) || !std::isfinite(step))
  {
    J.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  // ponytail: AbstractCamera has no Jacobian API. Six projections per feature
  // keep every camera model consistent; replace with a model-native API if added.
  // Do not pixel-snap perturbations: that would differentiate quantization.
  for (int axis = 0; axis < 3; ++axis)
  {
    V3D plus = p, minus = p;
    plus[axis] += step;
    minus[axis] -= step;
    J.col(axis) = (cam->world2cam(plus) - cam->world2cam(minus)) / (2.0 * step);
  }
}

void VIOManager::getImagePatch(cv::Mat img, V2D pc, float *patch_tmp, int level)
{
  pc = snapPixelForDeterminism(pc);
  const float u_ref = pc[0];
  const float v_ref = pc[1];
  const int scale = (1 << level);
  const int img_step = static_cast<int>(img.step);
  const int u_ref_i = floorf(pc[0] / scale) * scale;
  const int v_ref_i = floorf(pc[1] / scale) * scale;
  const int patch_offset = patch_size_total * level;
  if (!isPatchBilinearInsideImage(u_ref_i, v_ref_i, scale, img.cols, img.rows, patch_size, patch_size_half))
  {
    std::fill(patch_tmp + patch_offset, patch_tmp + patch_offset + patch_size_total, 0.0f);
    return;
  }
  const float subpix_u_ref = (u_ref - u_ref_i) / scale;
  const float subpix_v_ref = (v_ref - v_ref_i) / scale;
  const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
  const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
  const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
  const float w_ref_br = subpix_u_ref * subpix_v_ref;
  for (int x = 0; x < patch_size; x++)
  {
    uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i - patch_size_half * scale + x * scale) * img_step + (u_ref_i - patch_size_half * scale);
    for (int y = 0; y < patch_size; y++, img_ptr += scale)
    {
      patch_tmp[patch_offset + x * patch_size + y] =
          w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] + w_ref_bl * img_ptr[scale * img_step] + w_ref_br * img_ptr[scale * img_step + scale];
    }
  }
}

bool VIOManager::getVisualVoxelLocation(const V3D &point, VOXEL_LOCATION &location) const
{
  if (!point.allFinite() || !std::isfinite(visual_voxel_size) || visual_voxel_size <= 1e-6)
    return false;
  int64_t indices[3];
  for (int axis = 0; axis < 3; ++axis)
  {
    const double index = std::floor(point[axis] / visual_voxel_size);
    // The positive int64 limit rounds up in double, so it is exclusive.
    const double minimum = static_cast<double>(std::numeric_limits<int64_t>::min());
    if (!std::isfinite(index) || index < minimum || index >= -minimum) return false;
    indices[axis] = static_cast<int64_t>(index);
  }
  location = VOXEL_LOCATION(indices[0], indices[1], indices[2]);
  return true;
}

bool VIOManager::insertPointIntoVoxelMap(VisualPoint *pt_new)
{
  if (pt_new == nullptr)
  {
    last_visual_map_insert_reject_invalid++;
    return false;
  }

  if (visual_voxel_size <= 1e-6)
  {
    last_visual_map_insert_reject_invalid++;
    delete pt_new;
    return false;
  }

  V3D pt_w(pt_new->pos_[0], pt_new->pos_[1], pt_new->pos_[2]);
  if (!std::isfinite(pt_w[0]) || !std::isfinite(pt_w[1]) || !std::isfinite(pt_w[2]))
  {
    last_visual_map_insert_reject_invalid++;
    delete pt_new;
    return false;
  }

  VOXEL_LOCATION position;
  if (!getVisualVoxelLocation(pt_w, position))
  {
    last_visual_map_insert_reject_invalid++;
    delete pt_new;
    return false;
  }
  auto iter = feat_map.find(position);
  if (iter != feat_map.end())
  {
    std::vector<VisualPoint *> &pts = iter->second->voxel_points;
    if (visual_map_max_points_per_voxel > 0 &&
        pts.size() >= static_cast<size_t>(visual_map_max_points_per_voxel))
    {
      if (!eraseOldestVisualPointFromVoxel(iter->second, true) ||
          pts.size() >= static_cast<size_t>(visual_map_max_points_per_voxel))
      {
        last_visual_map_insert_reject_voxel_full++;
        delete pt_new;
        return false;
      }
    }
    pts.push_back(pt_new);
    iter->second->count = pts.size();
    return true;
  }
  else
  {
    VOXEL_POINTS *ot = new VOXEL_POINTS(0);
    ot->voxel_points.push_back(pt_new);
    ot->count = ot->voxel_points.size();
    feat_map[position] = ot;
    return true;
  }
}

size_t VIOManager::getVisualPointCount() const
{
  size_t total = 0;
  for (const auto &kv : feat_map)
  {
    if (kv.second != nullptr) total += kv.second->voxel_points.size();
  }
  return total;
}

void VIOManager::refreshProtectedVisualPointSet()
{
  protected_visual_points_.clear();
  if (visual_submap == nullptr) return;
  protected_visual_points_.reserve(visual_submap->voxel_points.size());
  for (const VisualPoint *pt : visual_submap->voxel_points)
  {
    if (pt != nullptr) protected_visual_points_.insert(pt);
  }
}

bool VIOManager::isVisualPointProtected(const VisualPoint *pt) const
{
  if (pt == nullptr) return false;
  return protected_visual_points_.find(pt) != protected_visual_points_.end();
}

int VIOManager::getVisualPointOldestFrameId(const VisualPoint *pt) const
{
  if (pt == nullptr) return std::numeric_limits<int>::max();

  int oldest = std::numeric_limits<int>::max();
  for (const Feature *ftr : pt->obs_)
  {
    if (ftr != nullptr && ftr->id_ >= 0) oldest = std::min(oldest, ftr->id_);
  }
  return oldest;
}

bool VIOManager::eraseOldestVisualPointFromVoxel(VOXEL_POINTS *voxel, bool protect_current_submap)
{
  if (voxel == nullptr || voxel->voxel_points.empty()) return false;

  size_t best_idx = voxel->voxel_points.size();
  int best_frame_id = std::numeric_limits<int>::max();
  for (size_t i = 0; i < voxel->voxel_points.size(); ++i)
  {
    VisualPoint *pt = voxel->voxel_points[i];
    if (pt == nullptr) continue;
    if (protect_current_submap && isVisualPointProtected(pt)) continue;

    const int frame_id = getVisualPointOldestFrameId(pt);
    if (best_idx == voxel->voxel_points.size() || frame_id < best_frame_id)
    {
      best_idx = i;
      best_frame_id = frame_id;
    }
  }

  if (best_idx == voxel->voxel_points.size()) return false;

  delete voxel->voxel_points[best_idx];
  voxel->voxel_points.erase(voxel->voxel_points.begin() + best_idx);
  voxel->count = voxel->voxel_points.size();
  last_visual_map_evicted_points++;
  return true;
}

size_t VIOManager::pruneOldestVisualPointsTo(size_t target_points, bool protect_current_submap)
{
  const size_t total_points = getVisualPointCount();
  if (total_points <= target_points) return 0;

  const size_t wanted_remove = total_points - target_points;
  struct PointCandidate
  {
    int frame_id;
    VOXEL_LOCATION key;
    VisualPoint *point;
  };

  std::vector<PointCandidate> candidates;
  candidates.reserve(total_points);
  for (const auto &kv : feat_map)
  {
    VOXEL_POINTS *voxel = kv.second;
    if (voxel == nullptr) continue;

    for (VisualPoint *pt : voxel->voxel_points)
    {
      if (pt == nullptr) continue;
      if (protect_current_submap && isVisualPointProtected(pt)) continue;
      candidates.push_back({getVisualPointOldestFrameId(pt), kv.first, pt});
    }
  }

  if (candidates.empty()) return 0;

  std::sort(candidates.begin(), candidates.end(),
            [](const PointCandidate &a, const PointCandidate &b)
            {
              if (a.frame_id != b.frame_id) return a.frame_id < b.frame_id;
              if (voxelLocationLess(a.key, b.key)) return true;
              if (voxelLocationLess(b.key, a.key)) return false;
              return a.point < b.point;
            });

  const size_t remove_count = std::min(wanted_remove, candidates.size());
  std::unordered_set<VisualPoint *> points_to_delete;
  points_to_delete.reserve(remove_count * 2 + 1);
  for (size_t i = 0; i < remove_count; ++i)
  {
    points_to_delete.insert(candidates[i].point);
  }

  size_t removed_points = 0;
  size_t removed_voxels = 0;
  for (auto it = feat_map.begin(); it != feat_map.end();)
  {
    VOXEL_POINTS *voxel = it->second;
    if (voxel == nullptr)
    {
      it = feat_map.erase(it);
      ++removed_voxels;
      continue;
    }

    auto &pts = voxel->voxel_points;
    for (auto pt_it = pts.begin(); pt_it != pts.end();)
    {
      VisualPoint *pt = *pt_it;
      if (pt != nullptr && points_to_delete.find(pt) != points_to_delete.end())
      {
        delete pt;
        pt_it = pts.erase(pt_it);
        ++removed_points;
      }
      else
      {
        ++pt_it;
      }
    }

    voxel->count = pts.size();
    if (pts.empty())
    {
      delete voxel;
      it = feat_map.erase(it);
      ++removed_voxels;
    }
    else
    {
      ++it;
    }
  }

  last_visual_map_evicted_points += static_cast<int>(removed_points);
  last_visual_map_evicted_voxels += static_cast<int>(removed_voxels);
  return removed_points;
}

size_t VIOManager::pruneOldestVisualVoxelsTo(size_t target_voxels, bool protect_current_submap)
{
  if (feat_map.size() <= target_voxels) return 0;

  const size_t wanted_remove = feat_map.size() - target_voxels;
  struct VoxelCandidate
  {
    int frame_id;
    VOXEL_LOCATION key;
  };

  std::vector<VoxelCandidate> candidates;
  candidates.reserve(feat_map.size());
  for (const auto &kv : feat_map)
  {
    VOXEL_POINTS *voxel = kv.second;
    if (voxel == nullptr)
    {
      candidates.push_back({std::numeric_limits<int>::max(), kv.first});
      continue;
    }

    bool has_protected = false;
    int oldest_id = std::numeric_limits<int>::max();
    for (VisualPoint *pt : voxel->voxel_points)
    {
      if (pt == nullptr) continue;
      if (protect_current_submap && isVisualPointProtected(pt))
      {
        has_protected = true;
        break;
      }
      oldest_id = std::min(oldest_id, getVisualPointOldestFrameId(pt));
    }
    if (has_protected) continue;
    candidates.push_back({oldest_id, kv.first});
  }

  if (candidates.empty()) return 0;

  std::sort(candidates.begin(), candidates.end(),
            [](const VoxelCandidate &a, const VoxelCandidate &b)
            {
              if (a.frame_id != b.frame_id) return a.frame_id < b.frame_id;
              return voxelLocationLess(a.key, b.key);
            });

  size_t removed_points = 0;
  size_t removed_voxels = 0;
  for (size_t i = 0; i < candidates.size() && removed_voxels < wanted_remove; ++i)
  {
    auto it = feat_map.find(candidates[i].key);
    if (it == feat_map.end()) continue;

    VOXEL_POINTS *voxel = it->second;
    if (voxel != nullptr)
    {
      removed_points += voxel->voxel_points.size();
      delete voxel;
    }
    feat_map.erase(it);
    ++removed_voxels;
  }

  last_visual_map_evicted_points += static_cast<int>(removed_points);
  last_visual_map_evicted_voxels += static_cast<int>(removed_voxels);
  return removed_points;
}

void VIOManager::pruneVisualMap()
{
  if (!visual_map_prune_en || feat_map.empty()) return;

  size_t removed_points = 0;
  size_t removed_voxels = 0;

  if (visual_map_max_points_per_voxel > 0)
  {
    for (auto &kv : feat_map)
    {
      VOXEL_POINTS *voxel = kv.second;
      if (voxel == nullptr) continue;
      auto &pts = voxel->voxel_points;
      while (pts.size() > static_cast<size_t>(visual_map_max_points_per_voxel))
      {
        if (!eraseOldestVisualPointFromVoxel(voxel, true)) break;
        ++removed_points;
      }
      voxel->count = pts.size();
    }
  }

  size_t total_points = getVisualPointCount();
  const bool over_voxel_limit = visual_map_max_voxels > 0 && feat_map.size() > static_cast<size_t>(visual_map_max_voxels);
  const bool over_point_limit = visual_map_max_total_points > 0 && total_points > static_cast<size_t>(visual_map_max_total_points);
  if (!over_voxel_limit && !over_point_limit)
  {
    if (removed_points > 0)
    {
      printf("[ VIO ] Prune visual map: remove %zu points, voxels=%zu, points=%zu\n", removed_points, feat_map.size(), total_points);
    }
    return;
  }

  if (over_point_limit)
  {
    const size_t before_points = total_points;
    const size_t before_voxels = feat_map.size();
    pruneOldestVisualPointsTo(static_cast<size_t>(visual_map_max_total_points), true);
    total_points = getVisualPointCount();
    if (before_points >= total_points) removed_points += before_points - total_points;
    if (before_voxels >= feat_map.size()) removed_voxels += before_voxels - feat_map.size();
  }

  if (visual_map_max_voxels > 0 && feat_map.size() > static_cast<size_t>(visual_map_max_voxels))
  {
    const size_t before_points = total_points;
    const size_t before_voxels = feat_map.size();
    pruneOldestVisualVoxelsTo(static_cast<size_t>(visual_map_max_voxels), true);
    total_points = getVisualPointCount();
    if (before_points >= total_points) removed_points += before_points - total_points;
    if (before_voxels >= feat_map.size()) removed_voxels += before_voxels - feat_map.size();
  }

  if (removed_points > 0 || removed_voxels > 0)
  {
    printf("[ VIO ] Prune visual map: remove %zu points, %zu voxels, remain voxels=%zu, remain points=%zu\n",
           removed_points, removed_voxels, feat_map.size(), total_points);
  }
}

bool VIOManager::planeWarpFootprintVisible(const vk::AbstractCamera &camera, const V2D &pixel,
    const V3D &point, const V3D &normal, const SE3 &transform, const Matrix2d &affine,
    int search_level, int pyramid_levels, int half_patch)
{
  if (!pixel.allFinite() || !point.allFinite() || !normal.allFinite() || point.z() <= 0 ||
      !(transform * point).allFinite() || (transform * point).z() <= 0 ||
      !affine.allFinite() || !std::isfinite(affine.determinant()) || affine.determinant() == 0 ||
      search_level < 0 || pyramid_levels < 1 || half_patch < 1 || search_level + pyramid_levels >= 30)
    return false;
  const Matrix2d inverse = affine.inverse();
  if (!inverse.allFinite()) return false;
  const double distance = normal.dot(point);
  // A finite homography can still project intersections behind either camera.
  // Check the actual warped footprint, including its center, before reading pixels.
  for (int level = 0; level < pyramid_levels; ++level)
    for (int y : {-half_patch, 0, half_patch - 1})
      for (int x : {-half_patch, 0, half_patch - 1})
      {
        const V2D reference_pixel = pixel + inverse * V2D(x, y) * (1 << (search_level + level));
        if (!reference_pixel.allFinite()) return false;
        const V3D ray = camera.cam2world(reference_pixel);
        const double denominator = normal.dot(ray);
        if (!ray.allFinite() || !std::isfinite(denominator) || denominator == 0) return false;
        const V3D intersection = ray * (distance / denominator);
        const V3D current = transform * intersection;
        if (!intersection.allFinite() || !current.allFinite() || intersection.z() <= 0 || current.z() <= 0)
          return false;
      }
  return true;
}

void VIOManager::getWarpMatrixAffineHomography(const vk::AbstractCamera &cam, const V2D &px_ref, const V3D &xyz_ref, const V3D &normal_ref,
                                                  const SE3 &T_cur_ref, const int level_ref, Matrix2d &A_cur_ref)
{
  // create homography matrix
  const V3D t = T_cur_ref.inverse().translation();
  const Eigen::Matrix3d H_cur_ref =
      T_cur_ref.rotation_matrix() * (normal_ref.dot(xyz_ref) * Eigen::Matrix3d::Identity() - t * normal_ref.transpose());
  // Compute affine warp matrix A_ref_cur using homography projection
  const int kHalfPatchSize = 4;
  V3D f_du_ref(cam.cam2world(px_ref + Eigen::Vector2d(kHalfPatchSize, 0) * (1 << level_ref)));
  V3D f_dv_ref(cam.cam2world(px_ref + Eigen::Vector2d(0, kHalfPatchSize) * (1 << level_ref)));
  //   f_du_ref = f_du_ref/f_du_ref[2];
  //   f_dv_ref = f_dv_ref/f_dv_ref[2];
  const V3D f_cur(H_cur_ref * xyz_ref);
  const V3D f_du_cur = H_cur_ref * f_du_ref;
  const V3D f_dv_cur = H_cur_ref * f_dv_ref;
  V2D px_cur = snapPixelForDeterminism(cam.world2cam(f_cur));
  V2D px_du_cur = snapPixelForDeterminism(cam.world2cam(f_du_cur));
  V2D px_dv_cur = snapPixelForDeterminism(cam.world2cam(f_dv_cur));
  A_cur_ref.col(0) = (px_du_cur - px_cur) / kHalfPatchSize;
  A_cur_ref.col(1) = (px_dv_cur - px_cur) / kHalfPatchSize;
}

void VIOManager::getWarpMatrixAffine(const vk::AbstractCamera &cam, const Vector2d &px_ref, const Vector3d &f_ref, const double depth_ref,
                                        const SE3 &T_cur_ref, const int level_ref, const int pyramid_level, const int halfpatch_size,
                                        Matrix2d &A_cur_ref)
{
  // Compute affine warp matrix A_ref_cur
  const Vector3d xyz_ref(f_ref * depth_ref);
  Vector3d xyz_du_ref(cam.cam2world(px_ref + Vector2d(halfpatch_size, 0) * (1 << level_ref) * (1 << pyramid_level)));
  Vector3d xyz_dv_ref(cam.cam2world(px_ref + Vector2d(0, halfpatch_size) * (1 << level_ref) * (1 << pyramid_level)));
  xyz_du_ref *= xyz_ref[2] / xyz_du_ref[2];
  xyz_dv_ref *= xyz_ref[2] / xyz_dv_ref[2];
  const Vector2d px_cur = snapPixelForDeterminism(cam.world2cam(T_cur_ref * (xyz_ref)));
  const Vector2d px_du = snapPixelForDeterminism(cam.world2cam(T_cur_ref * (xyz_du_ref)));
  const Vector2d px_dv = snapPixelForDeterminism(cam.world2cam(T_cur_ref * (xyz_dv_ref)));
  A_cur_ref.col(0) = (px_du - px_cur) / halfpatch_size;
  A_cur_ref.col(1) = (px_dv - px_cur) / halfpatch_size;
}

bool VIOManager::warpAffine(const Matrix2d &A_cur_ref, const cv::Mat &img_ref, const Vector2d &px_ref, const int level_ref, const int search_level,
                               const int pyramid_level, const int halfpatch_size, float *patch)
{
  (void)level_ref;
  last_warp_reject_reason = WarpRejectReason::None;
  const auto reject = [&](WarpRejectReason reason)
  {
    last_warp_reject_reason = reason;
    switch (reason)
    {
      case WarpRejectReason::InvalidImage: ++last_visual_warp_invalid_image_rejects; break;
      case WarpRejectReason::NonfiniteMatrix: ++last_visual_warp_nonfinite_matrix_rejects; break;
      case WarpRejectReason::NonfiniteCoordinate: ++last_visual_warp_nonfinite_coordinate_rejects; break;
      case WarpRejectReason::OutOfBounds: ++last_visual_warp_oob_rejects; break;
      case WarpRejectReason::None: break;
    }
    return false;
  };

  const int patch_size = halfpatch_size * 2;
  if (patch == nullptr || patch_size <= 0 || patch_size_total < patch_size * patch_size ||
      pyramid_level < 0 || search_level < 0 || pyramid_level >= 30 || search_level >= 30 ||
      img_ref.empty() || img_ref.type() != CV_8UC1 || img_ref.rows < 2 || img_ref.cols < 2 ||
      img_ref.step[0] < static_cast<size_t>(img_ref.cols) ||
      img_ref.step[0] > static_cast<size_t>(std::numeric_limits<int>::max()))
    return reject(WarpRejectReason::InvalidImage);
  if (!A_cur_ref.allFinite()) return reject(WarpRejectReason::NonfiniteMatrix);
  const Matrix2f A_ref_cur = A_cur_ref.inverse().cast<float>();
  if (!A_ref_cur.allFinite()) return reject(WarpRejectReason::NonfiniteMatrix);
  if (!px_ref.allFinite()) return reject(WarpRejectReason::NonfiniteCoordinate);

  const auto transformedPixel = [&](int x, int y, Vector2f &px)
  {
    Vector2f px_patch(x - halfpatch_size, y - halfpatch_size);
    px_patch *= (1 << search_level);
    px_patch *= (1 << pyramid_level);
    const Vector2f raw_px = A_ref_cur * px_patch + px_ref.cast<float>();
    if (!raw_px.allFinite()) return WarpRejectReason::NonfiniteCoordinate;
    px = snapPixelForDeterminism(raw_px.cast<double>()).cast<float>();
    if (!px.allFinite()) return WarpRejectReason::NonfiniteCoordinate;
    // interpolateMat_8u reads floor(x/y) and the +1 neighbor in each axis.
    if (px[0] < 0 || px[1] < 0 || px[0] >= img_ref.cols - 1 || px[1] >= img_ref.rows - 1)
      return WarpRejectReason::OutOfBounds;
    return WarpRejectReason::None;
  };

  // An affine coordinate reaches each axis extremum at a patch corner. Validate
  // all four before the first unchecked bilinear read so a rejected patch never
  // leaves partially initialized data behind.
  for (int y : {0, patch_size - 1})
    for (int x : {0, patch_size - 1})
    {
      Vector2f px;
      const WarpRejectReason reason = transformedPixel(x, y, px);
      if (reason != WarpRejectReason::None) return reject(reason);
    }

  for (int y = 0; y < patch_size; ++y)
  {
    for (int x = 0; x < patch_size; ++x)
    {
      Vector2f px;
      const WarpRejectReason reason = transformedPixel(x, y, px);
      if (reason != WarpRejectReason::None) return reject(reason);
      patch[patch_size_total * pyramid_level + y * patch_size + x] =
          static_cast<float>(vk::interpolateMat_8u(img_ref, px[0], px[1]));
    }
  }
  return true;
}

int VIOManager::getBestSearchLevel(const Matrix2d &A_cur_ref, const int max_level)
{
  // Compute patch level in other image
  int search_level = 0;
  double D = A_cur_ref.determinant();
  while (D > 3.0 && search_level < max_level)
  {
    search_level += 1;
    D *= 0.25;
  }
  return search_level;
}

double VIOManager::calculateNCC(float *ref_patch, float *cur_patch, int patch_size)
{
  double sum_ref = std::accumulate(ref_patch, ref_patch + patch_size, 0.0);
  double mean_ref = sum_ref / patch_size;

  double sum_cur = std::accumulate(cur_patch, cur_patch + patch_size, 0.0);
  double mean_curr = sum_cur / patch_size;

  double numerator = 0, demoniator1 = 0, demoniator2 = 0;
  for (int i = 0; i < patch_size; i++)
  {
    double n = (ref_patch[i] - mean_ref) * (cur_patch[i] - mean_curr);
    numerator += n;
    demoniator1 += (ref_patch[i] - mean_ref) * (ref_patch[i] - mean_ref);
    demoniator2 += (cur_patch[i] - mean_curr) * (cur_patch[i] - mean_curr);
  }
  return numerator / sqrt(demoniator1 * demoniator2 + 1e-10);
}

void VIOManager::retrieveFromVisualSparseMap(cv::Mat img, vector<pointWithVar> &pg, const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map)
{
  last_visual_map_points_at_retrieve = getVisualPointCount();
  last_visual_map_voxels_at_retrieve = feat_map.size();
  last_visual_projected_candidates = 0;
  last_visual_inside_image_candidates = 0;
  last_visual_good_tile_candidates = 0;
  last_visual_grid_candidates = 0;
  last_visual_fov_fallback_added_grid_candidates = 0;
  visual_submap->reset();
  if (feat_map.size() <= 0) return;
  double ts0 = omp_get_wtime();

  std::vector<double> global_all_distance;
  std::vector<double> global_view_distance;
  std::vector<double> spatial_all_distance;
  std::vector<double> spatial_view_distance;
  std::vector<double> global_view_abs_cos;
  std::vector<double> spatial_view_abs_cos;
  std::vector<double> global_view_reference_age;
  std::vector<double> spatial_view_reference_age;
  std::vector<double> global_view_last_seen_age;
  std::vector<double> spatial_view_last_seen_age;
  std::vector<double> global_view_observation_count;
  std::vector<double> spatial_view_observation_count;

  // pg_down->reserve(feat_map.size());
  // downSizeFilter.setInputCloud(pg);
  // downSizeFilter.filter(*pg_down);

  // resetRvizDisplay();
  // Controls whether to include the visual submap from the previous frame.
  sub_feat_map.clear();

  float voxel_size = 0.5;

  if (!normal_en) warp_map.clear();

  cv::Mat depth_img = cv::Mat::zeros(height, width, CV_32FC1);
  float *it = (float *)depth_img.data;

  // float it[height * width] = {0.0};

  // double t_insert, t_depth, t_position;
  // t_insert=t_depth=t_position=0;

  int loc_xyz[3];

  // printf("A0. initial depthmap: %.6lf \n", omp_get_wtime() - ts0);
  // double ts1 = omp_get_wtime();

  // printf("pg size: %zu \n", pg.size());

  for (int i = 0; i < pg.size(); i++)
  {
    // double t0 = omp_get_wtime();

    V3D pt_w = pg[i].point_w;

    VOXEL_LOCATION position;
    if (!getVisualVoxelLocation(pt_w, position)) continue;

    // t_position += omp_get_wtime()-t0;
    // double t1 = omp_get_wtime();

    auto iter = sub_feat_map.find(position);
    if (iter == sub_feat_map.end()) { sub_feat_map[position] = 0; }
    else { iter->second = 0; }

    // t_insert += omp_get_wtime()-t1;
    // double t2 = omp_get_wtime();

    V3D pt_c(new_frame_->w2f(pt_w));

    if (pt_c[2] > 0)
    {
      V2D px;
      // px[0] = fx * pt_c[0]/pt_c[2] + cx;
      // px[1] = fy * pt_c[1]/pt_c[2]+ cy;
      px = snapPixelForDeterminism(new_frame_->cam_->world2cam(pt_c));

      if (new_frame_->cam_->isInFrame(px.cast<int>(), border))
      {
        // cv::circle(img_cp, cv::Point2f(px[0], px[1]), 3, cv::Scalar(0, 0, 255), -1, 8);
        float depth = pt_c[2];
        int col = int(px[0]);
        int row = int(px[1]);
        it[width * row + col] = depth;
      }
    }
    // t_depth += omp_get_wtime()-t2;
  }

  if (visual_map_supply_diagnostics_en)
  {
    global_all_distance.reserve(last_visual_map_points_at_retrieve);
    std::vector<uint8_t> occupied_global_grids(length, 0);
    for (const auto &entry : feat_map)
    {
      if (entry.second == nullptr) continue;
      for (const VisualPoint *pt : entry.second->voxel_points)
      {
        if (pt == nullptr || pt->obs_.empty()) continue;
        const V3D point_camera = new_frame_->w2f(pt->pos_);
        const double distance = point_camera.norm();
        if (std::isfinite(distance)) global_all_distance.push_back(distance);
        if (point_camera[2] <= 0.0) continue;
        ++last_visual_map_supply.global_in_front;

        const V2D pixel = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
        if (!new_frame_->cam_->isInFrame(pixel.cast<int>(), 0)) continue;
        ++last_visual_map_supply.global_inside_image;
        if (!new_frame_->cam_->isInFrame(pixel.cast<int>(), border)) continue;
        ++last_visual_map_supply.global_border_valid;
        if (!isPixelInUsableTile(pixel)) continue;
        ++last_visual_map_supply.global_usable_tile;

        if (std::isfinite(distance)) global_view_distance.push_back(distance);
        const V3D normal_camera = new_frame_->T_f_w_.rotation_matrix() * pt->normal_;
        if (distance > 1e-9 && normal_camera.norm() > 1e-9)
        {
          const double abs_cos = std::fabs(point_camera.normalized().dot(normal_camera.normalized()));
          if (std::isfinite(abs_cos)) global_view_abs_cos.push_back(abs_cos);
        }
        if (pt->ref_patch != nullptr && pt->ref_patch->id_ >= 0)
          global_view_reference_age.push_back(std::max(0, new_frame_->id_ - pt->ref_patch->id_));
        int newest_frame_id = -1;
        for (const Feature *observation : pt->obs_)
          if (observation != nullptr) newest_frame_id = std::max(newest_frame_id, observation->id_);
        if (newest_frame_id >= 0)
          global_view_last_seen_age.push_back(std::max(0, new_frame_->id_ - newest_frame_id));
        global_view_observation_count.push_back(pt->obs_.size());

        const int grid_index = static_cast<int>(pixel[1] / grid_size) * grid_n_width +
                               static_cast<int>(pixel[0] / grid_size);
        if (grid_index >= 0 && grid_index < length) occupied_global_grids[grid_index] = 1;
      }
    }
    last_visual_map_supply.global_grid_cells =
        std::accumulate(occupied_global_grids.begin(), occupied_global_grids.end(), 0);
  }

  // imshow("depth_img", depth_img);
  // printf("A1: %.6lf \n", omp_get_wtime() - ts1);
  // printf("A11. calculate pt position: %.6lf \n", t_position);
  // printf("A12. sub_postion.insert(position): %.6lf \n", t_insert);
  // printf("A13. generate depth map: %.6lf \n", t_depth);
  // printf("A. projection: %.6lf \n", omp_get_wtime() - ts0);

  // double t1 = omp_get_wtime();
  vector<VOXEL_LOCATION> DeleteKeyList;
  vector<VOXEL_LOCATION> ordered_sub_keys;
  ordered_sub_keys.reserve(sub_feat_map.size());
  for (const auto &iter : sub_feat_map) ordered_sub_keys.push_back(iter.first);
  if (deterministic_visual_voxel_key_sort_en)
  {
    std::sort(ordered_sub_keys.begin(), ordered_sub_keys.end(), voxelLocationLess);
  }

  for (const auto &position : ordered_sub_keys)
  {

    // double t4 = omp_get_wtime();
    auto corre_voxel = feat_map.find(position);
    // double t5 = omp_get_wtime();

    if (corre_voxel != feat_map.end())
    {
      if (visual_map_supply_diagnostics_en) ++last_visual_map_supply.spatial_voxels;
      bool voxel_in_fov = false;
      std::vector<VisualPoint *> &voxel_points = corre_voxel->second->voxel_points;
      int voxel_num = voxel_points.size();

      for (int i = 0; i < voxel_num; i++)
      {
        VisualPoint *pt = voxel_points[i];
        if (pt == nullptr) continue;
        if (pt->obs_.size() == 0) continue;

        V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt->normal_);
        V3D dir(new_frame_->T_f_w_ * pt->pos_);
        if (visual_map_supply_diagnostics_en)
        {
          ++last_visual_map_supply.spatial_map_points;
          const double distance = dir.norm();
          if (std::isfinite(distance)) spatial_all_distance.push_back(distance);
        }
        if (dir[2] < 0) continue;
        ++last_visual_projected_candidates;
        if (visual_map_supply_diagnostics_en) ++last_visual_map_supply.spatial_in_front;
        // dir.normalize();
        // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 70 degree  0.17 80 degree 0.08 85 degree

        V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
        if (visual_map_supply_diagnostics_en && new_frame_->cam_->isInFrame(pc.cast<int>(), 0))
          ++last_visual_map_supply.spatial_inside_image;
        if (new_frame_->cam_->isInFrame(pc.cast<int>(), border))
        {
          ++last_visual_inside_image_candidates;
          if (visual_map_supply_diagnostics_en) ++last_visual_map_supply.spatial_border_valid;
          if (!isPixelInUsableTile(pc)) continue;
          ++last_visual_good_tile_candidates;
          if (visual_map_supply_diagnostics_en) ++last_visual_map_supply.spatial_usable_tile;
          if (visual_map_supply_diagnostics_en)
          {
            const double distance = dir.norm();
            if (std::isfinite(distance)) spatial_view_distance.push_back(distance);
            if (distance > 1e-9 && norm_vec.norm() > 1e-9)
            {
              const double abs_cos = std::fabs(dir.normalized().dot(norm_vec.normalized()));
              if (std::isfinite(abs_cos)) spatial_view_abs_cos.push_back(abs_cos);
            }
            if (pt->ref_patch != nullptr && pt->ref_patch->id_ >= 0)
              spatial_view_reference_age.push_back(std::max(0, new_frame_->id_ - pt->ref_patch->id_));
            int newest_frame_id = -1;
            for (const Feature *observation : pt->obs_)
              if (observation != nullptr) newest_frame_id = std::max(newest_frame_id, observation->id_);
            if (newest_frame_id >= 0)
              spatial_view_last_seen_age.push_back(std::max(0, new_frame_->id_ - newest_frame_id));
            spatial_view_observation_count.push_back(pt->obs_.size());
          }
          // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 255, 255), -1, 8);
          voxel_in_fov = true;
          int index = static_cast<int>(pc[1] / grid_size) * grid_n_width + static_cast<int>(pc[0] / grid_size);
          grid_num[index] = TYPE_MAP;
          Vector3d obs_vec(new_frame_->pos() - pt->pos_);
          float cur_dist = obs_vec.norm();
          if (retrieve_voxel_points[index] == nullptr ||
              shouldReplaceGridPoint(-cur_dist, pt->pos_, -map_dist[index], retrieve_voxel_points[index]->pos_))
          {
            map_dist[index] = cur_dist;
            retrieve_voxel_points[index] = pt;
          }
        }
      }
      if (!voxel_in_fov) { DeleteKeyList.push_back(position); }
    }
  }

  // RayCasting Module
  if (raycast_en)
  {
    for (int i = 0; i < length; i++)
    {
      if (grid_num[i] == TYPE_MAP || border_flag[i] == 1) continue;

      // int row = static_cast<int>(i / grid_n_width) * grid_size + grid_size /
      // 2; int col = (i - static_cast<int>(i / grid_n_width) * grid_n_width) *
      // grid_size + grid_size / 2;

      // cv::circle(img_cp, cv::Point2f(col, row), 3, cv::Scalar(255, 255, 0),
      // -1, 8);

      // vector<V3D> sample_points_temp;
      // bool add_sample = false;

      for (const auto &it : rays_with_sample_points[i])
      {
        V3D sample_point_w = new_frame_->f2w(it);
        // sample_points_temp.push_back(sample_point_w);

        VOXEL_LOCATION sample_pos;
        if (!getVisualVoxelLocation(sample_point_w, sample_pos)) continue;

        auto corre_sub_feat_map = sub_feat_map.find(sample_pos);
        if (corre_sub_feat_map != sub_feat_map.end()) break;

        auto corre_feat_map = feat_map.find(sample_pos);
        if (corre_feat_map != feat_map.end())
        {
          bool voxel_in_fov = false;

          std::vector<VisualPoint *> &voxel_points = corre_feat_map->second->voxel_points;
          int voxel_num = voxel_points.size();
          if (voxel_num == 0) continue;

          for (int j = 0; j < voxel_num; j++)
          {
            VisualPoint *pt = voxel_points[j];

            if (pt == nullptr) continue;
            if (pt->obs_.size() == 0) continue;

            // sub_map_ray.push_back(pt); // cloud_visual_sub_map
            // add_sample = true;

            V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt->normal_);
            V3D dir(new_frame_->T_f_w_ * pt->pos_);
            if (dir[2] < 0) continue;
            ++last_visual_projected_candidates;
            dir.normalize();
            // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 70 degree 0.17 80 degree 0.08 85 degree

            V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));

            if (new_frame_->cam_->isInFrame(pc.cast<int>(), border))
            {
              ++last_visual_inside_image_candidates;
              if (!isPixelInUsableTile(pc)) continue;
              ++last_visual_good_tile_candidates;
              // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(255, 255, 0), -1, 8); 
              // sub_map_ray_fov.push_back(pt);

              voxel_in_fov = true;
              int index = static_cast<int>(pc[1] / grid_size) * grid_n_width + static_cast<int>(pc[0] / grid_size);
              grid_num[index] = TYPE_MAP;
              Vector3d obs_vec(new_frame_->pos() - pt->pos_);

              float cur_dist = obs_vec.norm();

              if (retrieve_voxel_points[index] == nullptr ||
                  shouldReplaceGridPoint(-cur_dist, pt->pos_, -map_dist[index], retrieve_voxel_points[index]->pos_))
              {
                map_dist[index] = cur_dist;
                retrieve_voxel_points[index] = pt;
              }
            }
          }

          if (voxel_in_fov) sub_feat_map[sample_pos] = 0;
          break;
        }
        else
        {
          VOXEL_LOCATION plane_position;
          if (!storedLidarVoxelLocation(sample_point_w, lidar_map_voxel_size, plane_position)) continue;
          auto iter = plane_map.find(plane_position);
          if (iter != plane_map.end())
          {
            VoxelOctoTree *current_octo;
            current_octo = iter->second->find_correspond(sample_point_w);
            if (current_octo->plane_ptr_->is_plane_)
            {
              pointWithVar plane_center;
              VoxelPlane &plane = *current_octo->plane_ptr_;
              plane_center.point_w = plane.center_;
              plane_center.normal = plane.normal_;
              visual_submap->add_from_voxel_map.push_back(plane_center);
              break;
            }
          }
        }
      }
      // if(add_sample) sample_points.push_back(sample_points_temp);
    }
  }

  for (auto &key : DeleteKeyList)
  {
    sub_feat_map.erase(key);
  }

  int spatial_grid_candidates = 0;
  for (int i = 0; i < length; ++i)
    spatial_grid_candidates += grid_num[i] == TYPE_MAP;
  if (visual_map_supply_diagnostics_en)
    last_visual_map_supply.spatial_grid_cells = spatial_grid_candidates;

  if (visual_map_fov_fallback_en && spatial_grid_candidates < min_retrieve_points)
  {
    std::vector<VisualPoint *> fallback_points(length, nullptr);
    std::vector<float> fallback_distances(length, std::numeric_limits<float>::max());
    std::vector<VOXEL_LOCATION> ordered_visual_keys;
    ordered_visual_keys.reserve(feat_map.size());
    for (const auto &entry : feat_map) ordered_visual_keys.push_back(entry.first);
    if (deterministic_visual_voxel_key_sort_en)
      std::sort(ordered_visual_keys.begin(), ordered_visual_keys.end(), voxelLocationLess);

    for (const VOXEL_LOCATION &key : ordered_visual_keys)
    {
      const auto voxel_it = feat_map.find(key);
      if (voxel_it == feat_map.end() || voxel_it->second == nullptr) continue;
      for (VisualPoint *pt : voxel_it->second->voxel_points)
      {
        if (pt == nullptr || pt->obs_.empty()) continue;
        const V3D point_camera = new_frame_->w2f(pt->pos_);
        if (point_camera[2] < 0.0) continue;
        const V2D pixel = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
        if (!new_frame_->cam_->isInFrame(pixel.cast<int>(), border) ||
            !isPixelInUsableTile(pixel))
          continue;
        const int grid_index = static_cast<int>(pixel[1] / grid_size) * grid_n_width +
                               static_cast<int>(pixel[0] / grid_size);
        if (grid_index < 0 || grid_index >= length || grid_num[grid_index] == TYPE_MAP) continue;
        const float distance = static_cast<float>((new_frame_->pos() - pt->pos_).norm());
        if (fallback_points[grid_index] == nullptr ||
            shouldReplaceGridPoint(-distance, pt->pos_, -fallback_distances[grid_index],
                                   fallback_points[grid_index]->pos_))
        {
          fallback_points[grid_index] = pt;
          fallback_distances[grid_index] = distance;
        }
      }
    }

    std::vector<int> fallback_grids;
    fallback_grids.reserve(length);
    for (int i = 0; i < length; ++i)
      if (fallback_points[i] != nullptr) fallback_grids.push_back(i);
    std::sort(fallback_grids.begin(), fallback_grids.end(),
              [&](int a, int b)
              {
                if (std::fabs(fallback_distances[a] - fallback_distances[b]) > 1e-6f)
                  return fallback_distances[a] < fallback_distances[b];
                return a < b;
              });

    const int target = std::max(min_retrieve_points, visual_map_fov_fallback_target_grid_candidates);
    const int add_limit = std::max(0, target - spatial_grid_candidates);
    const int add_count = std::min(add_limit, static_cast<int>(fallback_grids.size()));
    for (int i = 0; i < add_count; ++i)
    {
      const int grid_index = fallback_grids[i];
      grid_num[grid_index] = TYPE_MAP;
      retrieve_voxel_points[grid_index] = fallback_points[grid_index];
      retrieve_voxel_from_fov_fallback[grid_index] = 1;
      map_dist[grid_index] = fallback_distances[grid_index];
    }
    last_visual_fov_fallback_added_grid_candidates = add_count;
    last_visual_projected_candidates += add_count;
    last_visual_inside_image_candidates += add_count;
    last_visual_good_tile_candidates += add_count;
  }

  if (visual_map_supply_diagnostics_en)
  {
    last_visual_map_supply.global_all_distance = summarizeVisualScalars(std::move(global_all_distance));
    last_visual_map_supply.global_view_distance = summarizeVisualScalars(std::move(global_view_distance));
    last_visual_map_supply.spatial_all_distance = summarizeVisualScalars(std::move(spatial_all_distance));
    last_visual_map_supply.spatial_view_distance = summarizeVisualScalars(std::move(spatial_view_distance));
    last_visual_map_supply.global_view_abs_cos = summarizeVisualScalars(std::move(global_view_abs_cos));
    last_visual_map_supply.spatial_view_abs_cos = summarizeVisualScalars(std::move(spatial_view_abs_cos));
    last_visual_map_supply.global_view_reference_age = summarizeVisualScalars(std::move(global_view_reference_age));
    last_visual_map_supply.spatial_view_reference_age = summarizeVisualScalars(std::move(spatial_view_reference_age));
    last_visual_map_supply.global_view_last_seen_age = summarizeVisualScalars(std::move(global_view_last_seen_age));
    last_visual_map_supply.spatial_view_last_seen_age = summarizeVisualScalars(std::move(spatial_view_last_seen_age));
    last_visual_map_supply.global_view_observation_count = summarizeVisualScalars(std::move(global_view_observation_count));
    last_visual_map_supply.spatial_view_observation_count = summarizeVisualScalars(std::move(spatial_view_observation_count));
  }

  // double t2 = omp_get_wtime();

  // cout<<"B. feat_map.find: "<<t2-t1<<endl;

  // double t_2, t_3, t_4, t_5;
  // t_2=t_3=t_4=t_5=0;

  for (int i = 0; i < length; i++)
  {
    if (grid_num[i] == TYPE_MAP)
    {
      ++last_visual_grid_candidates;
      // double t_1 = omp_get_wtime();

      VisualPoint *pt = retrieve_voxel_points[i];
      // visual_sub_map_cur.push_back(pt); // before

      V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));

      // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 0, 255), -1, 8); // Green Sparse Align tracked

      V3D pt_cam(new_frame_->w2f(pt->pos_));
      bool depth_continous = false;
      for (int u = -patch_size_half; u <= patch_size_half; u++)
      {
        for (int v = -patch_size_half; v <= patch_size_half; v++)
        {
          if (u == 0 && v == 0) continue;

          float depth = it[width * (v + int(pc[1])) + u + int(pc[0])];

          if (depth == 0.) continue;

          double delta_dist = abs(pt_cam[2] - depth);

          if (delta_dist > 0.5)
          {
            depth_continous = true;
            break;
          }
        }
        if (depth_continous) break;
      }
      if (depth_continous)
      {
        ++last_visual_depth_discontinuity_rejects;
        continue;
      }

      // t_2 += omp_get_wtime() - t_1;

      // t_1 = omp_get_wtime();
      Feature *ref_ftr = nullptr;
      std::vector<float> patch_wrap(warp_len);

      int search_level;
      Matrix2d A_cur_ref_zero;

      if (!pt->is_normal_initialized_)
      {
        ++last_visual_normal_uninitialized_rejects;
        continue;
      }

      if (normal_en)
      {
        float phtometric_errors_min = std::numeric_limits<float>::max();

        if (pt->obs_.size() == 1)
        {
          ref_ftr = *pt->obs_.begin();
          if (!current_visual_tracking_only_dry_run)
          {
            pt->ref_patch = ref_ftr;
            pt->has_ref_patch_ = true;
          }
        }
        else if (!pt->has_ref_patch_)
        {
          for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite; ++it)
          {
            Feature *ref_patch_temp = *it;
            float *patch_temp = ref_patch_temp->patch_;
            float phtometric_errors = 0.0;
            int count = 0;
            for (auto itm = pt->obs_.begin(), itme = pt->obs_.end(); itm != itme; ++itm)
            {
              if ((*itm)->id_ == ref_patch_temp->id_) continue;
              float *patch_cache = (*itm)->patch_;
              ExposurePhotometricModel photometry;
              if (!photometry.initialize(ref_patch_temp->inv_expo_time_, (*itm)->inv_expo_time_)) continue;

              for (int ind = 0; ind < patch_size_total; ind++)
              {
                const double residual = photometry.residual(patch_temp[ind], patch_cache[ind]);
                phtometric_errors += residual * residual;
              }
              count++;
            }
            if (count == 0) continue;
            phtometric_errors = phtometric_errors / count;
            if (phtometric_errors < phtometric_errors_min - 1e-6 ||
                (std::fabs(phtometric_errors - phtometric_errors_min) <= 1e-6 &&
                 (ref_ftr == nullptr || ref_patch_temp->id_ < ref_ftr->id_)))
            {
              phtometric_errors_min = phtometric_errors;
              ref_ftr = ref_patch_temp;
            }
          }
          if (!current_visual_tracking_only_dry_run)
          {
            pt->ref_patch = ref_ftr;
            pt->has_ref_patch_ = true;
          }
        }
        else { ref_ftr = pt->ref_patch; }
      }
      else
      {
        if (!pt->getCloseViewObs(new_frame_->pos(), ref_ftr, pc)) continue;
      }
      if (ref_ftr == nullptr) continue;

      if (normal_en)
      {
        V3D norm_vec = (ref_ftr->T_f_w_.rotation_matrix() * pt->normal_).normalized();
        
        V3D pf(ref_ftr->T_f_w_ * pt->pos_);
        // V3D pf_norm = pf.normalized();
        
        // double cos_theta = norm_vec.dot(pf_norm);
        // if(cos_theta < 0) norm_vec = -norm_vec;
        // if (abs(cos_theta) < 0.08) continue; // 0.5 60 degree 0.34 70 degree 0.17 80 degree 0.08 85 degree

        SE3 T_cur_ref = new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse();

        getWarpMatrixAffineHomography(*cam, ref_ftr->px_, pf, norm_vec, T_cur_ref, 0, A_cur_ref_zero);

        search_level = getBestSearchLevel(A_cur_ref_zero, 2);
      }
      else
      {
        auto iter_warp = warp_map.find(ref_ftr->id_);
        if (iter_warp != warp_map.end())
        {
          search_level = iter_warp->second->search_level;
          A_cur_ref_zero = iter_warp->second->A_cur_ref;
        }
        else
        {
          getWarpMatrixAffine(*cam, ref_ftr->px_, ref_ftr->f_, (ref_ftr->pos() - pt->pos_).norm(), new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse(),
                              ref_ftr->level_, 0, patch_size_half, A_cur_ref_zero);

          search_level = getBestSearchLevel(A_cur_ref_zero, 2);

          if (!current_visual_tracking_only_dry_run)
          {
            Warp *ot = new Warp(search_level, A_cur_ref_zero);
            warp_map[ref_ftr->id_] = ot;
          }
        }
      }
      // t_4 += omp_get_wtime() - t_1;

      // t_1 = omp_get_wtime();

      if (normal_en && !planeWarpFootprintVisible(*cam, ref_ftr->px_,
          ref_ftr->T_f_w_ * pt->pos_, ref_ftr->T_f_w_.rotation_matrix() * pt->normal_,
          new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse(), A_cur_ref_zero,
          search_level, patch_pyrimid_level, patch_size_half))
      {
        ++last_visual_warp_invalid_candidates;
        continue;
      }

      bool warp_sampling_valid = true;
      for (int pyramid_level = 0; pyramid_level <= patch_pyrimid_level - 1; pyramid_level++)
      {
        if (!warpAffine(A_cur_ref_zero, ref_ftr->img_, ref_ftr->px_, ref_ftr->level_,
                        search_level, pyramid_level, patch_size_half, patch_wrap.data()))
        {
          warp_sampling_valid = false;
          break;
        }
      }
      if (!warp_sampling_valid)
      {
        ++last_visual_warp_invalid_candidates;
        continue;
      }

      // warp_patch[0] already uses the current search-level pixel spacing.
      // Quality, NCC and photometric gates must compare that same footprint.
      getImagePatch(img, pc, patch_buffer.data(), search_level);
      float *current_patch = patch_buffer.data() + patch_size_total * search_level;

      const int ref_age = std::max(0, new_frame_->id_ - ref_ftr->id_);
      const double warp_determinant = A_cur_ref_zero.determinant();
      const bool warp_valid = A_cur_ref_zero.allFinite() &&
                              std::isfinite(warp_determinant) &&
                              std::fabs(warp_determinant) > 1e-12;
      current_visual_candidate_diagnostics = VisualCandidateDiagnostics();
      current_visual_candidate_diagnostics.observation_count = static_cast<int>(pt->obs_.size());
      int newest_observation_id = -1;
      for (const Feature *observation : pt->obs_)
        if (observation != nullptr) newest_observation_id = std::max(newest_observation_id, observation->id_);
      current_visual_candidate_diagnostics.last_seen_age = newest_observation_id >= 0
          ? std::max(0, new_frame_->id_ - newest_observation_id) : ref_age;
      current_visual_candidate_diagnostics.reference_level = ref_ftr->level_;
      current_visual_candidate_diagnostics.grid_index = i;
      current_visual_candidate_diagnostics.from_fov_fallback =
          i < static_cast<int>(retrieve_voxel_from_fov_fallback.size()) &&
          retrieve_voxel_from_fov_fallback[i] != 0;
      V3D current_view_direction = pt->pos_ - new_frame_->pos();
      V3D reference_view_direction = pt->pos_ - ref_ftr->pos();
      if (current_view_direction.norm() > 1e-9) current_view_direction.normalize();
      if (reference_view_direction.norm() > 1e-9) reference_view_direction.normalize();
      current_visual_candidate_diagnostics.current_view_direction = current_view_direction;
      current_visual_candidate_diagnostics.reference_view_direction = reference_view_direction;
      const double view_cos = std::min(1.0, std::max(-1.0,
          current_view_direction.dot(reference_view_direction)));
      current_visual_candidate_diagnostics.view_angle_deg = std::acos(view_cos) * 180.0 / M_PI;
      const double warp_frobenius_sq = A_cur_ref_zero.squaredNorm();
      const double warp_discriminant = std::sqrt(std::max(
          0.0, warp_frobenius_sq * warp_frobenius_sq -
                   4.0 * warp_determinant * warp_determinant));
      const double warp_max_singular = std::sqrt(std::max(
          0.0, 0.5 * (warp_frobenius_sq + warp_discriminant)));
      const double warp_min_singular = std::sqrt(std::max(
          0.0, 0.5 * (warp_frobenius_sq - warp_discriminant)));
      current_visual_candidate_diagnostics.warp_condition = warp_min_singular > 1e-12
          ? warp_max_singular / warp_min_singular : std::numeric_limits<double>::infinity();
      current_visual_candidate_diagnostics.warp_frobenius = std::sqrt(std::max(0.0, warp_frobenius_sq));
      current_visual_candidate_diagnostics.warp_max_singular = warp_max_singular;
      current_visual_candidate_diagnostics.depth_z = pt_cam[2];
      current_visual_candidate_diagnostics.range_m = pt_cam.norm();
      current_visual_candidate_diagnostics.image_u = pc[0];
      current_visual_candidate_diagnostics.image_v = pc[1];
      if (!warp_valid) ++last_visual_warp_invalid_candidates;
      if (visual_patch_quality_gate_en)
      {
        const int sat_threshold = std::min(255, std::max(0, image_quality_saturated_pixel_value));
        const char *patch_reject_reason = "none";
        bool current_patch_usable = isPatchPhotometricallyUsable(
            current_patch, patch_size_total, sat_threshold,
            visual_patch_max_saturated_fraction, visual_patch_min_intensity_std,
            &patch_reject_reason);
        if (!current_patch_usable)
        {
          ++last_visual_patch_quality_rejects;
          const std::string decision = std::string("patch_current_") + patch_reject_reason;
          logVisualPatchQuality(std::numeric_limits<double>::quiet_NaN(),
                                std::numeric_limits<double>::quiet_NaN(),
                                decision.c_str(), ref_age, search_level,
                                warp_determinant, warp_valid,
                                ref_ftr->inv_expo_time_, state->inv_expo_time);
          continue;
        }
        if (!isPatchPhotometricallyUsable(patch_wrap.data(), patch_size_total, sat_threshold,
                                          visual_patch_max_saturated_fraction, visual_patch_min_intensity_std,
                                          &patch_reject_reason))
        {
          ++last_visual_patch_quality_rejects;
          const std::string decision = std::string("patch_reference_") + patch_reject_reason;
          logVisualPatchQuality(std::numeric_limits<double>::quiet_NaN(),
                                std::numeric_limits<double>::quiet_NaN(),
                                decision.c_str(), ref_age, search_level,
                                warp_determinant, warp_valid,
                                ref_ftr->inv_expo_time_, state->inv_expo_time);
          continue;
        }
      }

      ExposurePhotometricModel photometry;
      if (!photometry.initialize(state->inv_expo_time, ref_ftr->inv_expo_time_))
      {
        ++last_visual_photometric_rejects;
        logVisualPatchQuality(std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(),
                              "invalid_exposure", ref_age, search_level,
                              warp_determinant, warp_valid,
                              ref_ftr->inv_expo_time_, state->inv_expo_time);
        continue;
      }
      float error = 0.0;
      for (int ind = 0; ind < patch_size_total; ind++)
      {
        const double residual = photometry.residual(current_patch[ind], patch_wrap[ind]);
        error += residual * residual;
      }

      ++last_visual_candidate_patches;
      ++last_visual_ref_age_count;
      last_visual_ref_age_sum += ref_age;
      last_visual_ref_age_max = std::max(last_visual_ref_age_max, ref_age);
      last_visual_converged_ref_candidates += pt->is_converged_;
      const double photometric_mse = error / std::max(1, patch_size_total);
      const double ncc = calculateNCC(patch_wrap.data(), current_patch, patch_size_total);
      if (ncc_en && ncc < ncc_thre)
      {
        ++last_visual_ncc_rejects;
        logVisualPatchQuality(photometric_mse, ncc, "ncc_reject", ref_age,
                              search_level, warp_determinant, warp_valid,
                              ref_ftr->inv_expo_time_, state->inv_expo_time);
        continue;
      }

      ++last_visual_ncc_pass_ref_age_count;
      last_visual_ncc_pass_ref_age_sum += ref_age;
      last_visual_ncc_pass_ref_age_max = std::max(last_visual_ncc_pass_ref_age_max, ref_age);

      if (photometric_mse > outlier_threshold)
      {
        ++last_visual_photometric_rejects;
        logVisualPatchQuality(photometric_mse, ncc, "photometric_reject", ref_age,
                              search_level, warp_determinant, warp_valid,
                              ref_ftr->inv_expo_time_, state->inv_expo_time);
        continue;
      }
      ++last_visual_tracked_ref_age_count;
      last_visual_tracked_ref_age_sum += ref_age;
      last_visual_tracked_ref_age_max = std::max(last_visual_tracked_ref_age_max, ref_age);
      logVisualPatchQuality(photometric_mse, ncc, "accepted_preliminary", ref_age,
                            search_level, warp_determinant, warp_valid,
                            ref_ftr->inv_expo_time_, state->inv_expo_time);

      visual_submap->voxel_points.push_back(pt);
      visual_submap->propa_errors.push_back(error);
      visual_submap->search_levels.push_back(search_level);
      visual_submap->ncc_scores.push_back(ncc);
      visual_submap->photometric_mses.push_back(photometric_mse);
      visual_submap->depths.push_back(current_visual_candidate_diagnostics.depth_z);
      visual_submap->errors.push_back(error);
      visual_submap->warp_patch.push_back(patch_wrap);
      visual_submap->inv_expo_list.push_back(ref_ftr->inv_expo_time_);

      // t_5 += omp_get_wtime() - t_1;
    }
  }
  total_points = visual_submap->voxel_points.size();
  assert(visual_submap->depths.size() == visual_submap->voxel_points.size());

  // double t3 = omp_get_wtime();
  // cout<<"C. addSubSparseMap: "<<t3-t2<<endl;
  // cout<<"depthcontinuous: C1 "<<t_2<<" C2 "<<t_3<<" C3 "<<t_4<<" C4
  // "<<t_5<<endl;
  if (console_timing_print_en && (frame_count % std::max(1, console_timing_print_stride) == 0))
  {
    printf("[ VIO ] Retrieve %d points from visual sparse map\n", total_points);
  }
}

// The pyramid can accumulate several small rotations into a correction that
// moves an entire low-correlation patch off its predicted support. Vote once
// per patch, not once per pixel. Rcw/Pcw are the final EKF camera pose.
bool VIOManager::unsupportedVisualInnovation(const StatesGroup &prior) const
{
  const M3D R0 = Rci * prior.rot_end.transpose();
  const V3D t0 = Pci - R0 * prior.pos_end;
  int conflicts = 0;
  for (int i = 0; i < total_points; ++i)
  {
    if (visual_submap->ncc_scores[i] >= ncc_thre) continue;
    const V3D &p = visual_submap->voxel_points[i]->pos_;
    const V3D before = R0 * p + t0, after = Rcw * p + Pcw;
    const double radius = std::ldexp(double(patch_size_half), visual_submap->search_levels[i]);
    if (before.z() > 0 && after.z() > 0 &&
        (cam->world2cam(after) - cam->world2cam(before)).squaredNorm() <= radius * radius)
      continue;
    if (++conflicts * 2 > total_points) return true;
  }
  return false;
}

bool VIOManager::computeJacobianAndUpdateEKF(cv::Mat img)
{
  const StatesGroup state_before_ekf = *state;
  last_visual_nis_rejected = false;
  last_visual_observability_rejected = false;
  last_visual_numerical_rejected = false;
  G.setZero();
  H_T_H.setZero();
  last_visual_measurement_dof = 0;
  last_visual_total_nis = std::numeric_limits<double>::quiet_NaN();
  last_visual_normalized_nis = std::numeric_limits<double>::quiet_NaN();
  if (total_points == 0) return false;
  
  compute_jacobian_time = update_ekf_time = 0.0;
  bool has_valid_update = false;

  for (int level = patch_pyrimid_level - 1; level >= 0; level--)
  {
    bool level_updated = false;
    if (inverse_composition_en)
    {
      has_ref_patch_cache = false;
      level_updated = updateStateInverse(img, level);
    }
    else
      level_updated = updateState(img, level);
    has_valid_update = has_valid_update || level_updated;
    if (last_visual_nis_rejected || last_visual_observability_rejected ||
        last_visual_numerical_rejected) break;
  }

  // All pyramid levels are one measurement update. A rejected finer level
  // must not leave a coarse-level pose, velocity, or information gain behind.
  last_visual_numerical_rejected = last_visual_numerical_rejected ||
      !finiteVisualState(*state) || !G.allFinite();
  if (last_visual_nis_rejected || last_visual_observability_rejected ||
      last_visual_numerical_rejected)
  {
    *state = state_before_ekf;
    G.setZero();
    H_T_H.setZero();
    updateFrameState(*state);
    return false;
  }

  if (has_valid_update)
  {
    state->cov -= G * state->cov;
    state->cov = 0.5 * (state->cov + state->cov.transpose()).eval();
    if (!state->cov.allFinite())
    {
      last_visual_numerical_rejected = true;
      *state = state_before_ekf;
      G.setZero();
      H_T_H.setZero();
      updateFrameState(*state);
      return false;
    }
    snapStateForDeterminism(*state);
  }
  else
  {
    G.setZero();
  }
  updateFrameState(*state);
  return has_valid_update;
}

void VIOManager::generateVisualMapPoints(cv::Mat img, vector<pointWithVar> &pg)
{
  last_visual_map_pg_size = static_cast<int>(pg.size());
  last_visual_map_candidate_slots = 0;
  last_visual_map_patch_rejects = 0;
  last_visual_map_added_points = 0;
  last_visual_map_insert_reject_invalid = 0;
  last_visual_map_insert_reject_voxel_full = 0;
  last_visual_map_insert_reject_voxel_cap = 0;
  last_visual_map_evicted_points = 0;
  last_visual_map_evicted_voxels = 0;
  last_visual_map_total_points_before = getVisualPointCount();
  last_visual_map_total_points_after = last_visual_map_total_points_before;
  last_visual_map_voxels_before = feat_map.size();
  last_visual_map_voxels_after = last_visual_map_voxels_before;
  refreshProtectedVisualPointSet();

  if (pg.empty()) return;

  const int configured_cap = std::max(1, visual_map_max_add_per_frame);
  int max_add_this_frame = configured_cap;

  if (max_add_this_frame <= 0) return;

  const float min_corner_score = std::max(0.0f, visual_map_min_shi_tomasi_score);

  // double t0 = omp_get_wtime();
  for (int i = 0; i < pg.size(); i++)
  {
    const V3D &normal = pg[i].normal;
    const V3D &pt = pg[i].point_w;
    if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) continue;
    if (!std::isfinite(normal[0]) || !std::isfinite(normal[1]) || !std::isfinite(normal[2])) continue;
    if (normal.squaredNorm() < 1e-12) continue;

    V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt));
    if (!std::isfinite(pc[0]) || !std::isfinite(pc[1])) continue;

    if (new_frame_->cam_->isInFrame(pc.cast<int>(), border)) // 20px is the patch size in the matcher
    {
      if (!isPixelInUsableTile(pc)) continue;
      int index = static_cast<int>(pc[1] / grid_size) * grid_n_width + static_cast<int>(pc[0] / grid_size);
      if (index < 0 || index >= length) continue;

      if (grid_num[index] != TYPE_MAP)
      {
        float cur_value = vk::shiTomasiScore(img, pc[0], pc[1]);
        if (!std::isfinite(cur_value)) continue;
        if (cur_value < min_corner_score) continue;
        if (grid_num[index] != TYPE_POINTCLOUD ||
            shouldReplaceGridPoint(cur_value, pt, scan_value[index], append_voxel_points[index].point_w))
        {
          scan_value[index] = cur_value;
          append_voxel_points[index] = pg[i];
          grid_num[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  for (int j = 0; j < visual_submap->add_from_voxel_map.size(); j++)
  {
    const V3D &pt = visual_submap->add_from_voxel_map[j].point_w;
    const V3D &normal = visual_submap->add_from_voxel_map[j].normal;
    if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) continue;
    if (!std::isfinite(normal[0]) || !std::isfinite(normal[1]) || !std::isfinite(normal[2])) continue;
    if (normal.squaredNorm() < 1e-12) continue;

    V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt));
    if (!std::isfinite(pc[0]) || !std::isfinite(pc[1])) continue;

    if (new_frame_->cam_->isInFrame(pc.cast<int>(), border)) // 20px is the patch size in the matcher
    {
      if (!isPixelInUsableTile(pc)) continue;
      int index = static_cast<int>(pc[1] / grid_size) * grid_n_width + static_cast<int>(pc[0] / grid_size);
      if (index < 0 || index >= length) continue;

      if (grid_num[index] != TYPE_MAP)
      {
        float cur_value = vk::shiTomasiScore(img, pc[0], pc[1]);
        if (!std::isfinite(cur_value)) continue;
        if (cur_value < min_corner_score) continue;
        if (grid_num[index] != TYPE_POINTCLOUD ||
            shouldReplaceGridPoint(cur_value, pt, scan_value[index], append_voxel_points[index].point_w))
        {
          scan_value[index] = cur_value;
          append_voxel_points[index] = visual_submap->add_from_voxel_map[j];
          grid_num[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  // double t_b1 = omp_get_wtime() - t0;
  // t0 = omp_get_wtime();

  int add = 0;
  for (int i = 0; i < length; i++)
  {
    if (add >= max_add_this_frame) break;

    if (grid_num[i] == TYPE_POINTCLOUD) // && (scan_value[i]>=50))
    {
      last_visual_map_candidate_slots++;
      pointWithVar pt_var = append_voxel_points[i];
      V3D pt = pt_var.point_w;
      if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) continue;
      if (!std::isfinite(pt_var.normal[0]) || !std::isfinite(pt_var.normal[1]) || !std::isfinite(pt_var.normal[2])) continue;
      if (pt_var.normal.squaredNorm() < 1e-12) continue;

      V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt_var.normal);
      if (norm_vec.squaredNorm() < 1e-12) continue;
      norm_vec.normalize();

      V3D dir(new_frame_->T_f_w_ * pt);
      if (!std::isfinite(dir[0]) || !std::isfinite(dir[1]) || !std::isfinite(dir[2])) continue;
      const double dir_norm = dir.norm();
      if (dir_norm < 1e-6) continue;
      dir /= dir_norm;

      double cos_theta = dir.dot(norm_vec);
      // if(std::fabs(cos_theta)<0.34) continue; // 70 degree
      V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt));
      if (!std::isfinite(pc[0]) || !std::isfinite(pc[1])) continue;
      if (!new_frame_->cam_->isInFrame(pc.cast<int>(), border)) continue;
      if (!isPixelInUsableTile(pc)) continue;

      float *patch = new float[patch_size_total];
      getImagePatch(img, pc, patch, 0);
      if (visual_patch_quality_gate_en)
      {
        const int sat_threshold = std::min(255, std::max(0, image_quality_saturated_pixel_value));
        if (!isPatchPhotometricallyUsable(patch, patch_size_total, sat_threshold,
                                          visual_patch_max_saturated_fraction, visual_patch_min_intensity_std))
        {
          last_visual_map_patch_rejects++;
          delete[] patch;
          continue;
        }
      }

      VisualPoint *pt_new = new VisualPoint(pt);

      Vector3d f = cam->cam2world(pc);
      Feature *ftr_new = new Feature(pt_new, patch, pc, f, new_frame_->T_f_w_, 0);
      ftr_new->img_ = img;
      ftr_new->id_ = new_frame_->id_;
      ftr_new->inv_expo_time_ = state->inv_expo_time;

      pt_new->addFrameRef(ftr_new);
      pt_new->covariance_ = pt_var.var;
      pt_new->is_normal_initialized_ = true;

      if (cos_theta < 0) { pt_new->normal_ = -pt_var.normal; }
      else { pt_new->normal_ = pt_var.normal; }
      
      pt_new->previous_normal_ = pt_new->normal_;

      if (insertPointIntoVoxelMap(pt_new))
      {
        add += 1;
      }
      // map_cur_frame.push_back(pt_new);
    }
  }
  last_visual_map_added_points = add;
  last_visual_map_total_points_after = getVisualPointCount();
  last_visual_map_voxels_after = feat_map.size();

  // double t_b2 = omp_get_wtime() - t0;

  if (console_timing_print_en && (frame_count % std::max(1, console_timing_print_stride) == 0))
  {
    printf("[ VIO ] Append %d new visual map points (cap=%d, score>=%.1f, evicted=%d/%d)\n",
           add, max_add_this_frame, min_corner_score,
           last_visual_map_evicted_points, last_visual_map_evicted_voxels);
  }
  // printf("pg.size: %d \n", pg.size());
  // printf("B1. : %.6lf \n", t_b1);
  // printf("B2. : %.6lf \n", t_b2);
}

void VIOManager::updateVisualMapPoints(cv::Mat img)
{
  if (total_points == 0) return;

  int update_num = 0;
  SE3 pose_cur = new_frame_->T_f_w_;
  for (int i = 0; i < total_points; i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr) continue;
    // Normal convergence does not freeze appearance or viewing geometry.
    // Keep the existing bounded observation maintenance for these points too.

    V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
    if (!isPixelInUsableTile(pc)) continue;
    bool add_flag = false;

    // TODO: condition: distance and view_angle
    // Step 1: time
    // addFrameRef pushes to the front: compare with the latest accepted observation.
    Feature *last_feature = pt->obs_.front();
    // if(new_frame_->id_ >= last_feature->id_ + 10) add_flag = true; // 10

    // Step 2: delta_pose
    SE3 pose_ref = last_feature->T_f_w_;
    SE3 delta_pose = pose_ref * pose_cur.inverse();
    double delta_p = delta_pose.translation().norm();
    double delta_theta = (delta_pose.rotation_matrix().trace() > 3.0 - 1e-6) ? 0.0 : std::acos(0.5 * (delta_pose.rotation_matrix().trace() - 1));
    if (delta_p > 0.5 || delta_theta > 0.3) add_flag = true; // 0.5 || 0.3

    // Step 3: pixel distance
    Vector2d last_px = last_feature->px_;
    double pixel_dist = (pc - last_px).norm();
    if (pixel_dist > 40) add_flag = true;

    if (add_flag)
    {
      float *patch_temp = new float[patch_size_total];
      getImagePatch(img, pc, patch_temp, 0);
      if (visual_patch_quality_gate_en)
      {
        const int sat_threshold = std::min(255, std::max(0, image_quality_saturated_pixel_value));
        if (!isPatchPhotometricallyUsable(patch_temp, patch_size_total, sat_threshold,
                                          visual_patch_max_saturated_fraction, visual_patch_min_intensity_std))
        {
          delete[] patch_temp;
          continue;
        }
      }
      // Maintain the size of 3D point observation features.
      if (pt->obs_.size() >= 30)
      {
        Feature *ref_ftr;
        pt->findMinScoreFeature(new_frame_->pos(), ref_ftr);
        if (ref_ftr != nullptr) pt->deleteFeatureRef(ref_ftr);
        // cout<<"pt->obs_.size() exceed 20 !!!!!!"<<endl;
      }

      Vector3d f = cam->cam2world(pc);
      Feature *ftr_new = new Feature(pt, patch_temp, pc, f, new_frame_->T_f_w_, visual_submap->search_levels[i]);
      ftr_new->img_ = img;
      ftr_new->id_ = new_frame_->id_;
      ftr_new->inv_expo_time_ = state->inv_expo_time;
      pt->addFrameRef(ftr_new);
      update_flag[i] = 1;
      ++update_num;
    }
  }
  if (console_timing_print_en && (frame_count % std::max(1, console_timing_print_stride) == 0))
  {
    printf("[ VIO ] Update %d points in visual submap\n", update_num);
  }
}

void VIOManager::updateReferencePatch(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map)
{
  if (total_points == 0) return;

  for (int i = 0; i < visual_submap->voxel_points.size(); i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (!pt->is_normal_initialized_) continue;
    // Pairwise reference scoring needs one peer; normal refinement retains its own support requirement.
    if (pt->obs_.size() <= 1) continue;
    if (update_flag[i] == 0) continue;

    // Only normal estimation converges; reference selection remains live.
    if (!pt->is_converged_ && pt->obs_.size() > 5)
    {
      const V3D &p_w = pt->pos_;
      VOXEL_LOCATION position;
      if (!storedLidarVoxelLocation(p_w, lidar_map_voxel_size, position)) continue;
      auto iter = plane_map.find(position);
      if (iter != plane_map.end())
      {
        VoxelOctoTree *current_octo;
        current_octo = iter->second->find_correspond(p_w);
        if (current_octo->plane_ptr_->is_plane_)
        {
          VoxelPlane &plane = *current_octo->plane_ptr_;
          const double dis_to_plane = plane.normal_.dot(p_w) + plane.d_;
          const double dis_to_plane_abs = std::abs(dis_to_plane);
          const double radius = 3 * plane.radius_;
          const double tangent2 = planeTangentialDistanceSquared(p_w - plane.center_, plane.normal_);
          if (std::isfinite(radius) && radius >= 0 && std::isfinite(tangent2) && tangent2 <= radius * radius)
          {
            Eigen::Matrix<double, 1, 6> J_nq;
            J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
            J_nq.block<1, 3>(0, 3) = -plane.normal_;
            double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
            sigma_l += plane.normal_.transpose() * pt->covariance_ * plane.normal_;

            if (dis_to_plane_abs < 3 * sqrt(sigma_l))
            {
              // V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() * plane.normal_);
              // V3D pf(new_frame_->T_f_w_ * pt->pos_);
              // V3D pf_ref(pt->ref_patch->T_f_w_ * pt->pos_);
              // V3D norm_vec_ref(pt->ref_patch->T_f_w_.rotation_matrix() *
              // plane.normal); double cos_ref = pf_ref.dot(norm_vec_ref);
            
              if (pt->previous_normal_.dot(plane.normal_) < 0) { pt->normal_ = -plane.normal_; }
              else { pt->normal_ = plane.normal_; }

              double normal_update = (pt->normal_ - pt->previous_normal_).norm();

              pt->previous_normal_ = pt->normal_;

              if (normal_update < 0.0001 && pt->obs_.size() > 10)
              {
                pt->is_converged_ = true;
                // visual_converged_point.push_back(pt);
              }
            }
          }
        }
      }

    }

    float score_max = -1000.;
    for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite; ++it)
    {
      Feature *ref_patch_temp = *it;
      float *patch_temp = ref_patch_temp->patch_;
      float NCC = 0.0;
      float score = 0.0;
      int count = 0;

      V3D pf = ref_patch_temp->T_f_w_ * pt->pos_;
      V3D norm_vec = ref_patch_temp->T_f_w_.rotation_matrix() * pt->normal_;
      pf.normalize();
      double cos_angle = pf.dot(norm_vec);
      // if(fabs(cos_angle) < 0.86) continue; // 20 degree

      for (auto itm = pt->obs_.begin(), itme = pt->obs_.end(); itm != itme; ++itm)
      {
        if ((*itm)->id_ == ref_patch_temp->id_) continue;
        float *patch_cache = (*itm)->patch_;
        // Reuse the pairwise calculation: cached means must not leave local
        // values uninitialized or carry accumulators into another image pair.
        NCC += fabs(calculateNCC(patch_temp, patch_cache, patch_size_total));
        count++;
      }
      if (count == 0) continue;
      NCC = NCC / count;

      score = NCC + cos_angle;

      ref_patch_temp->score_ = score;

      if (score > score_max + 1e-6 ||
          (std::fabs(score - score_max) <= 1e-6 &&
           (pt->ref_patch == nullptr || ref_patch_temp->id_ < pt->ref_patch->id_)))
      {
        score_max = score;
        pt->ref_patch = ref_patch_temp;
        pt->has_ref_patch_ = true;
      }
    }

  }
}

void VIOManager::projectPatchFromRefToCur(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map)
{
  if (total_points == 0) return;
  // if(new_frame_->id_ != 2) return; //124

  int patch_size = 25;
  string dir = string(ROOT_DIR) + "Log/ref_cur_combine/";

  cv::Mat result = cv::Mat::zeros(height, width, CV_8UC1);
  cv::Mat result_normal = cv::Mat::zeros(height, width, CV_8UC1);
  cv::Mat result_dense = cv::Mat::zeros(height, width, CV_8UC1);

  cv::Mat img_photometric_error = new_frame_->img_.clone();

  uchar *it = (uchar *)result.data;
  uchar *it_normal = (uchar *)result_normal.data;
  uchar *it_dense = (uchar *)result_dense.data;

  struct pixel_member
  {
    Vector2f pixel_pos;
    uint8_t pixel_value;
  };

  int num = 0;
  for (int i = 0; i < visual_submap->voxel_points.size(); i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (pt->is_normal_initialized_)
    {
      Feature *ref_ftr;
      ref_ftr = pt->ref_patch;
      // Feature* ref_ftr;
      V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
      V2D pc_prior = snapPixelForDeterminism(new_frame_->w2c_prior(pt->pos_));

      V3D norm_vec(ref_ftr->T_f_w_.rotation_matrix() * pt->normal_);
      V3D pf(ref_ftr->T_f_w_ * pt->pos_);

      if (pf.dot(norm_vec) < 0) norm_vec = -norm_vec;

      // norm_vec << norm_vec(1), norm_vec(0), norm_vec(2);
      cv::Mat img_cur = new_frame_->img_;
      cv::Mat img_ref = ref_ftr->img_;

      SE3 T_cur_ref = new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse();
      Matrix2d A_cur_ref;
      getWarpMatrixAffineHomography(*cam, ref_ftr->px_, pf, norm_vec, T_cur_ref, 0, A_cur_ref);

      // const Matrix2f A_ref_cur = A_cur_ref.inverse().cast<float>();
      int search_level = getBestSearchLevel(A_cur_ref.inverse(), 2);

      double D = A_cur_ref.determinant();
      if (D > 3) continue;

      num++;

      cv::Mat ref_cur_combine_temp;
      int radius = 20;
      cv::hconcat(img_cur, img_ref, ref_cur_combine_temp);
      cv::cvtColor(ref_cur_combine_temp, ref_cur_combine_temp, CV_GRAY2BGR);

      getImagePatch(img_cur, pc, patch_buffer.data(), 0);

      float error_est = 0.0;
      float error_gt = 0.0;
      ExposurePhotometricModel photometry;
      if (!photometry.initialize(state->inv_expo_time, ref_ftr->inv_expo_time_)) continue;

      for (int ind = 0; ind < patch_size_total; ind++)
      {
        const double residual = photometry.residual(patch_buffer[ind], visual_submap->warp_patch[i][ind]);
        error_est += residual * residual;
      }
      std::string ref_est = "ref_est " + std::to_string(1.0 / ref_ftr->inv_expo_time_);
      std::string cur_est = "cur_est " + std::to_string(1.0 / state->inv_expo_time);
      std::string cur_propa = "cur_gt " + std::to_string(error_gt);
      std::string cur_optimize = "cur_est " + std::to_string(error_est);

      cv::putText(ref_cur_combine_temp, ref_est, cv::Point2f(ref_ftr->px_[0] + img_cur.cols - 40, ref_ftr->px_[1] + 40), cv::FONT_HERSHEY_COMPLEX, 0.4,
                  cv::Scalar(0, 255, 0), 1, 8, 0);

      cv::putText(ref_cur_combine_temp, cur_est, cv::Point2f(pc[0] - 40, pc[1] + 40), cv::FONT_HERSHEY_COMPLEX, 0.4, cv::Scalar(0, 255, 0), 1, 8, 0);
      cv::putText(ref_cur_combine_temp, cur_propa, cv::Point2f(pc[0] - 40, pc[1] + 60), cv::FONT_HERSHEY_COMPLEX, 0.4, cv::Scalar(0, 0, 255), 1, 8,
                  0);
      cv::putText(ref_cur_combine_temp, cur_optimize, cv::Point2f(pc[0] - 40, pc[1] + 80), cv::FONT_HERSHEY_COMPLEX, 0.4, cv::Scalar(0, 255, 0), 1, 8,
                  0);

      cv::rectangle(ref_cur_combine_temp, cv::Point2f(ref_ftr->px_[0] + img_cur.cols - radius, ref_ftr->px_[1] - radius),
                    cv::Point2f(ref_ftr->px_[0] + img_cur.cols + radius, ref_ftr->px_[1] + radius), cv::Scalar(0, 0, 255), 1);
      cv::rectangle(ref_cur_combine_temp, cv::Point2f(pc[0] - radius, pc[1] - radius), cv::Point2f(pc[0] + radius, pc[1] + radius),
                    cv::Scalar(0, 255, 0), 1);
      cv::rectangle(ref_cur_combine_temp, cv::Point2f(pc_prior[0] - radius, pc_prior[1] - radius),
                    cv::Point2f(pc_prior[0] + radius, pc_prior[1] + radius), cv::Scalar(255, 255, 255), 1);
      cv::circle(ref_cur_combine_temp, cv::Point2f(ref_ftr->px_[0] + img_cur.cols, ref_ftr->px_[1]), 1, cv::Scalar(0, 0, 255), -1, 8);
      cv::circle(ref_cur_combine_temp, cv::Point2f(pc[0], pc[1]), 1, cv::Scalar(0, 255, 0), -1, 8);
      cv::circle(ref_cur_combine_temp, cv::Point2f(pc_prior[0], pc_prior[1]), 1, cv::Scalar(255, 255, 255), -1, 8);
      cv::imwrite(dir + std::to_string(new_frame_->id_) + "_" + std::to_string(ref_ftr->id_) + "_" + std::to_string(num) + ".png",
                  ref_cur_combine_temp);

      std::vector<std::vector<pixel_member>> pixel_warp_matrix;

      for (int y = 0; y < patch_size; ++y)
      {
        vector<pixel_member> pixel_warp_vec;
        for (int x = 0; x < patch_size; ++x) //, ++patch_ptr)
        {
          Vector2f px_patch(x - patch_size / 2, y - patch_size / 2);
          px_patch *= (1 << search_level);
          const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
          uint8_t pixel_value = (uint8_t)vk::interpolateMat_8u(img_ref, px_ref[0], px_ref[1]);

          const Vector2f px(A_cur_ref.cast<float>() * px_patch + pc.cast<float>());
          if (px[0] < 0 || px[1] < 0 || px[0] >= img_cur.cols - 1 || px[1] >= img_cur.rows - 1)
            continue;
          else
          {
            pixel_member pixel_warp;
            pixel_warp.pixel_pos << px[0], px[1];
            pixel_warp.pixel_value = pixel_value;
            pixel_warp_vec.push_back(pixel_warp);
          }
        }
        pixel_warp_matrix.push_back(pixel_warp_vec);
      }

      float x_min = 1000;
      float y_min = 1000;
      float x_max = 0;
      float y_max = 0;

      for (int i = 0; i < pixel_warp_matrix.size(); i++)
      {
        vector<pixel_member> pixel_warp_row = pixel_warp_matrix[i];
        for (int j = 0; j < pixel_warp_row.size(); j++)
        {
          float x_temp = pixel_warp_row[j].pixel_pos[0];
          float y_temp = pixel_warp_row[j].pixel_pos[1];
          if (x_temp < x_min) x_min = x_temp;
          if (y_temp < y_min) y_min = y_temp;
          if (x_temp > x_max) x_max = x_temp;
          if (y_temp > y_max) y_max = y_temp;
        }
      }
      int x_min_i = floor(x_min);
      int y_min_i = floor(y_min);
      int x_max_i = ceil(x_max);
      int y_max_i = ceil(y_max);
      Matrix2f A_cur_ref_Inv = A_cur_ref.inverse().cast<float>();
      for (int i = x_min_i; i < x_max_i; i++)
      {
        for (int j = y_min_i; j < y_max_i; j++)
        {
          Eigen::Vector2f pc_temp(i, j);
          Vector2f px_patch = A_cur_ref_Inv * (pc_temp - pc.cast<float>());
          if (px_patch[0] > (-patch_size / 2 * (1 << search_level)) && px_patch[0] < (patch_size / 2 * (1 << search_level)) &&
              px_patch[1] > (-patch_size / 2 * (1 << search_level)) && px_patch[1] < (patch_size / 2 * (1 << search_level)))
          {
            const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
            uint8_t pixel_value = (uint8_t)vk::interpolateMat_8u(img_ref, px_ref[0], px_ref[1]);
            it_normal[width * j + i] = pixel_value;
          }
        }
      }
    }
  }
  for (int i = 0; i < visual_submap->voxel_points.size(); i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (!pt->is_normal_initialized_) continue;

    Feature *ref_ftr;
    V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));
    ref_ftr = pt->ref_patch;

    Matrix2d A_cur_ref;
    getWarpMatrixAffine(*cam, ref_ftr->px_, ref_ftr->f_, (ref_ftr->pos() - pt->pos_).norm(), new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse(), 0, 0,
                        patch_size_half, A_cur_ref);
    int search_level = getBestSearchLevel(A_cur_ref.inverse(), 2);
    double D = A_cur_ref.determinant();
    if (D > 3) continue;

    cv::Mat img_cur = new_frame_->img_;
    cv::Mat img_ref = ref_ftr->img_;
    for (int y = 0; y < patch_size; ++y)
    {
      for (int x = 0; x < patch_size; ++x) //, ++patch_ptr)
      {
        Vector2f px_patch(x - patch_size / 2, y - patch_size / 2);
        px_patch *= (1 << search_level);
        const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
        uint8_t pixel_value = (uint8_t)vk::interpolateMat_8u(img_ref, px_ref[0], px_ref[1]);

        const Vector2f px(A_cur_ref.cast<float>() * px_patch + pc.cast<float>());
        if (px[0] < 0 || px[1] < 0 || px[0] >= img_cur.cols - 1 || px[1] >= img_cur.rows - 1)
          continue;
        else
        {
          int col = int(px[0]);
          int row = int(px[1]);
          it[width * row + col] = pixel_value;
        }
      }
    }
  }
  cv::Mat ref_cur_combine;
  cv::Mat ref_cur_combine_normal;
  cv::Mat ref_cur_combine_error;

  cv::hconcat(result, new_frame_->img_, ref_cur_combine);
  cv::hconcat(result_normal, new_frame_->img_, ref_cur_combine_normal);

  cv::cvtColor(ref_cur_combine, ref_cur_combine, CV_GRAY2BGR);
  cv::cvtColor(ref_cur_combine_normal, ref_cur_combine_normal, CV_GRAY2BGR);
  cv::absdiff(img_photometric_error, result_normal, img_photometric_error);
  cv::hconcat(img_photometric_error, new_frame_->img_, ref_cur_combine_error);

  cv::imwrite(dir + std::to_string(new_frame_->id_) + "_0_" + ".png", ref_cur_combine);
  cv::imwrite(dir + std::to_string(new_frame_->id_) + +"_0_" +
                  "photometric"
                  ".png",
              ref_cur_combine_error);
  cv::imwrite(dir + std::to_string(new_frame_->id_) + "_0_" + "normal" + ".png", ref_cur_combine_normal);
}

void VIOManager::precomputeReferencePatches(int level)
{
  double t1 = omp_get_wtime();
  if (total_points == 0) return;
  MD(1, 2) Jimg;
  MD(2, 3) Jdpi;
  MD(1, 3) Jdphi, Jdp, JdR, Jdt;

  const int H_DIM = total_points * patch_size_total;

  H_sub_inv.resize(H_DIM, 6);
  H_sub_inv.setZero();
  M3D p_w_hat;

  for (int i = 0; i < total_points; i++)
  {
    const int scale = (1 << level);

    VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr || pt->ref_patch == nullptr) continue;
    cv::Mat img = pt->ref_patch->img_;
    if (img.empty()) continue;
    const int img_step = static_cast<int>(img.step);

    double depth((pt->pos_ - pt->ref_patch->pos()).norm());
    V3D pf = snapCameraPointForDeterminism(pt->ref_patch->f_ * depth);
    V2D pc = snapPixelForDeterminism(pt->ref_patch->px_);
    M3D R_ref_w = pt->ref_patch->T_f_w_.rotation_matrix();

    computeProjectionJacobian(pf, Jdpi);
    p_w_hat << SKEW_SYM_MATRX(pt->pos_);

    const float u_ref = pc[0];
    const float v_ref = pc[1];
    const int u_ref_i = floorf(pc[0] / scale) * scale;
    const int v_ref_i = floorf(pc[1] / scale) * scale;
    if (!isPatchGradientInsideImage(u_ref_i, v_ref_i, scale, img.cols, img.rows, patch_size, patch_size_half)) continue;
    const float subpix_u_ref = (u_ref - u_ref_i) / scale;
    const float subpix_v_ref = (v_ref - v_ref_i) / scale;
    const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
    const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
    const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
    const float w_ref_br = subpix_u_ref * subpix_v_ref;

    for (int x = 0; x < patch_size; x++)
    {
      uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half * scale) * img_step + u_ref_i - patch_size_half * scale;
      for (int y = 0; y < patch_size; ++y, img_ptr += scale)
      {
        float du =
            0.5f *
            ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] + w_ref_bl * img_ptr[scale * img_step + scale] +
              w_ref_br * img_ptr[scale * img_step + scale * 2]) -
             (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] + w_ref_bl * img_ptr[scale * img_step - scale] + w_ref_br * img_ptr[scale * img_step]));
        float dv =
            0.5f *
            ((w_ref_tl * img_ptr[scale * img_step] + w_ref_tr * img_ptr[scale + scale * img_step] + w_ref_bl * img_ptr[img_step * scale * 2] +
              w_ref_br * img_ptr[img_step * scale * 2 + scale]) -
             (w_ref_tl * img_ptr[-scale * img_step] + w_ref_tr * img_ptr[-scale * img_step + scale] + w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

        Jimg << du, dv;
        Jimg = Jimg * (1.0 / scale);

        JdR = Jimg * Jdpi * R_ref_w * p_w_hat;
        Jdt = -Jimg * Jdpi * R_ref_w;

        H_sub_inv.block<1, 6>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt;
      }
    }
  }
  has_ref_patch_cache = true;
}

bool VIOManager::updateStateInverse(cv::Mat img, int level)
{
  if (total_points == 0) return false;
  if (state) snapStateForDeterminism(*state);
  if (state_propagat) snapStateForDeterminism(*state_propagat);
  StatesGroup old_state = (*state);
  V2D pc;
  MD(1, 2) Jimg;
  MD(2, 3) Jdpi;
  MD(1, 3) Jdphi, Jdp, JdR, Jdt;
  VectorXd z;
  MatrixXd H_sub;
  bool EKF_end = false;
  bool any_update = false;
  MD(DIM_STATE, DIM_STATE) old_gain = G;
  bool old_any_update = false;
  auto rollback_iteration = [&]() {
    *state = old_state;
    G = old_gain;
    any_update = old_any_update;
  };
  float last_error = std::numeric_limits<float>::max();
  compute_jacobian_time = update_ekf_time = 0.0;
  M3D P_wi_hat;
  bool z_init = true;
  const int H_DIM = total_points * patch_size_total;
  const int img_step = static_cast<int>(img.step);

  z.resize(H_DIM);
  z.setZero();

  H_sub.resize(H_DIM, 7);
  H_sub.setZero();

  for (int iteration = 0; iteration < max_iterations; iteration++)
  {
    double t1 = omp_get_wtime();
    double count_outlier = 0;
    if (has_ref_patch_cache == false) precomputeReferencePatches(level);
    z.setZero();
    H_sub.setZero();
    int n_meas = 0;
    float error = 0.0;
    M3D Rwi(state->rot_end);
    V3D Pwi(state->pos_end);
    P_wi_hat << SKEW_SYM_MATRX(Pwi);
    Rcw = Rci * Rwi.transpose();
    Pcw = -Rci * Rwi.transpose() * Pwi + Pci;

    M3D p_hat;

    for (int i = 0; i < total_points; i++)
    {
      float patch_error = 0.0;

      const int scale = (1 << level);

      VisualPoint *pt = visual_submap->voxel_points[i];

      if (pt == nullptr) continue;

      V3D pf = snapCameraPointForDeterminism(Rcw * pt->pos_ + Pcw);
      pc = snapPixelForDeterminism(cam->world2cam(pf));

      const float u_ref = pc[0];
      const float v_ref = pc[1];
      const int u_ref_i = floorf(pc[0] / scale) * scale;
      const int v_ref_i = floorf(pc[1] / scale) * scale;
      if (!isPatchBilinearInsideImage(u_ref_i, v_ref_i, scale, img.cols, img.rows, patch_size, patch_size_half))
      {
        visual_submap->errors[i] = std::numeric_limits<float>::max();
        continue;
      }
      const float subpix_u_ref = (u_ref - u_ref_i) / scale;
      const float subpix_v_ref = (v_ref - v_ref_i) / scale;
      const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      const float w_ref_br = subpix_u_ref * subpix_v_ref;

      vector<float> P = visual_submap->warp_patch[i];
      ExposurePhotometricModel photometry;
      if (!photometry.initialize(state->inv_expo_time, visual_submap->inv_expo_list[i]))
      {
        z.segment(i * patch_size_total, patch_size_total).setConstant(
            std::numeric_limits<double>::quiet_NaN());
        continue;
      }
      for (int x = 0; x < patch_size; x++)
      {
        uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half * scale) * img_step + u_ref_i - patch_size_half * scale;
        for (int y = 0; y < patch_size; ++y, img_ptr += scale)
        {
          const double current_value = w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] +
              w_ref_bl * img_ptr[scale * img_step] + w_ref_br * img_ptr[scale * img_step + scale];
          const double res = photometry.residual(
              current_value, P[patch_size_total * level + x * patch_size + y]);
          z(i * patch_size_total + x * patch_size + y) = res;
          patch_error += res * res;
          MD(1, 3) J_dR = H_sub_inv.block<1, 3>(i * patch_size_total + x * patch_size + y, 0);
          MD(1, 3) J_dt = H_sub_inv.block<1, 3>(i * patch_size_total + x * patch_size + y, 3);
          JdR = photometry.reference_weight * (J_dR * Rwi + J_dt * P_wi_hat * Rwi);
          Jdt = photometry.reference_weight * J_dt * Rwi;
          H_sub.block<1, 6>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt;
          if (exposure_estimate_en)
            H_sub(i * patch_size_total + x * patch_size + y, 6) =
                photometry.exposureJacobian(current_value, res);
          n_meas++;
        }
      }
      visual_submap->errors[i] = patch_error;
      error += patch_error;
    }

    if (!z.allFinite() || !H_sub.allFinite())
    {
      last_visual_numerical_rejected = true;
      rollback_iteration();
      break;
    }
    if (n_meas < min_update_meas)
    {
      rollback_iteration();
      EKF_end = true;
      break;
    }

    error = error / n_meas;
    if (!std::isfinite(error) || !z.allFinite() || !H_sub.allFinite() ||
        !std::isfinite(img_point_cov) || img_point_cov <= 0.0)
    {
      last_visual_numerical_rejected = true;
      rollback_iteration();
      EKF_end = true;
      break;
    }

    compute_jacobian_time += omp_get_wtime() - t1;

    double t3 = omp_get_wtime();

    if (error <= last_error)
    {
      old_state = (*state);
      old_gain = G;
      old_any_update = any_update;
      last_error = error;

      applyPatchRobustWeights(z, H_sub);
      recordHuberMeasurementInformation(H_sub);
      applyVisualAdaptiveCovarianceWhitening(z, H_sub);
      if (!z.allFinite() || !H_sub.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      if (!applyPoseObservabilityGate(H_sub))
      {
        last_visual_observability_rejected = true;
        rollback_iteration();
        EKF_end = true;
        break;
      }
      auto &&H_sub_T = H_sub.transpose();
      H_T_H.setZero();
      G.setZero();
      H_T_H.block<7, 7>(0, 0) = H_sub_T * H_sub;
      MD(DIM_STATE, DIM_STATE) &&K_1 = (H_T_H + (state->cov / img_point_cov).inverse()).inverse();
      if (!K_1.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      auto &&HTz = H_sub_T * z;
      last_visual_measurement_dof = n_meas;
      last_visual_total_nis = std::max(0.0, (z.squaredNorm() - HTz.dot(K_1.block<7, 7>(0, 0) * HTz)) /
                                                  std::max(img_point_cov, 1e-12));
      last_visual_normalized_nis = last_visual_measurement_dof > 0
                                       ? last_visual_total_nis / last_visual_measurement_dof
                                       : std::numeric_limits<double>::quiet_NaN();
      if (visual_update_normalized_nis_max > 0.0 &&
          (!std::isfinite(last_visual_normalized_nis) ||
           last_visual_normalized_nis > visual_update_normalized_nis_max))
      {
        last_visual_nis_rejected = true;
        rollback_iteration();
        EKF_end = true;
        break;
      }
      auto vec = (*state_propagat) - (*state);
      G.block<DIM_STATE, 7>(0, 0) = K_1.block<DIM_STATE, 7>(0, 0) * H_T_H.block<7, 7>(0, 0);
      MD(DIM_STATE, 1) solution =
          (-K_1.block<DIM_STATE, 7>(0, 0) * HTz + vec - G.block<DIM_STATE, 7>(0, 0) * vec.block<7, 1>(0, 0)).eval();
      if (!solution.allFinite() || !G.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      V3D rot_add = solution.block<3, 1>(0, 0);
      V3D t_add = solution.block<3, 1>(3, 0);
      const double rot_step_deg = rot_add.norm() * 57.3;
      const double trans_step_m = t_add.norm();
      const double max_rot_step_deg = std::max(0.1, max_state_update_rot_deg);
      const double max_trans_step_m = std::max(0.01, max_state_update_trans_m);
      double step_scale = 1.0;
      if (rot_step_deg > max_rot_step_deg) { step_scale = std::min(step_scale, max_rot_step_deg / std::max(rot_step_deg, 1e-6)); }
      if (trans_step_m > max_trans_step_m) { step_scale = std::min(step_scale, max_trans_step_m / std::max(trans_step_m, 1e-6)); }
      if (step_scale < 1.0)
      {
        solution *= step_scale;
        rot_add = solution.block<3, 1>(0, 0);
        t_add = solution.block<3, 1>(3, 0);
      }

      (*state) += solution;
      snapStateForDeterminism(*state);
      if (!finiteVisualState(*state))
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      any_update = true;

      if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f)) { EKF_end = true; }
    }
    else
    {
      rollback_iteration();
      EKF_end = true;
    }

    update_ekf_time += omp_get_wtime() - t3;

    if (iteration == max_iterations || EKF_end) break; 
  }
  return any_update;
}

bool VIOManager::updateState(cv::Mat img, int level)
{
  if (total_points == 0) return false;
  if (state) snapStateForDeterminism(*state);
  if (state_propagat) snapStateForDeterminism(*state_propagat);
  StatesGroup old_state = (*state);

  VectorXd z;
  MatrixXd H_sub;
  bool EKF_end = false;
  bool any_update = false;
  MD(DIM_STATE, DIM_STATE) old_gain = G;
  bool old_any_update = false;
  auto rollback_iteration = [&]() {
    *state = old_state;
    G = old_gain;
    any_update = old_any_update;
  };
  double last_error = std::numeric_limits<double>::max();

  const int H_DIM = total_points * patch_size_total;
  const int img_step = static_cast<int>(img.step);
  z.resize(H_DIM);
  z.setZero();
  H_sub.resize(H_DIM, 7);
  H_sub.setZero();

  for (int iteration = 0; iteration < max_iterations; iteration++)
  {
    double t1 = omp_get_wtime();
    z.setZero();
    H_sub.setZero();

    M3D Rwi(state->rot_end);
    V3D Pwi(state->pos_end);
    Rcw = Rci * Rwi.transpose();
    Pcw = -Rci * Rwi.transpose() * Pwi + Pci;
    Jdp_dt = Rci * Rwi.transpose();
    
    int n_meas = 0;
    // int max_threads = omp_get_max_threads();
    // int desired_threads = std::min(max_threads, total_points);
    // omp_set_num_threads(desired_threads);
  
    #ifdef MP_EN
      omp_set_num_threads(MP_PROC_NUM);
      #pragma omp parallel for if(!deterministic_visual_update_en) reduction(+:n_meas)
    #endif
    for (int i = 0; i < total_points; i++)
    {
      // printf("thread is %d, i=%d, i address is %p\n", omp_get_thread_num(), i, &i);
      MD(1, 2) Jimg;
      MD(2, 3) Jdpi;
      MD(1, 3) Jdphi, Jdp, JdR, Jdt;

      float patch_error = 0.0;
      int search_level = visual_submap->search_levels[i];
      int pyramid_level = level + search_level;
      int scale = (1 << pyramid_level);
      float inv_scale = 1.0f / scale;

      VisualPoint *pt = visual_submap->voxel_points[i];

      if (pt == nullptr) continue;

      V3D pf = snapCameraPointForDeterminism(Rcw * pt->pos_ + Pcw);
      V2D pc = snapPixelForDeterminism(cam->world2cam(pf));

      computeProjectionJacobian(pf, Jdpi);
      M3D p_hat;
      p_hat << SKEW_SYM_MATRX(pf);

      float u_ref = pc[0];
      float v_ref = pc[1];
      int u_ref_i = floorf(pc[0] / scale) * scale;
      int v_ref_i = floorf(pc[1] / scale) * scale;
      if (!isPatchGradientInsideImage(u_ref_i, v_ref_i, scale, img.cols, img.rows, patch_size, patch_size_half))
      {
        visual_submap->errors[i] = std::numeric_limits<float>::max();
        continue;
      }
      float subpix_u_ref = (u_ref - u_ref_i) / scale;
      float subpix_v_ref = (v_ref - v_ref_i) / scale;
      float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      float w_ref_br = subpix_u_ref * subpix_v_ref;

      vector<float> P = visual_submap->warp_patch[i];
      double inv_ref_expo = visual_submap->inv_expo_list[i];
      ExposurePhotometricModel photometry;
      if (!photometry.initialize(state->inv_expo_time, inv_ref_expo))
      {
        z.segment(i * patch_size_total, patch_size_total).setConstant(
            std::numeric_limits<double>::quiet_NaN());
        continue;
      }
      // ROS_ERROR("inv_ref_expo: %.3lf, state->inv_expo_time: %.3lf\n", inv_ref_expo, state->inv_expo_time);

      for (int x = 0; x < patch_size; x++)
      {
        uint8_t *img_ptr = (uint8_t *)img.data + (v_ref_i + x * scale - patch_size_half * scale) * img_step + u_ref_i - patch_size_half * scale;
        for (int y = 0; y < patch_size; ++y, img_ptr += scale)
        {
          float du =
              0.5f *
              ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] + w_ref_bl * img_ptr[scale * img_step + scale] +
                w_ref_br * img_ptr[scale * img_step + scale * 2]) -
               (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] + w_ref_bl * img_ptr[scale * img_step - scale] + w_ref_br * img_ptr[scale * img_step]));
          float dv =
              0.5f *
              ((w_ref_tl * img_ptr[scale * img_step] + w_ref_tr * img_ptr[scale + scale * img_step] + w_ref_bl * img_ptr[img_step * scale * 2] +
                w_ref_br * img_ptr[img_step * scale * 2 + scale]) -
               (w_ref_tl * img_ptr[-scale * img_step] + w_ref_tr * img_ptr[-scale * img_step + scale] + w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

          Jimg << du, dv;
          Jimg = Jimg * photometry.current_weight;
          Jimg = Jimg * inv_scale;
          Jdphi = Jimg * Jdpi * p_hat;
          Jdp = -Jimg * Jdpi;
          JdR = Jdphi * Jdphi_dR + Jdp * Jdp_dR;
          Jdt = Jdp * Jdp_dt;

          double cur_value =
              w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] + w_ref_bl * img_ptr[scale * img_step] + w_ref_br * img_ptr[scale * img_step + scale];
          double res = photometry.residual(cur_value, P[patch_size_total * level + x * patch_size + y]);

          z(i * patch_size_total + x * patch_size + y) = res;

          patch_error += res * res;
          n_meas += 1;

          if (exposure_estimate_en) { H_sub.block<1, 7>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt,
              photometry.exposureJacobian(cur_value, res); }
          else { H_sub.block<1, 6>(i * patch_size_total + x * patch_size + y, 0) << JdR, Jdt; }
        }
      }
      visual_submap->errors[i] = patch_error;
    }

    if (!z.allFinite() || !H_sub.allFinite())
    {
      last_visual_numerical_rejected = true;
      rollback_iteration();
      break;
    }
    if (n_meas < min_update_meas)
    {
      rollback_iteration();
      EKF_end = true;
      break;
    }

    // ponytail: reuse the unweighted residuals; a float OpenMP reduction can
    // change the uphill/rollback decision with thread completion order.
    const double error = z.squaredNorm() / n_meas;
    if (!std::isfinite(error) || !z.allFinite() || !H_sub.allFinite() ||
        !std::isfinite(img_point_cov) || img_point_cov <= 0.0)
    {
      last_visual_numerical_rejected = true;
      rollback_iteration();
      EKF_end = true;
      break;
    }

    compute_jacobian_time += omp_get_wtime() - t1;

    double t3 = omp_get_wtime();

    if (error <= last_error)
    {
      old_state = (*state);
      old_gain = G;
      old_any_update = any_update;
      last_error = error;

      applyPatchRobustWeights(z, H_sub);
      recordHuberMeasurementInformation(H_sub);
      applyVisualAdaptiveCovarianceWhitening(z, H_sub);
      if (!z.allFinite() || !H_sub.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      if (!applyPoseObservabilityGate(H_sub))
      {
        last_visual_observability_rejected = true;
        rollback_iteration();
        EKF_end = true;
        break;
      }
      auto &&H_sub_T = H_sub.transpose();
      H_T_H.setZero();
      G.setZero();
      H_T_H.block<7, 7>(0, 0) = H_sub_T * H_sub;
      MD(DIM_STATE, DIM_STATE) &&K_1 = (H_T_H + (state->cov / img_point_cov).inverse()).inverse();
      if (!K_1.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      auto &&HTz = H_sub_T * z;
      last_visual_measurement_dof = n_meas;
      last_visual_total_nis = std::max(0.0, (z.squaredNorm() - HTz.dot(K_1.block<7, 7>(0, 0) * HTz)) /
                                                  std::max(img_point_cov, 1e-12));
      last_visual_normalized_nis = last_visual_measurement_dof > 0
                                       ? last_visual_total_nis / last_visual_measurement_dof
                                       : std::numeric_limits<double>::quiet_NaN();
      if (visual_update_normalized_nis_max > 0.0 &&
          (!std::isfinite(last_visual_normalized_nis) ||
           last_visual_normalized_nis > visual_update_normalized_nis_max))
      {
        last_visual_nis_rejected = true;
        rollback_iteration();
        EKF_end = true;
        break;
      }
      auto vec = (*state_propagat) - (*state);
      G.block<DIM_STATE, 7>(0, 0) = K_1.block<DIM_STATE, 7>(0, 0) * H_T_H.block<7, 7>(0, 0);
      MD(DIM_STATE, 1)
      solution = -K_1.block<DIM_STATE, 7>(0, 0) * HTz + vec - G.block<DIM_STATE, 7>(0, 0) * vec.block<7, 1>(0, 0);
      if (!solution.allFinite() || !G.allFinite())
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }

      V3D rot_add = solution.block<3, 1>(0, 0);
      V3D t_add = solution.block<3, 1>(3, 0);
      const double rot_step_deg = rot_add.norm() * 57.3;
      const double trans_step_m = t_add.norm();
      const double max_rot_step_deg = std::max(0.1, max_state_update_rot_deg);
      const double max_trans_step_m = std::max(0.01, max_state_update_trans_m);
      double step_scale = 1.0;
      if (rot_step_deg > max_rot_step_deg) { step_scale = std::min(step_scale, max_rot_step_deg / std::max(rot_step_deg, 1e-6)); }
      if (trans_step_m > max_trans_step_m) { step_scale = std::min(step_scale, max_trans_step_m / std::max(trans_step_m, 1e-6)); }
      if (step_scale < 1.0)
      {
        solution *= step_scale;
        rot_add = solution.block<3, 1>(0, 0);
        t_add = solution.block<3, 1>(3, 0);
      }

      (*state) += solution;
      snapStateForDeterminism(*state);
      if (!finiteVisualState(*state))
      {
        last_visual_numerical_rejected = true;
        rollback_iteration();
        break;
      }
      any_update = true;

      auto &&expo_add = solution.block<1, 1>(6, 0);
      if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f))  EKF_end = true;
    }
    else
    {
      rollback_iteration();
      EKF_end = true;
    }

    update_ekf_time += omp_get_wtime() - t3;

    if (iteration == max_iterations || EKF_end) break;
  }
  // if (state->inv_expo_time < 0.0)  {ROS_ERROR("reset expo time!!!!!!!!!!\n"); state->inv_expo_time = 0.0;}
  return any_update;
}

void VIOManager::updateFrameState(StatesGroup state)
{
  M3D Rwi(state.rot_end);
  V3D Pwi(state.pos_end);
  Rcw = Rci * Rwi.transpose();
  Pcw = -Rci * Rwi.transpose() * Pwi + Pci;
  new_frame_->T_f_w_ = SE3(Rcw, Pcw);
}

void VIOManager::restoreVisualShadowProductionState(const StatesGroup &before)
{
  *state = before;
  updateFrameState(*state);
}

void VIOManager::plotTrackedPoints()
{
  int total_points = visual_submap->voxel_points.size();
  if (total_points == 0) return;
  // int inlier_count = 0;
  // for (int i = 0; i < img_cp.rows / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Poaint2f(0, grid_size * i), cv::Point2f(img_cp.cols, grid_size * i), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.cols / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(grid_size * i, 0), cv::Point2f(grid_size * i, img_cp.rows), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.rows / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(0, grid_size * i), cv::Point2f(img_cp.cols, grid_size * i), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.cols / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(grid_size * i, 0), cv::Point2f(grid_size * i, img_cp.rows), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  for (int i = 0; i < total_points; i++)
  {
    VisualPoint *pt = visual_submap->voxel_points[i];
    V2D pc = snapPixelForDeterminism(new_frame_->w2c(pt->pos_));

    if (visual_submap->errors[i] <= visual_submap->propa_errors[i])
    {
      // inlier_count++;
      cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 7, cv::Scalar(0, 255, 0), -1, 8); // Green Sparse Align tracked
    }
    else
    {
      cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 7, cv::Scalar(255, 0, 0), -1, 8); // Blue Sparse Align tracked
    }
  }
  // std::string text = std::to_string(inlier_count) + " " + std::to_string(total_points);
  // cv::Point2f origin;
  // origin.x = img_cp.cols - 110;
  // origin.y = 20;
  // cv::putText(img_cp, text, origin, cv::FONT_HERSHEY_COMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, 8, 0);
}

V3F VIOManager::getInterpolatedPixel(cv::Mat img, V2D pc)
{
  pc = snapPixelForDeterminism(pc);
  const float u_ref = pc[0];
  const float v_ref = pc[1];
  const int u_ref_i = floorf(pc[0]);
  const int v_ref_i = floorf(pc[1]);
  const int img_step = static_cast<int>(img.step);
  const float subpix_u_ref = (u_ref - u_ref_i);
  const float subpix_v_ref = (v_ref - v_ref_i);
  const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
  const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
  const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
  const float w_ref_br = subpix_u_ref * subpix_v_ref;
  uint8_t *img_ptr = (uint8_t *)img.data + v_ref_i * img_step + u_ref_i * 3;
  float B = w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[0 + 3] + w_ref_bl * img_ptr[img_step] + w_ref_br * img_ptr[img_step + 0 + 3];
  float G = w_ref_tl * img_ptr[1] + w_ref_tr * img_ptr[1 + 3] + w_ref_bl * img_ptr[1 + img_step] + w_ref_br * img_ptr[img_step + 1 + 3];
  float R = w_ref_tl * img_ptr[2] + w_ref_tr * img_ptr[2 + 3] + w_ref_bl * img_ptr[2 + img_step] + w_ref_br * img_ptr[img_step + 2 + 3];
  V3F pixel(B, G, R);
  return pixel;
}

void VIOManager::dumpDataForColmap()
{
  static int cnt = 1;
  std::ostringstream ss;
  ss << std::setw(5) << std::setfill('0') << cnt;
  std::string cnt_str = ss.str();
  std::string image_path = std::string(ROOT_DIR) + "Log/Colmap/images/" + cnt_str + ".png";
  
  cv::Mat img_rgb_undistort;
  pinhole_cam->undistortImage(img_rgb, img_rgb_undistort);
  cv::imwrite(image_path, img_rgb_undistort);
  
  Eigen::Quaterniond q(new_frame_->T_f_w_.rotation_matrix());
  Eigen::Vector3d t = new_frame_->T_f_w_.translation();
  fout_colmap << cnt << " "
            << std::fixed << std::setprecision(6)  // 保证浮点数精度为6位
            << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << " "
            << t.x() << " " << t.y() << " " << t.z() << " "
            << 1 << " "  // CAMERA_ID (假设相机ID为1)
            << cnt_str << ".png" << std::endl;
  fout_colmap << "0.0 0.0 -1" << std::endl;
  cnt++;
}


// 添加辅助函数：反对称矩阵
Eigen::Matrix3d VIOManager::skewSymmetric(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d S;
    S << 0, -v(2), v(1),
         v(2), 0, -v(0),
         -v(1), v(0), 0;
    return S;
}

// 添加辅助函数：指数映射
Eigen::Matrix3d VIOManager::Exp(const Eigen::Vector3d& w)
{
    double theta = w.norm();
    if (theta < 1e-10) {
        return Eigen::Matrix3d::Identity();
    }
    Eigen::Matrix3d W = skewSymmetric(w / theta);
    return Eigen::Matrix3d::Identity() + sin(theta) * W + (1 - cos(theta)) * W * W;
}

void VIOManager::detect_qr(cv::Mat img)
{
  const double t_aruco_begin = omp_get_wtime();
  aruco_time_detect_markers = 0.0;
  aruco_time_draw = 0.0;
  aruco_time_group_gate = 0.0;
  aruco_time_pose_estimate = 0.0;
  aruco_time_pnp = 0.0;
  aruco_board_candidates = 0;
  aruco_board_accepted = 0;
  current_landmark_observations_.clear();

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners, rejected_candidates;
  const double t_detect_begin = omp_get_wtime();
  cv::aruco::detectMarkers(img, dictionary_, corners, ids, parameters_,
                           rejected_candidates);
  aruco_time_detect_markers = omp_get_wtime() - t_detect_begin;
  if (ids.empty())
  {
    aruco_time_total = omp_get_wtime() - t_aruco_begin;
    return;
  }

  const double t_draw_begin = omp_get_wtime();
  draw_qr(ids, corners, rejected_candidates);
  aruco_time_draw = omp_get_wtime() - t_draw_begin;

  const double t_pnp_begin = omp_get_wtime();
  if (legacy_same_id_mode_)
  {
    const auto results = legacy_board_adapter_.estimate(
        current_visual_time, ids, corners, cameraMatrix_, distCoeffs_);
    for (const auto &result : results)
    {
      current_landmark_observations_.push_back(result.observation);
      const auto &d = result.diagnostic;
      legacy_association_file_ << std::setprecision(12)
          << current_visual_time << ',' << d.landmark_id << ','
          << d.detected_markers << ',' << d.assignment_count << ','
          << d.feasible_assignment_count << ',';
      for (std::size_t i = 0; i < d.selected_slots.size(); ++i)
      {
        if (i) legacy_association_file_ << '|';
        legacy_association_file_ << d.selected_slots[i];
      }
      legacy_association_file_ << ',' << d.best_rmse_px << ','
          << d.second_assignment_rmse_px << ',' << d.assignment_gap_px
          << ',' << d.assignment_ratio << ',' << d.pnp_feasible << ','
          << d.factor_admitted << ',' << d.reason << '\n';
      if (++legacy_association_pending_rows_ >= aruco_diagnostics_flush_rows)
      {
        legacy_association_file_.flush();
        legacy_association_pending_rows_ = 0;
      }
    }
  }
  else
    current_landmark_observations_ = landmark_frontend_.estimate(
        current_visual_time, ids, corners, cameraMatrix_, distCoeffs_);
  aruco_time_pnp = omp_get_wtime() - t_pnp_begin;
  aruco_board_candidates =
      static_cast<int>(current_landmark_observations_.size());

  for (const landmark::LandmarkObservation &observation :
       current_landmark_observations_)
  {
    if (observation.pose_valid)
    {
      ++aruco_board_accepted;
      ROS_DEBUG("[Aruco] t=%.6f landmark=%d markers=%d corners=%d method=%s candidates=%d selected=%d rmse=%.3f second=%.3f gap=%.3f distance=%.3f angle=%.2f area=%.1f covariance=%s pose_valid=1",
                observation.timestamp,
                observation.landmark_id,
                observation.visible_marker_count,
                observation.visible_corner_count,
                observation.pnp_method.c_str(),
                observation.pnp_candidate_count,
                observation.selected_candidate_index,
                observation.reprojection_rmse_px,
                observation.second_candidate_rmse_px,
                observation.candidate_rmse_gap_px,
                observation.estimated_distance_m,
                observation.view_angle_deg,
                observation.visible_corner_hull_area_px2,
                observation.covariance_method.c_str());
    }
    else
    {
      ROS_WARN_THROTTLE(
          2.0,
          "[Aruco] landmark=%d markers=%d corners=%d method=%s pnp=%d pose_valid=0 reason=%s",
          observation.landmark_id,
          observation.visible_marker_count,
          observation.visible_corner_count,
          observation.pnp_method.c_str(),
          static_cast<int>(observation.pnp_success),
          observation.reject_reason.c_str());
    }
  }
  aruco_time_total = omp_get_wtime() - t_aruco_begin;
}
void VIOManager::draw_qr(
  std::vector<int>& ids, 
  std::vector<std::vector<cv::Point2f>>& corners, 
  std::vector<std::vector<cv::Point2f>>& rejectedCandidates)
{
  // 绘制检测到的标签
  //if (ids.size() > 0) cv::aruco::drawDetectedMarkers(imageCopy_, corners, ids);

  // 遍历每一个 Aruco 标记
  for (size_t i = 0; i < ids.size(); i++)
  {
      // 获取当前 marker 的四个角点 [4个点, 2坐标(x,y)]，数据类型是 float
      std::vector<cv::Point2f> cornerPts = corners[i];

      // 将 float 型的角点转换为 int（OpenCV 绘图函数一般用 int）
      cv::Point2i pt1 = cv::Point2i(static_cast<int>(cornerPts[0].x), static_cast<int>(cornerPts[0].y));
      cv::Point2i pt2 = cv::Point2i(static_cast<int>(cornerPts[1].x), static_cast<int>(cornerPts[1].y));
      cv::Point2i pt3 = cv::Point2i(static_cast<int>(cornerPts[2].x), static_cast<int>(cornerPts[2].y));
      cv::Point2i pt4 = cv::Point2i(static_cast<int>(cornerPts[3].x), static_cast<int>(cornerPts[3].y));

      // 绘制 Aruco 方框的 4 条边 —— 使用 绿色 (BGR: 0, 255, 0)
      cv::line(img_cp, pt1, pt2, cv::Scalar(0, 255, 0), 2); // 上边
      cv::line(img_cp, pt2, pt3, cv::Scalar(0, 255, 0), 2); // 右边
      cv::line(img_cp, pt3, pt4, cv::Scalar(0, 255, 0), 2); // 下边
      cv::line(img_cp, pt4, pt1, cv::Scalar(0, 255, 0), 2); // 左边

      // 计算中心点
      cv::Point2f center(0, 0);
      for (const auto& p : cornerPts)
          center += p;
      center *= (1.0 / 4.0);  // 计算中心点

      int id = ids[i];
      
      // 修改文本内容和位置
      std::string label = "id = " + std::to_string(id);
      
      // 计算文本大小，用于精确定位
      int baseline = 0;
      cv::Size textSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 2, &baseline);
      
      // 计算文本位置：中心靠右（向右偏移文本宽度的一半）
      cv::Point2i textPos(static_cast<int>(center.x) + textSize.width/4, 
                        static_cast<int>(center.y));
      
      cv::putText(img_cp, 
                label,  // 修改为 "id=数字" 格式
                textPos, 
                cv::FONT_HERSHEY_SIMPLEX, 
                0.5, 
                cv::Scalar(0, 255, 0),  // 绿色
                2);
  }

  // 绘制被拒绝的候选区域（红色）
  if (!rejectedCandidates.empty()) 
  {
      for (const auto& candidate : rejectedCandidates) {
          // 将点转换为整数坐标
          std::vector<cv::Point> intPoints;
          for (const auto& point : candidate) {
              intPoints.push_back(cv::Point(static_cast<int>(point.x), 
                                        static_cast<int>(point.y)));
          }
          
          // 绘制多边形轮廓（红色，线宽2像素）
          cv::polylines(img_cp, intPoints, true, cv::Scalar(0, 0, 255), 2);
          
          // 可选：绘制角点（蓝色圆点）
          for (const auto& point : candidate) {
              cv::circle(img_cp, point, 5, cv::Scalar(255, 0, 0), -1);
          }
      }
  }

}

void VIOManager::logLandmarkDiagnostic(
    const landmark::LandmarkObservation &observation,
    const std::string &stage,
    const std::string &reason,
    double nis, int dof)
{
  if (!landmark_diagnostics_file_.is_open()) return;
  auto csvText = [](std::string text) {
    std::replace(text.begin(), text.end(), ',', ';');
    std::replace(text.begin(), text.end(), '\n', ' ');
    return text;
  };
  std::ostringstream marker_ids;
  for (size_t i = 0; i < observation.visible_marker_ids.size(); ++i)
  {
    if (i) marker_ids << '|';
    marker_ids << observation.visible_marker_ids[i];
  }
  const Eigen::Vector3d &t = observation.T_camera_landmark.translation();
  const Eigen::Quaterniond q(observation.T_camera_landmark.linear());
  const landmark::Matrix6d &covariance =
      observation.pose_covariance_camera;
  const double rotation_trace = covariance.topLeftCorner<3, 3>().trace();
  const double translation_trace = covariance.bottomRightCorner<3, 3>().trace();
  landmark_diagnostics_file_ << std::setprecision(12)
      << observation.timestamp << ',' << observation.landmark_id << ','
      << marker_ids.str() << ',' << observation.visible_marker_count << ','
      << observation.visible_corner_count << ','
      << t.x() << ',' << t.y() << ',' << t.z() << ','
      << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ','
      << observation.board_normal_camera.x() << ','
      << observation.board_normal_camera.y() << ','
      << observation.board_normal_camera.z() << ','
      << observation.estimated_distance_m << ','
      << observation.view_angle_deg << ','
      << observation.visible_corner_hull_area_px2 << ','
      << observation.reprojection_rmse_px << ','
      << csvText(observation.pnp_method) << ','
      << observation.pnp_candidate_count << ','
      << observation.selected_candidate_index << ','
      << observation.best_candidate_rmse_px << ','
      << observation.second_candidate_rmse_px << ','
      << observation.candidate_rmse_gap_px << ','
      << observation.candidate_rmse_ratio << ','
      << observation.positive_depth << ',' << observation.front_facing << ','
      << observation.pose_valid << ',' << observation.covariance_valid << ','
      << csvText(observation.covariance_method) << ','
      << rotation_trace << ',' << translation_trace << ','
      << csvText(stage) << ',' << csvText(reason) << ','
      << nis << ',' << dof << '\n';
  if (++landmark_diagnostics_pending_rows_ >= aruco_diagnostics_flush_rows)
  {
    landmark_diagnostics_file_.flush();
    landmark_diagnostics_pending_rows_ = 0;
  }
}

void VIOManager::routeLandmarkObservations()
{
  const landmark::RouteResult result = landmark_observation_router_.route(
      current_landmark_observations_,
      [this](const landmark::LandmarkObservationRouter::Batch &) {
        updateStateWithBoardObservation(false);
      },
      [this](const landmark::LandmarkObservationRouter::Batch &) {
        updateStateWithBoardObservation(true);
      },
      [this](const landmark::LandmarkObservationRouter::Batch &batch) {
        for (const auto &observation : batch)
        {
          if (!observation.pose_valid || !observation.covariance_valid)
          {
            logLandmarkDiagnostic(observation, "GLOBAL_INPUT_REJECT",
                                  "INVALID_FRONTEND_OBSERVATION",
                                  std::numeric_limits<double>::quiet_NaN(), 0);
            continue;
          }
          if (!persistent_landmark_backend_)
          {
            logLandmarkDiagnostic(observation, "GLOBAL_INPUT_REJECT",
                                  "GLOBAL_BACKEND_UNAVAILABLE",
                                  std::numeric_limits<double>::quiet_NaN(), 0);
            continue;
          }
          if (next_landmark_observation_id_ == 0)
          {
            logLandmarkDiagnostic(observation, "GLOBAL_INPUT_REJECT",
                                  "OBSERVATION_ID_EXHAUSTED",
                                  std::numeric_limits<double>::quiet_NaN(), 0);
            continue;
          }
          landmark::GlobalLandmarkInput input;
          input.observation_id = next_landmark_observation_id_++;
          input.observation = observation;
          input.local_pose_timestamp = observation.timestamp;
          input.local_pose_reference.linear() = state->rot_end;
          input.local_pose_reference.translation() = state->pos_end;
          input.local_pose_covariance = state->cov.block<6, 6>(0, 0);
          input.raw_lio_weak_geometry = lidar_degenerated;
          input.camera_extrinsic_id = "active_Rci_Pci";
          const M3D R_ic = Rci.transpose();
          const V3D p_ic = -R_ic * Pci;
          input.T_body_camera.linear() = R_ic;
          input.T_body_camera.translation() = p_ic;
          input.landmark_initial_guess.linear() =
              state->rot_end * R_ic * observation.T_camera_landmark.linear();
          input.landmark_initial_guess.translation() = state->pos_end +
              state->rot_end * (p_ic + R_ic *
              observation.T_camera_landmark.translation());
          input.landmark_initial_covariance =
              landmark::initializeLandmarkCovariance(
                  input.local_pose_covariance,
                  observation.pose_covariance_camera,
                  state->rot_end, R_ic, p_ic,
                  observation.T_camera_landmark.translation());
          std::string reason;
          const bool accepted = persistent_landmark_backend_->submit(input, &reason);
          logLandmarkDiagnostic(observation,
                                accepted ? "GLOBAL_INPUT_QUEUED" : "GLOBAL_INPUT_REJECT",
                                reason, std::numeric_limits<double>::quiet_NaN(), 0);
          if (!accepted)
            ROS_WARN_THROTTLE(2.0, "[Aruco] global input id=%lu landmark=%d rejected=%s",
                              static_cast<unsigned long>(input.observation_id),
                              observation.landmark_id, reason.c_str());
        }
      });
  if (result.accepted) return;

  for (const landmark::LandmarkObservation &observation :
       current_landmark_observations_)
    logLandmarkDiagnostic(observation, "ROUTER_REJECT", result.reason,
                          std::numeric_limits<double>::quiet_NaN(), 0);
  ROS_WARN_THROTTLE(
      2.0, "[Aruco] fusion_mode=%s rejected %zu observations: %s; no fallback consumer was invoked",
      landmark::fusionModeName(result.mode),
      current_landmark_observations_.size(), result.reason.c_str());
}

void VIOManager::updateStateWithBoardObservation(bool apply_esikf_update)
{
  if (current_landmark_observations_.empty()) return;
  bool state_changed = false;
  const M3D R_ic = Rci.transpose();
  const V3D p_ic = -R_ic * Pci;

  for (const landmark::LandmarkObservation &observation :
       current_landmark_observations_)
  {
    auto reject = [&](const std::string &stage, const std::string &reason,
                      double nis = std::numeric_limits<double>::quiet_NaN(),
                      int dof = 0) {
      logLandmarkDiagnostic(observation, stage, reason, nis, dof);
      ROS_DEBUG("[Aruco] landmark=%d stage=%s rejected=%s markers=%d",
                observation.landmark_id, stage.c_str(), reason.c_str(),
                observation.visible_marker_count);
    };

    if (!observation.pose_valid)
    {
      reject("FRONTEND_REJECT", observation.reject_reason);
      continue;
    }
    if (!observation.covariance_valid)
    {
      reject("COVARIANCE_REJECT", observation.covariance_reason);
      continue;
    }
    if (observation.view_angle_deg > aruco_max_view_angle_deg)
    {
      reject("QUALITY_REJECT", "view_angle_above_limit");
      continue;
    }
    if (observation.visible_corner_hull_area_px2 <
        aruco_min_visible_hull_area_px2)
    {
      reject("QUALITY_REJECT", "visible_corner_hull_area_below_limit");
      continue;
    }

    const int board_id = observation.landmark_id;
    const M3D R_wi(state->rot_end);
    const V3D p_wi(state->pos_end);
    const landmark::Matrix6d robot_pose_covariance =
        state->cov.block<6, 6>(0, 0);
    auto flag_it = board_world_flag_.find(board_id);
    if (flag_it == board_world_flag_.end())
    {
      board_world_flag_[board_id] = false;
      board_world_positions_[board_id] = Eigen::Vector3d::Zero();
      board_world_orientations_[board_id] = Eigen::Matrix3d::Identity();
      board_world_covariances_[board_id] =
          landmark::Matrix6d::Constant(
              std::numeric_limits<double>::quiet_NaN());
      flag_it = board_world_flag_.find(board_id);
    }

    const landmark::MeasurementLinearization estimate =
        landmark::linearizeLandmarkMeasurement(
            R_wi, p_wi, R_ic, p_ic,
            observation.T_camera_landmark.linear(),
            observation.T_camera_landmark.translation(),
            flag_it->second ? board_world_orientations_[board_id]
                            : Eigen::Matrix3d::Identity(),
            flag_it->second ? board_world_positions_[board_id]
                            : Eigen::Vector3d::Zero());

    if (!flag_it->second)
    {
      if (observation.visible_marker_count <
          aruco_initialization_min_markers)
      {
        reject("INITIALIZATION_REJECT", "insufficient_markers_for_initialization");
        continue;
      }
      board_world_positions_[board_id] =
          estimate.p_world_landmark_estimate;
      board_world_orientations_[board_id] =
          estimate.R_world_landmark_estimate;
      board_world_covariances_[board_id] =
          landmark::initializeLandmarkCovariance(
              robot_pose_covariance, observation.pose_covariance_camera,
              R_wi, R_ic, p_ic,
              observation.T_camera_landmark.translation());
      if (!board_world_covariances_[board_id].allFinite())
      {
        board_world_positions_[board_id].setZero();
        board_world_orientations_[board_id].setIdentity();
        reject("INITIALIZATION_REJECT", "initialized_covariance_nonfinite");
        continue;
      }
      board_world_flag_[board_id] = true;
      logLandmarkDiagnostic(observation,
                            apply_esikf_update ? "LEGACY_INITIALIZED"
                                               : "OBSERVE_ONLY_INITIALIZED",
                            "first_observation_covariance_propagated",
                            std::numeric_limits<double>::quiet_NaN(), 0);
      ROS_INFO("[Aruco] landmark=%d initialized markers=%d covariance=%s",
               board_id, observation.visible_marker_count,
               observation.covariance_method.c_str());
      continue;
    }

    if (observation.visible_marker_count < 4 &&
        (!aruco_partial_fusion_en ||
         observation.visible_marker_count < aruco_partial_min_markers))
    {
      reject("FUSION_POLICY_REJECT",
             aruco_partial_fusion_en ? "below_partial_min_markers"
                                     : "partial_fusion_disabled");
      continue;
    }
    const auto covariance_it = board_world_covariances_.find(board_id);
    if (covariance_it == board_world_covariances_.end() ||
        !covariance_it->second.allFinite())
    {
      reject("COVARIANCE_REJECT", "landmark_prior_covariance_invalid");
      continue;
    }

    const bool use_orientation_update = aruco_use_orientation_update;
    const landmark::Matrix6d repeated_covariance =
        landmark::repeatedObservationCovariance(
            observation.pose_covariance_camera, covariance_it->second,
            estimate.R_world_camera,
            observation.T_camera_landmark.linear(),
            estimate.R_world_landmark_estimate,
            estimate.residual.head<3>());
    Eigen::VectorXd residual;
    Eigen::MatrixXd H;
    Eigen::MatrixXd measurement_covariance;
    int dof = use_orientation_update ? 6 : 3;
    if (use_orientation_update)
    {
      residual = estimate.residual;
      H = estimate.H;
      measurement_covariance = repeated_covariance;
    }
    else
    {
      residual = estimate.residual.tail<3>();
      H = estimate.H.bottomRows<3>();
      measurement_covariance =
          repeated_covariance.bottomRightCorner<3, 3>();
    }

    const Eigen::MatrixXd innovation_covariance =
        H * robot_pose_covariance * H.transpose() +
        measurement_covariance;
    const double nis_threshold =
        landmark::chiSquareThreshold(dof, aruco_nis_confidence);
    const landmark::NisResult nis = landmark::evaluateNis(
        residual, innovation_covariance, nis_threshold,
        aruco_nis_max_condition);
    if (!nis.valid || !nis.accepted)
    {
      reject("NIS_REJECT", nis.reason, nis.value, dof);
      continue;
    }

    // NIS is primary. These legacy geometric limits remain only as a
    // secondary safety layer with explicit reasons.
    const double position_error_norm = estimate.residual.tail<3>().norm();
    const double orientation_error_deg =
        estimate.residual.head<3>().norm() * 180.0 / M_PI;
    const Eigen::Vector3d n_est =
        estimate.R_world_landmark_estimate.col(2).normalized();
    const Eigen::Vector3d n_ref =
        board_world_orientations_[board_id].col(2).normalized();
    const double normal_error_deg = std::acos(std::clamp(
        n_est.dot(n_ref), -1.0, 1.0)) * 180.0 / M_PI;
    if (position_error_norm > aruco_max_position_residual)
    {
      reject("SECONDARY_GATE_REJECT", "position_residual_above_limit",
             nis.value, dof);
      continue;
    }
    if (normal_error_deg > aruco_normal_gate_deg)
    {
      reject("SECONDARY_GATE_REJECT", "normal_residual_above_limit",
             nis.value, dof);
      continue;
    }
    if (use_orientation_update &&
        orientation_error_deg > aruco_max_orientation_residual_deg)
    {
      reject("SECONDARY_GATE_REJECT", "orientation_residual_above_limit",
             nis.value, dof);
      continue;
    }

    if (!apply_esikf_update)
    {
      logLandmarkDiagnostic(observation, "OBSERVE_ONLY_NIS_ACCEPT",
                            "diagnostic_only_no_state_update",
                            nis.value, dof);
      continue;
    }

    Eigen::LDLT<Eigen::MatrixXd> innovation_ldlt(
        0.5 * (innovation_covariance + innovation_covariance.transpose()));
    if (innovation_ldlt.info() != Eigen::Success)
    {
      reject("NUMERICAL_REJECT", "innovation_factorization_failed",
             nis.value, dof);
      continue;
    }
    const Eigen::MatrixXd K =
        innovation_ldlt.solve(H * robot_pose_covariance).transpose();
    Eigen::VectorXd dx = K * residual;
    if (!K.allFinite() || !dx.allFinite())
    {
      reject("NUMERICAL_REJECT", "kalman_solution_nonfinite",
             nis.value, dof);
      continue;
    }

    const double rot_step_deg = dx.head<3>().norm() * 180.0 / M_PI;
    const double trans_step_m = dx.tail<3>().norm();
    const double max_rot_step_deg =
        std::max(0.1, aruco_update_max_rot_step_deg);
    const double max_trans_step_m =
        std::max(0.01, aruco_update_max_trans_step_m);
    double step_scale = 1.0;
    if (rot_step_deg > max_rot_step_deg)
      step_scale = std::min(
          step_scale, max_rot_step_deg / std::max(rot_step_deg, 1e-9));
    if (trans_step_m > max_trans_step_m)
      step_scale = std::min(
          step_scale, max_trans_step_m / std::max(trans_step_m, 1e-9));
    if (step_scale < 1.0) dx *= step_scale;

    state->rot_end =
        state->rot_end * landmark::so3Exp(dx.head<3>());
    state->pos_end += dx.tail<3>();
    const landmark::Matrix6d I_KH =
        landmark::Matrix6d::Identity() - K * H;
    state->cov.block<6, 6>(0, 0) =
        I_KH * robot_pose_covariance * I_KH.transpose() +
        K * measurement_covariance * K.transpose();
    state->cov.block<6, 6>(0, 0) =
        0.5 * (state->cov.block<6, 6>(0, 0) +
               state->cov.block<6, 6>(0, 0).transpose());
    state_changed = true;
    logLandmarkDiagnostic(
        observation,
        observation.visible_marker_count == 4 ? "LEGACY_FULL_FUSION_ACCEPT"
                                              : "LEGACY_PARTIAL_FUSION_ACCEPT",
        step_scale < 1.0 ? "accepted_step_limited" : "accepted",
        nis.value, dof);
    ROS_DEBUG("[Aruco] landmark=%d fused mode=%s markers=%d NIS=%.3f/%.3f",
              board_id, use_orientation_update ? "SE3" : "POSITION",
              observation.visible_marker_count, nis.value, nis_threshold);
  }

  if (state_changed)
  {
    snapStateForDeterminism(*state);
    updateFrameState(*state);
  }
}

void VIOManager::processFrame(cv::Mat &img, vector<pointWithVar> &pg,
                              const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &feat_map,
                              double img_time, bool tracking_only_dry_run)
{
  last_visual_update_accepted = false;
  last_visual_innovation_rejected = false;
  current_visual_process_begin_wall_time = omp_get_wtime();
  last_visual_map_supply = VisualMapSupplyDiagnostics();
  last_visual_adaptive_covariance_shadow = VisualAdaptiveCovarianceShadowDiagnostics();
  const StatesGroup state_before_frame = *state;
  const size_t map_points_before_frame = getVisualPointCount();
  const size_t map_voxels_before_frame = this->feat_map.size();
  const size_t warp_cache_before_frame = warp_map.size();
  const int frame_counter_before_frame = Frame::frame_counter_;
  const int processed_frame_count_before_frame = frame_count;
  const double guard_time_before_frame = last_visual_guard_time;
  const bool guard_pos_valid_before_frame = has_last_visual_guard_pos;
  const V3D guard_pos_before_frame = last_visual_guard_pos;
  current_visual_tracking_only_dry_run = tracking_only_dry_run;
  current_visual_frame_mode = tracking_only_dry_run
      ? "TRACKING_ONLY_DRY_RUN" : "NORMAL_LIDAR_SUPPORTED";
  current_visual_time = img_time;
  last_visual_nis_rejected = false;
  last_visual_numerical_rejected = false;
  last_visual_observability_rejected = false;
  last_visual_measurement_dof = 0;
  last_visual_total_nis = std::numeric_limits<double>::quiet_NaN();
  last_visual_normalized_nis = std::numeric_limits<double>::quiet_NaN();
  last_visual_rotation_min_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  last_visual_rotation_max_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  last_visual_rotation_condition = std::numeric_limits<double>::quiet_NaN();
  last_visual_translation_min_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  last_visual_translation_max_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  last_visual_translation_condition = std::numeric_limits<double>::quiet_NaN();
  last_visual_observability_suppressed_directions = 0;
  last_visual_pose_observability = VisualPoseObservabilityDiagnostics();
  last_visual_huber_pose_information_trace = std::numeric_limits<double>::quiet_NaN();
  last_visual_weighted_pose_information_trace = std::numeric_limits<double>::quiet_NaN();
  last_visual_suppressed_pose_information_trace = std::numeric_limits<double>::quiet_NaN();
  last_visual_candidate_patches = 0;
  last_visual_patch_quality_rejects = 0;
  last_visual_search_level_low_contrast_retries = 0;
  last_visual_search_level_low_contrast_recovered = 0;
  last_visual_depth_discontinuity_rejects = 0;
  last_visual_normal_uninitialized_rejects = 0;
  last_visual_warp_invalid_candidates = 0;
  last_visual_warp_invalid_image_rejects = 0;
  last_visual_warp_nonfinite_matrix_rejects = 0;
  last_visual_warp_nonfinite_coordinate_rejects = 0;
  last_visual_warp_oob_rejects = 0;
  last_visual_ncc_rejects = 0;
  last_visual_photometric_rejects = 0;
  last_visual_ref_age_count = 0;
  last_visual_ref_age_sum = 0;
  last_visual_ref_age_max = 0;
  last_visual_ncc_pass_ref_age_count = 0;
  last_visual_ncc_pass_ref_age_sum = 0;
  last_visual_ncc_pass_ref_age_max = 0;
  last_visual_tracked_ref_age_count = 0;
  last_visual_tracked_ref_age_sum = 0;
  last_visual_tracked_ref_age_max = 0;
  last_visual_converged_ref_candidates = 0;
  last_visual_reference_refreshes = 0;
  last_visual_map_pg_size = 0;
  last_visual_map_candidate_slots = 0;
  last_visual_map_patch_rejects = 0;
  last_visual_map_added_points = 0;
  last_visual_map_insert_reject_invalid = 0;
  last_visual_map_insert_reject_voxel_full = 0;
  last_visual_map_insert_reject_voxel_cap = 0;
  last_visual_map_evicted_points = 0;
  last_visual_map_evicted_voxels = 0;
  last_visual_map_points_at_retrieve = getVisualPointCount();
  last_visual_map_voxels_at_retrieve = this->feat_map.size();
  last_visual_projected_candidates = 0;
  last_visual_inside_image_candidates = 0;
  last_visual_good_tile_candidates = 0;
  last_visual_grid_candidates = 0;
  last_visual_fov_fallback_added_grid_candidates = 0;
  last_visual_occupied_good_tiles = 0;
  last_visual_occupied_tile_ratio = 0.0;
  last_visual_horizontal_coverage = 0.0;
  last_visual_vertical_coverage = 0.0;
  last_visual_tracked_gate_pass = false;
  last_visual_relaxed_track_gate_pass = false;
  last_visual_degeneracy_relaxed_track_gate_pass = false;
  last_visual_adaptive_covariance_relaxed_candidate = false;
  last_visual_adaptive_covariance_relaxed_gate_pass = false;
  current_visual_adaptive_covariance_relaxed_update = false;
  current_visual_adaptive_point_scales.clear();
  last_visual_adaptive_scale_distribution = VisualScalarDistribution();
  last_visual_adaptive_ncc_distribution = VisualScalarDistribution();
  last_visual_adaptive_photo_distribution = VisualScalarDistribution();
  last_visual_adaptive_depth_distribution = VisualScalarDistribution();
  last_visual_adaptive_search_level_hist = {{0, 0, 0}};
  last_visual_degeneracy_constrained_step_m = 0.0;
  last_image_quality_reject_reason = "none";
  auto rememberVisualGuardPose = [&]()
  {
    last_visual_guard_time = img_time;
    if (state)
    {
      last_visual_guard_pos = state->pos_end;
      has_last_visual_guard_pos = true;
    }
  };

  if (width != img.cols || height != img.rows)
  {
    if (img.empty()) printf("[ VIO ] Empty Image!\n");
    cv::resize(img, img, cv::Size(img.cols * image_resize_factor, img.rows * image_resize_factor), 0, 0, CV_INTER_LINEAR);
  }
  img_rgb = img.clone();
  img_cp = img.clone();

  if (img.channels() == 3) cv::cvtColor(img, img, CV_BGR2GRAY);

  // Optional contiguous copy for deterministic replay experiments.
  if (deterministic_contiguous_image_copy_en)
  {
    cv::Mat tmp(img.rows, img.cols, CV_8UC1);
    uint8_t *src = img.data;
    uint8_t *dst = tmp.data;
    int src_step = (int)img.step;
    int dst_step = (int)tmp.step;
    for (int r = 0; r < img.rows; r++)
      for (int c = 0; c < img.cols; c++)
        dst[r * dst_step + c] = src[r * src_step + c];
    img = tmp;
  }

  new_frame_.reset(new Frame(cam, img));
  if (tracking_only_dry_run)
  {
    // ponytail: dry-run frames intentionally reuse the next normal frame id;
    // no observation survives this call, so normal reference ages stay exact.
    Frame::frame_counter_ = frame_counter_before_frame;
  }
  updateFrameState(*state);

  auto assert_tracking_only_invariants = [&]()
  {
    if (!tracking_only_dry_run) return;
    const double state_delta = ((*state) - state_before_frame).norm();
    const double covariance_delta = (state->cov - state_before_frame.cov).cwiseAbs().maxCoeff();
    const double guard_position_delta = (last_visual_guard_pos - guard_pos_before_frame).norm();
    const bool unchanged =
        state_delta == 0.0 && covariance_delta == 0.0 &&
        getVisualPointCount() == map_points_before_frame &&
        this->feat_map.size() == map_voxels_before_frame &&
        warp_map.size() == warp_cache_before_frame &&
        Frame::frame_counter_ == frame_counter_before_frame &&
        frame_count == processed_frame_count_before_frame &&
        last_visual_guard_time == guard_time_before_frame &&
        has_last_visual_guard_pos == guard_pos_valid_before_frame &&
        guard_position_delta == 0.0;
    if (unchanged) return;
    std::ostringstream error;
    error << "tracking-only dry-run mutated persistent state: state=" << state_delta
          << " cov=" << covariance_delta
          << " map_points=" << map_points_before_frame << "->" << getVisualPointCount()
          << " map_voxels=" << map_voxels_before_frame << "->" << this->feat_map.size()
          << " warp_cache=" << warp_cache_before_frame << "->" << warp_map.size()
          << " frame_counter=" << frame_counter_before_frame << "->" << Frame::frame_counter_
          << " processed_frames=" << processed_frame_count_before_frame << "->" << frame_count
          << " guard_position=" << guard_position_delta;
    ROS_FATAL_STREAM(error.str());
    throw std::runtime_error(error.str());
  };

  const double t_quality_begin = omp_get_wtime();
  bool image_quality_reject = false;
  double saturated_fraction = 0.0;
  double max_tile_saturated_fraction = 0.0;
  double dark_fraction = 0.0;
  double intensity_std = 0.0;
  last_image_usable_tiles = 0;
  last_image_unusable_tiles = 0;
  last_image_overexposed_tiles = 0;
  last_image_underexposed_tiles = 0;
  last_image_low_contrast_tiles = 0;
  last_image_usable_tile_ratio = 0.0;
  last_image_usable_horizontal_coverage = 0.0;
  last_image_usable_vertical_coverage = 0.0;
  last_image_global_saturation_fail = false;
  last_image_global_dark_fail = false;
  last_image_global_contrast_fail = false;
  image_quality_usable_tiles.clear();
  if (!img.empty())
  {
    cv::Mat mean, stddev;
    cv::meanStdDev(img, mean, stddev);
    intensity_std = stddev.at<double>(0, 0);

    cv::Mat saturated_mask, dark_mask;
    const int sat_threshold = std::min(255, std::max(0, image_quality_saturated_pixel_value));
    const int dark_threshold = std::min(255, std::max(0, image_quality_dark_pixel_value));
    cv::compare(img, sat_threshold, saturated_mask, cv::CMP_GE);
    cv::compare(img, dark_threshold, dark_mask, cv::CMP_LE);

    const double pixel_count = static_cast<double>(img.rows) * static_cast<double>(img.cols);
    if (pixel_count > 0.0)
    {
      saturated_fraction = static_cast<double>(cv::countNonZero(saturated_mask)) / pixel_count;
      dark_fraction = static_cast<double>(cv::countNonZero(dark_mask)) / pixel_count;
    }

    const int tile_rows = std::max(1, image_quality_tile_rows);
    const int tile_cols = std::max(1, image_quality_tile_cols);
    image_quality_mask_width = img.cols;
    image_quality_mask_height = img.rows;
    image_quality_usable_tiles.assign(tile_rows * tile_cols, 0);
    for (int tile_r = 0; tile_r < tile_rows; ++tile_r)
    {
      const int y0 = tile_r * img.rows / tile_rows;
      const int y1 = (tile_r + 1) * img.rows / tile_rows;
      if (y1 <= y0) continue;
      for (int tile_c = 0; tile_c < tile_cols; ++tile_c)
      {
        const int x0 = tile_c * img.cols / tile_cols;
        const int x1 = (tile_c + 1) * img.cols / tile_cols;
        if (x1 <= x0) continue;

        const cv::Rect tile_roi(x0, y0, x1 - x0, y1 - y0);
        const double tile_pixel_count = static_cast<double>(tile_roi.width) * static_cast<double>(tile_roi.height);
        const double tile_saturated_fraction =
            tile_pixel_count > 0.0 ? static_cast<double>(cv::countNonZero(saturated_mask(tile_roi))) / tile_pixel_count : 0.0;
        const double tile_dark_fraction =
            tile_pixel_count > 0.0 ? static_cast<double>(cv::countNonZero(dark_mask(tile_roi))) / tile_pixel_count : 0.0;
        cv::Mat tile_mean, tile_stddev;
        cv::meanStdDev(img(tile_roi), tile_mean, tile_stddev);
        const double tile_intensity_std = tile_stddev.at<double>(0, 0);
        const bool overexposed = tile_saturated_fraction > image_quality_max_tile_saturated_fraction;
        const bool underexposed = tile_dark_fraction > image_quality_max_dark_fraction;
        const bool low_contrast = tile_intensity_std < image_quality_min_intensity_std;
        const bool usable = !overexposed && !underexposed && !low_contrast;
        image_quality_usable_tiles[tile_r * tile_cols + tile_c] = usable ? 1 : 0;
        last_image_overexposed_tiles += overexposed;
        last_image_underexposed_tiles += underexposed;
        last_image_low_contrast_tiles += low_contrast;
        last_image_usable_tiles += usable;
        max_tile_saturated_fraction = std::max(max_tile_saturated_fraction, tile_saturated_fraction);
      }
    }
    const int tile_count = tile_rows * tile_cols;
    last_image_unusable_tiles = tile_count - last_image_usable_tiles;
    last_image_usable_tile_ratio =
        tile_count > 0 ? static_cast<double>(last_image_usable_tiles) / tile_count : 0.0;
    int usable_rows = 0;
    int usable_cols = 0;
    for (int tile_r = 0; tile_r < tile_rows; ++tile_r)
      usable_rows += std::any_of(image_quality_usable_tiles.begin() + tile_r * tile_cols,
                                image_quality_usable_tiles.begin() + (tile_r + 1) * tile_cols,
                                [](uint8_t usable) { return usable != 0; });
    for (int tile_c = 0; tile_c < tile_cols; ++tile_c)
    {
      bool col_usable = false;
      for (int tile_r = 0; tile_r < tile_rows; ++tile_r)
        col_usable = col_usable || image_quality_usable_tiles[tile_r * tile_cols + tile_c] != 0;
      usable_cols += col_usable;
    }
    last_image_usable_horizontal_coverage = static_cast<double>(usable_cols) / tile_cols;
    last_image_usable_vertical_coverage = static_cast<double>(usable_rows) / tile_rows;
    assert(last_image_usable_tiles + last_image_unusable_tiles == tile_count);

    last_image_global_saturation_fail = saturated_fraction > image_quality_max_saturated_fraction;
    last_image_global_dark_fail = dark_fraction > image_quality_max_dark_fraction;
    last_image_global_contrast_fail = intensity_std < image_quality_min_intensity_std;
    if (image_quality_gate_en && image_quality_tile_mask_en)
    {
      const bool too_few_tiles =
          last_image_usable_tile_ratio < std::max(0.0, image_quality_min_usable_tile_ratio);
      const bool insufficient_coverage =
          last_image_usable_horizontal_coverage < std::max(0.0, image_quality_min_usable_horizontal_coverage) ||
          last_image_usable_vertical_coverage < std::max(0.0, image_quality_min_usable_vertical_coverage);
      image_quality_reject = too_few_tiles || insufficient_coverage;
      if (too_few_tiles && insufficient_coverage)
        last_image_quality_reject_reason = "insufficient_usable_tiles_and_coverage";
      else if (too_few_tiles)
        last_image_quality_reject_reason = "insufficient_usable_tiles";
      else if (insufficient_coverage)
        last_image_quality_reject_reason = "insufficient_usable_tile_coverage";
    }
    else if (image_quality_gate_en)
    {
      const bool tile_fail = max_tile_saturated_fraction > image_quality_max_tile_saturated_fraction;
      const int failure_count = static_cast<int>(last_image_global_saturation_fail) +
          static_cast<int>(tile_fail) + static_cast<int>(last_image_global_dark_fail) +
          static_cast<int>(last_image_global_contrast_fail);
      image_quality_reject = failure_count > 0;
      if (failure_count > 1) last_image_quality_reject_reason = "multiple_image_quality";
      else if (last_image_global_saturation_fail) last_image_quality_reject_reason = "global_saturation";
      else if (tile_fail) last_image_quality_reject_reason = "tile_saturation";
      else if (last_image_global_dark_fail) last_image_quality_reject_reason = "global_dark";
      else if (last_image_global_contrast_fail) last_image_quality_reject_reason = "global_low_contrast";
    }
  }
  last_image_saturated_fraction = saturated_fraction;
  last_image_max_tile_saturated_fraction = max_tile_saturated_fraction;
  last_image_dark_fraction = dark_fraction;
  last_image_contrast = intensity_std;

  if (image_quality_reject)
  {
    if (tracking_only_dry_run)
    {
      last_visual_map_total_points_after = getVisualPointCount();
      last_visual_map_voxels_after = this->feat_map.size();
      logVisualFunnel("tracking_only_dry_run_bad_image_quality", false, false, false);
      assert_tracking_only_invariants();
      return;
    }
    resetGrid();
    current_landmark_observations_.clear();
    aruco_time_detect_markers = 0.0;
    aruco_time_draw = 0.0;
    aruco_time_group_gate = 0.0;
    aruco_time_pose_estimate = 0.0;
    aruco_time_pnp = 0.0;
    aruco_time_total = 0.0;
    aruco_time_update = 0.0;
    aruco_board_candidates = 0;
    aruco_board_accepted = 0;

    const double vio_time_now = omp_get_wtime() - t_quality_begin;
    frame_count++;
    ave_total = ave_total * (frame_count - 1) / frame_count + vio_time_now / frame_count;

    const bool print_console =
        console_timing_print_en &&
        ((frame_count % std::max(1, console_timing_print_stride)) == 0);
    if (print_console)
    {
      printf("[ VIO ] Skip visual update: bad image quality (sat=%.3f/%.3f, tile_sat=%.3f/%.3f, dark=%.3f/%.3f, std=%.3f/%.3f), total=%.6f s.\n",
             saturated_fraction,
             image_quality_max_saturated_fraction,
             max_tile_saturated_fraction,
             image_quality_max_tile_saturated_fraction,
             dark_fraction,
             image_quality_max_dark_fraction,
             intensity_std,
             image_quality_min_intensity_std,
             vio_time_now);
    }
    {
      auto formatDouble6 = [](double value)
      {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(6) << value;
        return oss.str();
      };

      std::vector<std::string> lines;
      std::ostringstream oss;
      oss << "[ VIO ] Skip visual update: bad image quality"
          << " sat=" << formatDouble6(saturated_fraction) << "/" << formatDouble6(image_quality_max_saturated_fraction)
          << " tile_sat=" << formatDouble6(max_tile_saturated_fraction) << "/" << formatDouble6(image_quality_max_tile_saturated_fraction)
          << " dark=" << formatDouble6(dark_fraction) << "/" << formatDouble6(image_quality_max_dark_fraction)
          << " std=" << formatDouble6(intensity_std) << "/" << formatDouble6(image_quality_min_intensity_std)
          << " total=" << formatDouble6(vio_time_now);
      lines.push_back(oss.str());
      appendTimingLogLines(lines);
    }
    logVisualDelta(img_time, 0, saturated_fraction, max_tile_saturated_fraction,
                   intensity_std, "bad_image_quality", state_before_frame,
                   *state, last_visual_total_nis, false);
    logVisualFunnel("bad_image_quality", false, false, false);
    rememberVisualGuardPose();
    return;
  }
  
  resetGrid();

  double t1 = omp_get_wtime();

  retrieveFromVisualSparseMap(img, pg, feat_map);
  updateTrackedSpatialCoverage();
  if (!tracking_only_dry_run && visual_adaptive_covariance_shadow_en)
    evaluateVisualAdaptiveCovarianceShadow(img);
  const double t_retrieve = omp_get_wtime() - t1;

  if (tracking_only_dry_run)
  {
    last_visual_map_total_points_after = getVisualPointCount();
    last_visual_map_voxels_after = this->feat_map.size();
    logVisualFunnel("tracking_only_dry_run", false, false, false);
    assert_tracking_only_invariants();
    return;
  }

  const bool run_aruco_this_frame = aruco_landmarks_en && (aruco_process_stride <= 1 || (frame_count % aruco_process_stride == 0));
  if (run_aruco_this_frame)
  {
    detect_qr(img);
  }
  else
  {
    current_landmark_observations_.clear();
    aruco_time_detect_markers = 0.0;
    aruco_time_draw = 0.0;
    aruco_time_group_gate = 0.0;
    aruco_time_pose_estimate = 0.0;
    aruco_time_pnp = 0.0;
    aruco_time_total = 0.0;
    aruco_board_candidates = 0;
    aruco_board_accepted = 0;
  }

  const bool low_track_force_update =
      low_track_force_update_stride > 0 &&
      total_points >= low_track_force_min_points &&
      (frame_count % low_track_force_update_stride == 0);
  const bool normal_track_gate_pass = total_points >= min_retrieve_points;
  last_visual_adaptive_covariance_relaxed_candidate =
      visual_adaptive_covariance_relaxed_en && !normal_track_gate_pass &&
      total_points >= visual_adaptive_covariance_relaxed_min_points &&
      total_points < min_retrieve_points;
  last_visual_adaptive_covariance_relaxed_gate_pass =
      last_visual_adaptive_covariance_relaxed_candidate &&
      last_visual_occupied_good_tiles >= relaxed_min_occupied_good_tiles &&
      last_visual_horizontal_coverage >= relaxed_min_horizontal_coverage &&
      last_visual_vertical_coverage >= relaxed_min_vertical_coverage;
  current_visual_adaptive_covariance_relaxed_update =
      last_visual_adaptive_covariance_relaxed_gate_pass;
  if (total_points >= 15 || (timing_log_enable && total_points > 0))
    prepareVisualAdaptiveCovarianceDiagnostics(
        current_visual_adaptive_covariance_relaxed_update);
  const bool regular_relaxed_track_gate_pass =
      visual_spatial_coverage_gate_en && !normal_track_gate_pass &&
      total_points >= relaxed_min_retrieve_points &&
      last_visual_occupied_good_tiles >= relaxed_min_occupied_good_tiles &&
      last_image_usable_tile_ratio >= relaxed_min_good_tile_ratio &&
      last_visual_horizontal_coverage >= relaxed_min_horizontal_coverage &&
      last_visual_vertical_coverage >= relaxed_min_vertical_coverage;
  last_visual_degeneracy_relaxed_track_gate_pass =
      degeneracy_relaxed_track_gate_en && lidar_degenerated && !normal_track_gate_pass &&
      total_points >= degeneracy_relaxed_min_retrieve_points &&
      last_visual_occupied_good_tiles >= degeneracy_relaxed_min_occupied_good_tiles &&
      last_image_usable_tile_ratio >= degeneracy_relaxed_min_good_tile_ratio &&
      last_visual_horizontal_coverage >= degeneracy_relaxed_min_horizontal_coverage &&
      last_visual_vertical_coverage >= degeneracy_relaxed_min_vertical_coverage;
  last_visual_relaxed_track_gate_pass =
      regular_relaxed_track_gate_pass || last_visual_degeneracy_relaxed_track_gate_pass ||
      last_visual_adaptive_covariance_relaxed_gate_pass;
  last_visual_tracked_gate_pass = normal_track_gate_pass || last_visual_relaxed_track_gate_pass;
  const bool skip_visual_ekf = !last_visual_tracked_gate_pass && !low_track_force_update;
  const bool print_console =
      console_timing_print_en &&
      ((frame_count % std::max(1, console_timing_print_stride)) == 0);
  const std::string track_gate_skip_reason =
      ((visual_adaptive_covariance_relaxed_en &&
        total_points >= visual_adaptive_covariance_relaxed_min_points) ||
       (visual_spatial_coverage_gate_en && total_points >= relaxed_min_retrieve_points)) ?
          "insufficient_tracked_spatial_coverage" : "low_tracked_points";
  double t2 = omp_get_wtime();

  const StatesGroup state_before_visual_update = *state;
  const MD(DIM_STATE, DIM_STATE) cov_before_visual_update = state->cov;
  bool visual_update_rejected_by_guard = false;
  std::string visual_update_reject_reason;
  double visual_update_trans_m = 0.0;
  double visual_update_rot_deg = 0.0;
  double visual_update_backward_m = 0.0;
  double visual_update_correction_backward_m = 0.0;
  double visual_update_lateral_m = 0.0;
  double visual_update_backward_limit_m = visual_update_max_backward_m;
  double visual_update_lateral_limit_m = visual_update_max_lateral_m;
  double visual_update_exposure_delta = 0.0;
  double visual_update_velocity_mps = 0.0;
  double visual_update_acc_bias_mps2 = 0.0;
  double visual_update_gyro_bias_rps = 0.0;
  bool visual_ekf_updated = false;

  if (!skip_visual_ekf)
  {
    if (low_track_force_update && total_points < min_retrieve_points)
    {
      printf("[ VIO ] Force EKF update under low tracks (%d < %d), stride=%d, min_force_pts=%d\n",
             total_points, min_retrieve_points, low_track_force_update_stride, low_track_force_min_points);
    }

    const int configured_min_update_meas = min_update_meas;
    if (last_visual_degeneracy_relaxed_track_gate_pass)
      min_update_meas = std::min(min_update_meas,
                                 degeneracy_relaxed_min_retrieve_points * patch_size_total);
    visual_ekf_updated = computeJacobianAndUpdateEKF(img);
    min_update_meas = configured_min_update_meas;
    last_visual_innovation_rejected = visual_update_guard_en && visual_ekf_updated &&
        !last_visual_degeneracy_relaxed_track_gate_pass &&
        unsupportedVisualInnovation(state_before_visual_update);

    if (run_aruco_this_frame && !last_visual_innovation_rejected)
    {
      const double t_aruco_update_begin = omp_get_wtime();
      routeLandmarkObservations();
      aruco_time_update = omp_get_wtime() - t_aruco_update_begin;
    }
    else
    {
      aruco_time_update = 0.0;
    }
  }
  else
  {
    const bool aruco_update_ran = run_aruco_this_frame && !current_landmark_observations_.empty();

    if (aruco_update_ran)
    {
      const double t_aruco_update_begin = omp_get_wtime();
      routeLandmarkObservations();
      aruco_time_update = omp_get_wtime() - t_aruco_update_begin;
    }
    else
    {
      aruco_time_update = 0.0;
    }

    refreshTrackedReferencePatches(img);
    const double t_map_gen_begin = omp_get_wtime();
    generateVisualMapPoints(img, pg);
    pruneVisualMap();
    last_visual_map_total_points_after = getVisualPointCount();
    last_visual_map_voxels_after = this->feat_map.size();
    const double t_map_gen = omp_get_wtime() - t_map_gen_begin;

    const double t_low_exit = omp_get_wtime();
    const double vio_time_now = t_low_exit - t1;
    frame_count++;
    ave_total = ave_total * (frame_count - 1) / frame_count + vio_time_now / frame_count;

    if (print_console)
    {
      printf("[ VIO ] Skip visual EKF update: low tracked points (%d < %d), map-gen=%.6f s, total=%.6f s.\n",
             total_points, min_retrieve_points, t_map_gen, vio_time_now);
      printf("[ VIO ] Visual map gen stats: pg=%d, candidates=%d, patch_reject=%d, added=%d, reject(invalid/full/cap)=%d/%d/%d, evicted(points/voxels)=%d/%d, map_points=%zu->%zu, voxels=%zu->%zu.\n",
             last_visual_map_pg_size,
             last_visual_map_candidate_slots,
             last_visual_map_patch_rejects,
             last_visual_map_added_points,
             last_visual_map_insert_reject_invalid,
             last_visual_map_insert_reject_voxel_full,
             last_visual_map_insert_reject_voxel_cap,
             last_visual_map_evicted_points,
             last_visual_map_evicted_voxels,
             last_visual_map_total_points_before,
             last_visual_map_total_points_after,
             last_visual_map_voxels_before,
             last_visual_map_voxels_after);

      printf("[ VIO Time ] skip-path: retrieve=%.6f, map_gen=%.6f, aruco_detect=%.6f, aruco_update=%.6f, total=%.6f, avg=%.6f\n",
             t_retrieve,
             t_map_gen,
             aruco_time_total,
             aruco_time_update,
             vio_time_now,
             ave_total);

      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;34m|                    VIO Time (Skip Path)                     |\033[0m\n");
      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;34m| %-29s | %-27zu |\033[0m\n", "Sparse Map Size", feat_map.size());
      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "retrieveFromVisualSparseMap", t_retrieve);
      printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "generateVisualMapPoints", t_map_gen);
      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Current Total Time", vio_time_now);
      printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Average Total Time", ave_total);
      printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    }

    if (run_aruco_this_frame)
    {
      aruco_profile_frames++;
      aruco_ave_time_total = aruco_ave_time_total * (aruco_profile_frames - 1) / aruco_profile_frames +
                             (aruco_time_total + aruco_time_update) / aruco_profile_frames;

      if (print_console)
      {
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
        printf("\033[1;35m|                    Aruco Time (Skip Path)                   |\033[0m\n");
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
        printf("\033[1;35m| %-29s | %-27d |\033[0m\n", "Board Candidates", aruco_board_candidates);
        printf("\033[1;35m| %-29s | %-27d |\033[0m\n", "Board Accepted", aruco_board_accepted);
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
        printf("\033[1;35m| %-29s | %-27s |\033[0m\n", "Aruco Stage", "Time (secs)");
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "detectMarkers", aruco_time_detect_markers);
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "draw_qr", aruco_time_draw);
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "group+geometry gates", aruco_time_group_gate);
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "estimatePoseSingleMarkers", aruco_time_pose_estimate);
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "board pose PnP", aruco_time_pnp);
        if (aruco_update_ran)
        {
          printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "state update", aruco_time_update);
        }
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "Current Aruco Total", aruco_time_total + aruco_time_update);
        printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "Average Aruco Total", aruco_ave_time_total);
        printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      }
    }

    {
      vector<string> lines;
      {
        std::ostringstream oss;
        oss << "[ VIO ] Skip visual EKF update: low tracked points (" << total_points << " < "
            << min_retrieve_points << "), map-gen=" << formatDouble6(t_map_gen)
            << " s, total=" << formatDouble6(vio_time_now) << " s.";
        lines.push_back(oss.str());
      }
      {
        std::ostringstream oss;
        oss << "[ VIO ] Visual map gen stats: pg=" << last_visual_map_pg_size
            << ", candidates=" << last_visual_map_candidate_slots
            << ", patch_reject=" << last_visual_map_patch_rejects
            << ", added=" << last_visual_map_added_points
            << ", reject(invalid/full/cap)=" << last_visual_map_insert_reject_invalid
            << "/" << last_visual_map_insert_reject_voxel_full
            << "/" << last_visual_map_insert_reject_voxel_cap
            << ", evicted(points/voxels)=" << last_visual_map_evicted_points
            << "/" << last_visual_map_evicted_voxels
            << ", map_points=" << last_visual_map_total_points_before
            << "->" << last_visual_map_total_points_after
            << ", voxels=" << last_visual_map_voxels_before
            << "->" << last_visual_map_voxels_after << ".";
        lines.push_back(oss.str());
      }
      {
        std::ostringstream oss;
        oss << "[ VIO Time ] skip-path: retrieve=" << formatDouble6(t_retrieve)
            << ", map_gen=" << formatDouble6(t_map_gen)
            << ", aruco_detect=" << formatDouble6(aruco_time_total)
            << ", aruco_update=" << formatDouble6(aruco_time_update)
            << ", total=" << formatDouble6(vio_time_now)
            << ", avg=" << formatDouble6(ave_total);
        lines.push_back(oss.str());
      }
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back("|                    VIO Time (Skip Path)                     |");
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Sparse Map Size", std::to_string(feat_map.size())));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Algorithm Stage", "Time (secs)"));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("retrieveFromVisualSparseMap", formatDouble6(t_retrieve)));
      lines.push_back(makeTableRow("generateVisualMapPoints", formatDouble6(t_map_gen)));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Current Total Time", formatDouble6(vio_time_now)));
      lines.push_back(makeTableRow("Average Total Time", formatDouble6(ave_total)));
      lines.push_back("+-------------------------------------------------------------+");

      if (run_aruco_this_frame)
      {
        lines.push_back("+-------------------------------------------------------------+");
        lines.push_back("|                    Aruco Time (Skip Path)                   |");
        lines.push_back("+-------------------------------------------------------------+");
        lines.push_back(makeTableRow("Board Candidates", std::to_string(aruco_board_candidates)));
        lines.push_back(makeTableRow("Board Accepted", std::to_string(aruco_board_accepted)));
        lines.push_back("+-------------------------------------------------------------+");
        lines.push_back(makeTableRow("Aruco Stage", "Time (secs)"));
        lines.push_back("+-------------------------------------------------------------+");
        lines.push_back(makeTableRow("detectMarkers", formatDouble6(aruco_time_detect_markers)));
        lines.push_back(makeTableRow("draw_qr", formatDouble6(aruco_time_draw)));
        lines.push_back(makeTableRow("group+geometry gates", formatDouble6(aruco_time_group_gate)));
        lines.push_back(makeTableRow("estimatePoseSingleMarkers", formatDouble6(aruco_time_pose_estimate)));
        lines.push_back(makeTableRow("board pose PnP", formatDouble6(aruco_time_pnp)));
        if (aruco_update_ran)
        {
          lines.push_back(makeTableRow("state update", formatDouble6(aruco_time_update)));
        }
        lines.push_back("+-------------------------------------------------------------+");
        lines.push_back(makeTableRow("Current Aruco Total", formatDouble6(aruco_time_total + aruco_time_update)));
        lines.push_back(makeTableRow("Average Aruco Total", formatDouble6(aruco_ave_time_total)));
        lines.push_back("+-------------------------------------------------------------+");
      }

      appendTimingLogLines(lines);
    }

    logVisualDelta(img_time, total_points, saturated_fraction,
                   max_tile_saturated_fraction, intensity_std,
                   aruco_update_ran ? "direct_low_tracks_aruco_only" : track_gate_skip_reason,
                   state_before_visual_update, *state, last_visual_total_nis,
                   aruco_update_ran);
    logVisualFunnel(aruco_update_ran ? "direct_low_tracks_aruco_only" : track_gate_skip_reason,
                    false, false, aruco_update_ran);
    logVisualAdaptiveCovarianceRelaxed(
        aruco_update_ran ? "direct_low_tracks_aruco_only" : track_gate_skip_reason,
        false, false, false, false, state_before_visual_update, *state);

    rememberVisualGuardPose();
    return;
  }

  if (last_visual_degeneracy_relaxed_track_gate_pass && visual_ekf_updated)
  {
    const StatesGroup attempted_state = *state;
    *state = state_before_visual_update;
    state->cov = cov_before_visual_update;
    G.setZero();

    // ponytail: inject only a damped weak-axis position correction here; a full
    // covariance update needs a joint LIO/VIO observability model.
    if (lidar_weak_translation_direction_valid)
    {
      const V3D weak_direction = lidar_weak_translation_direction_world.normalized();
      double constrained_step =
          (attempted_state.pos_end - state_before_visual_update.pos_end).dot(weak_direction) *
          std::max(0.0, degeneracy_visual_position_scale);
      const double max_step = std::max(0.0, degeneracy_visual_max_position_step_m);
      constrained_step = std::max(-max_step, std::min(max_step, constrained_step));
      state->pos_end += constrained_step * weak_direction;
      last_visual_degeneracy_constrained_step_m = std::fabs(constrained_step);
    }
    updateFrameState(*state);
  }

  if (visual_update_guard_en)
  {
    const V3D delta_pos = state->pos_end - state_before_visual_update.pos_end;
    visual_update_trans_m = delta_pos.norm();
    const Eigen::Matrix3d delta_rot = state_before_visual_update.rot_end.transpose() * state->rot_end;
    visual_update_rot_deg = Eigen::AngleAxisd(delta_rot).angle() * 57.29577951308232;
    visual_update_exposure_delta = std::fabs(state->inv_expo_time - state_before_visual_update.inv_expo_time);
    visual_update_velocity_mps = (state->vel_end - state_before_visual_update.vel_end).norm();
    visual_update_acc_bias_mps2 = (state->bias_a - state_before_visual_update.bias_a).norm();
    visual_update_gyro_bias_rps = (state->bias_g - state_before_visual_update.bias_g).norm();

    const double speed = state_before_visual_update.vel_end.norm();
    if (speed > 0.2)
    {
      const V3D vel_dir = state_before_visual_update.vel_end / speed;
      const double signed_forward_m = delta_pos.dot(vel_dir);
      visual_update_correction_backward_m = std::max(0.0, -signed_forward_m);
      visual_update_lateral_m = (delta_pos - signed_forward_m * vel_dir).norm();
      if (has_last_visual_guard_pos)
      {
        const V3D frame_step = state->pos_end - last_visual_guard_pos;
        visual_update_backward_m = std::max(0.0, -frame_step.dot(vel_dir));
      }

      const double visual_guard_dt =
          (last_visual_guard_time >= 0.0 && img_time > last_visual_guard_time) ? img_time - last_visual_guard_time : 0.0;
      if (visual_guard_dt > 1e-4)
      {
        const double predicted_step_m = speed * visual_guard_dt;
        const double backward_by_ratio_m = std::max(0.0, visual_update_max_backward_ratio) * predicted_step_m;
        const double lateral_by_ratio_m = std::max(0.0, visual_update_max_lateral_ratio) * predicted_step_m;
        visual_update_backward_limit_m =
            std::min(std::max(0.0, visual_update_max_backward_m),
                     std::max(std::max(0.0, visual_update_backward_abs_floor_m), backward_by_ratio_m));
        visual_update_lateral_limit_m =
            std::min(std::max(0.0, visual_update_max_lateral_m),
                     std::max(std::max(0.0, visual_update_backward_abs_floor_m), lateral_by_ratio_m));
      }
    }

    const bool finite_state =
        std::isfinite(visual_update_trans_m) &&
        std::isfinite(visual_update_rot_deg) &&
        std::isfinite(visual_update_backward_m) &&
        std::isfinite(visual_update_correction_backward_m) &&
        std::isfinite(visual_update_lateral_m) &&
        std::isfinite(visual_update_exposure_delta) &&
        std::isfinite(visual_update_velocity_mps) &&
        std::isfinite(visual_update_acc_bias_mps2) &&
        std::isfinite(visual_update_gyro_bias_rps) &&
        std::isfinite(state->pos_end[0]) && std::isfinite(state->pos_end[1]) && std::isfinite(state->pos_end[2]) &&
        state->rot_end.allFinite() && state->vel_end.allFinite() &&
        state->bias_a.allFinite() && state->bias_g.allFinite() && state->cov.allFinite() &&
        std::isfinite(state->inv_expo_time) && state->inv_expo_time > 0.0;

    if (!finite_state)
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "non_finite_state";
    }
    else if (last_visual_innovation_rejected)
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "unsupported_visual_innovation";
    }
    else if (visual_update_trans_m > std::max(0.01, visual_update_max_trans_m))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_translation";
    }
    else if (visual_update_rot_deg > std::max(0.1, visual_update_max_rot_deg))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_rotation";
    }
    else if (visual_update_velocity_mps > std::max(0.0, visual_update_max_velocity_increment_mps))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_velocity_change";
    }
    else if (visual_update_acc_bias_mps2 > std::max(0.0, visual_update_max_acc_bias_increment_mps2))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_acc_bias_change";
    }
    else if (visual_update_gyro_bias_rps > std::max(0.0, visual_update_max_gyro_bias_increment_rps))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_gyro_bias_change";
    }
    else if (visual_update_normalized_nis_max > 0.0 && visual_ekf_updated &&
             (!std::isfinite(last_visual_normalized_nis) ||
              last_visual_normalized_nis > visual_update_normalized_nis_max))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_visual_normalized_nis";
    }
    else if (visual_update_backward_m > std::max(0.0, visual_update_backward_limit_m))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "backward_step";
    }
    else if (visual_update_lateral_m > std::max(0.0, visual_update_lateral_limit_m))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "lateral_step";
    }
    else if (exposure_estimate_en && visual_update_exposure_delta > std::max(0.0, visual_update_max_exposure_delta))
    {
      visual_update_rejected_by_guard = true;
      visual_update_reject_reason = "large_exposure_change";
    }

    if (visual_update_rejected_by_guard)
    {
      const StatesGroup attempted_state = *state;
      logVisualDelta(img_time, total_points, saturated_fraction,
                     max_tile_saturated_fraction, intensity_std,
                     visual_update_reject_reason, state_before_visual_update,
                     attempted_state, last_visual_total_nis, false);
      *state = state_before_visual_update;
      state->cov = cov_before_visual_update;
      G.setZero();
      updateFrameState(*state);

      const double vio_time_now = omp_get_wtime() - t1;
      frame_count++;
      ave_total = ave_total * (frame_count - 1) / frame_count + vio_time_now / frame_count;

      if (print_console)
      {
        printf("[ VIO ] Reject visual update by guard (%s): dtrans=%.3f/%.3f m, drot=%.3f/%.3f deg, step_back=%.3f/%.3f m, corr_back=%.3f m, lat=%.3f/%.3f m, dexpo=%.3f/%.3f, total=%.6f s.\n",
               visual_update_reject_reason.c_str(),
               visual_update_trans_m, visual_update_max_trans_m,
               visual_update_rot_deg, visual_update_max_rot_deg,
               visual_update_backward_m, visual_update_backward_limit_m,
               visual_update_correction_backward_m,
               visual_update_lateral_m, visual_update_lateral_limit_m,
               visual_update_exposure_delta, visual_update_max_exposure_delta,
               vio_time_now);
      }

      {
        vector<string> lines;
        std::ostringstream oss;
        oss << "[ VIO ] Reject visual update by guard (" << visual_update_reject_reason
            << "): dtrans=" << formatDouble6(visual_update_trans_m) << "/" << formatDouble6(visual_update_max_trans_m)
            << " m, drot=" << formatDouble6(visual_update_rot_deg) << "/" << formatDouble6(visual_update_max_rot_deg)
            << " deg, step_back=" << formatDouble6(visual_update_backward_m) << "/" << formatDouble6(visual_update_backward_limit_m)
            << " m, corr_back=" << formatDouble6(visual_update_correction_backward_m)
            << " m, lat=" << formatDouble6(visual_update_lateral_m) << "/" << formatDouble6(visual_update_lateral_limit_m)
            << " m, dexpo=" << formatDouble6(visual_update_exposure_delta) << "/" << formatDouble6(visual_update_max_exposure_delta)
            << ", total=" << formatDouble6(vio_time_now) << " s.";
        lines.push_back(oss.str());
        appendTimingLogLines(lines);
      }

      logVisualFunnel(visual_update_reject_reason, true, true, false);
      logVisualAdaptiveCovarianceRelaxed(
          visual_update_reject_reason, true, false, true, true,
          state_before_visual_update, attempted_state);
      rememberVisualGuardPose();
      return;
    }
  }

  // Keep an explicit guard to avoid accidental fall-through if skip-branch
  // return is modified during experiments.
  if (skip_visual_ekf)
  {
    rememberVisualGuardPose();
    return;
  }

  const std::string visual_ekf_skip_reason = last_visual_nis_rejected ? "normalized_nis" :
      (last_visual_observability_rejected ? "observability_reject" :
       (last_visual_numerical_rejected ? "non_finite_visual_update" : "ekf_no_valid_measurement"));
  const StatesGroup visual_candidate_state = *state;
  if (!visual_shadow_no_commit_en)
    logVisualDelta(img_time, total_points, saturated_fraction,
                   max_tile_saturated_fraction, intensity_std,
                   visual_ekf_updated ? "" : visual_ekf_skip_reason,
                   state_before_visual_update, visual_candidate_state,
                   last_visual_total_nis, visual_ekf_updated);

  double t3 = omp_get_wtime();

  generateVisualMapPoints(img, pg);
  
  double t4 = omp_get_wtime();
  
  plotTrackedPoints();

  if (plot_flag) projectPatchFromRefToCur(feat_map);

  double t5 = omp_get_wtime();

  updateVisualMapPoints(img);

  double t6 = omp_get_wtime();

  updateReferencePatch(feat_map);

  pruneVisualMap();
  last_visual_map_total_points_after = getVisualPointCount();
  last_visual_map_voxels_after = this->feat_map.size();

  double t7 = omp_get_wtime();
  
  if(colmap_output_en)  dumpDataForColmap();

  frame_count++;
  ave_total = ave_total * (frame_count - 1) / frame_count + (t7 - t1 - (t5 - t4)) / frame_count;

  // printf("[ VIO ] feat_map.size(): %zu\n", feat_map.size());
  // printf("\033[1;32m[ VIO time ]: current frame: retrieveFromVisualSparseMap time: %.6lf secs.\033[0m\n", t2 - t1);
  // printf("\033[1;32m[ VIO time ]: current frame: computeJacobianAndUpdateEKF time: %.6lf secs, comp H: %.6lf secs, ekf: %.6lf secs.\033[0m\n", t3 - t2, computeH, ekf_time);
  // printf("\033[1;32m[ VIO time ]: current frame: generateVisualMapPoints time: %.6lf secs.\033[0m\n", t4 - t3);
  // printf("\033[1;32m[ VIO time ]: current frame: updateVisualMapPoints time: %.6lf secs.\033[0m\n", t6 - t5);
  // printf("\033[1;32m[ VIO time ]: current frame: updateReferencePatch time: %.6lf secs.\033[0m\n", t7 - t6);
  // printf("\033[1;32m[ VIO time ]: current total time: %.6lf, average total time: %.6lf secs.\033[0m\n", t7 - t1 - (t5 - t4), ave_total);

  // ave_build_residual_time = ave_build_residual_time * (frame_count - 1) / frame_count + (t2 - t1) / frame_count;
  // ave_ekf_time = ave_ekf_time * (frame_count - 1) / frame_count + (t3 - t2) / frame_count;
 
  // cout << BLUE << "ave_build_residual_time: " << ave_build_residual_time << RESET << endl;
  // cout << BLUE << "ave_ekf_time: " << ave_ekf_time << RESET << endl;
  
  if (print_console)
  {
    printf("[ VIO ] Visual map gen stats: pg=%d, candidates=%d, patch_reject=%d, added=%d, reject(invalid/full/cap)=%d/%d/%d, evicted(points/voxels)=%d/%d, map_points=%zu->%zu, voxels=%zu->%zu.\n",
           last_visual_map_pg_size,
           last_visual_map_candidate_slots,
           last_visual_map_patch_rejects,
           last_visual_map_added_points,
           last_visual_map_insert_reject_invalid,
           last_visual_map_insert_reject_voxel_full,
           last_visual_map_insert_reject_voxel_cap,
           last_visual_map_evicted_points,
           last_visual_map_evicted_voxels,
           last_visual_map_total_points_before,
           last_visual_map_total_points_after,
           last_visual_map_voxels_before,
           last_visual_map_voxels_after);

    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m|                         VIO Time                            |\033[0m\n");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m| %-29s | %-27zu |\033[0m\n", "Sparse Map Size", feat_map.size());
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "retrieveFromVisualSparseMap", t_retrieve);
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "computeJacobianAndUpdateEKF", t3 - t2);
    printf("\033[1;32m| %-27s   | %-27lf |\033[0m\n", "-> computeJacobian", compute_jacobian_time);
    printf("\033[1;32m| %-27s   | %-27lf |\033[0m\n", "-> updateEKF", update_ekf_time);
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "generateVisualMapPoints", t4 - t3);
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "updateVisualMapPoints", t6 - t5);
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "updateReferencePatch", t7 - t6);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Current Total Time", t7 - t1 - (t5 - t4));
    printf("\033[1;32m| %-29s | %-27lf |\033[0m\n", "Average Total Time", ave_total);
    printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  }

  if (run_aruco_this_frame)
  {
    aruco_profile_frames++;
    aruco_ave_time_total = aruco_ave_time_total * (aruco_profile_frames - 1) / aruco_profile_frames +
                           (aruco_time_total + aruco_time_update) / aruco_profile_frames;

    if (print_console)
    {
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;35m|                        Aruco Time                           |\033[0m\n");
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;35m| %-29s | %-27d |\033[0m\n", "Board Candidates", aruco_board_candidates);
      printf("\033[1;35m| %-29s | %-27d |\033[0m\n", "Board Accepted", aruco_board_accepted);
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;35m| %-29s | %-27s |\033[0m\n", "Aruco Stage", "Time (secs)");
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "detectMarkers", aruco_time_detect_markers);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "draw_qr", aruco_time_draw);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "group+geometry gates", aruco_time_group_gate);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "estimatePoseSingleMarkers", aruco_time_pose_estimate);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "board pose PnP", aruco_time_pnp);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "state update", aruco_time_update);
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "Current Aruco Total", aruco_time_total + aruco_time_update);
      printf("\033[1;36m| %-29s | %-27lf |\033[0m\n", "Average Aruco Total", aruco_ave_time_total);
      printf("\033[1;35m+-------------------------------------------------------------+\033[0m\n");
    }
  }

  {
    vector<string> lines;
    {
      std::ostringstream oss;
      oss << "[ VIO ] Visual map gen stats: pg=" << last_visual_map_pg_size
          << ", candidates=" << last_visual_map_candidate_slots
          << ", patch_reject=" << last_visual_map_patch_rejects
          << ", added=" << last_visual_map_added_points
          << ", reject(invalid/full/cap)=" << last_visual_map_insert_reject_invalid
          << "/" << last_visual_map_insert_reject_voxel_full
          << "/" << last_visual_map_insert_reject_voxel_cap
          << ", evicted(points/voxels)=" << last_visual_map_evicted_points
          << "/" << last_visual_map_evicted_voxels
          << ", map_points=" << last_visual_map_total_points_before
          << "->" << last_visual_map_total_points_after
          << ", voxels=" << last_visual_map_voxels_before
          << "->" << last_visual_map_voxels_after << ".";
      lines.push_back(oss.str());
    }
    lines.push_back("+-------------------------------------------------------------+");
    lines.push_back("|                         VIO Time                            |");
    lines.push_back("+-------------------------------------------------------------+");
    lines.push_back(makeTableRow("Sparse Map Size", std::to_string(feat_map.size())));
    lines.push_back("+-------------------------------------------------------------+");
    lines.push_back(makeTableRow("Algorithm Stage", "Time (secs)"));
    lines.push_back("+-------------------------------------------------------------+");
    lines.push_back(makeTableRow("retrieveFromVisualSparseMap", formatDouble6(t_retrieve)));
    lines.push_back(makeTableRow("computeJacobianAndUpdateEKF", formatDouble6(t3 - t2)));
    lines.push_back(makeTableRow("-> computeJacobian", formatDouble6(compute_jacobian_time)));
    lines.push_back(makeTableRow("-> updateEKF", formatDouble6(update_ekf_time)));
    lines.push_back(makeTableRow("generateVisualMapPoints", formatDouble6(t4 - t3)));
    lines.push_back(makeTableRow("updateVisualMapPoints", formatDouble6(t6 - t5)));
    lines.push_back(makeTableRow("updateReferencePatch", formatDouble6(t7 - t6)));
    lines.push_back("+-------------------------------------------------------------+");
    lines.push_back(makeTableRow("Current Total Time", formatDouble6(t7 - t1 - (t5 - t4))));
    lines.push_back(makeTableRow("Average Total Time", formatDouble6(ave_total)));
    lines.push_back("+-------------------------------------------------------------+");

    if (run_aruco_this_frame)
    {
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back("|                        Aruco Time                           |");
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Board Candidates", std::to_string(aruco_board_candidates)));
      lines.push_back(makeTableRow("Board Accepted", std::to_string(aruco_board_accepted)));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Aruco Stage", "Time (secs)"));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("detectMarkers", formatDouble6(aruco_time_detect_markers)));
      lines.push_back(makeTableRow("draw_qr", formatDouble6(aruco_time_draw)));
      lines.push_back(makeTableRow("group+geometry gates", formatDouble6(aruco_time_group_gate)));
      lines.push_back(makeTableRow("estimatePoseSingleMarkers", formatDouble6(aruco_time_pose_estimate)));
      lines.push_back(makeTableRow("board pose PnP", formatDouble6(aruco_time_pnp)));
      lines.push_back(makeTableRow("state update", formatDouble6(aruco_time_update)));
      lines.push_back("+-------------------------------------------------------------+");
      lines.push_back(makeTableRow("Current Aruco Total", formatDouble6(aruco_time_total + aruco_time_update)));
      lines.push_back(makeTableRow("Average Aruco Total", formatDouble6(aruco_ave_time_total)));
      lines.push_back("+-------------------------------------------------------------+");
    }

    appendTimingLogLines(lines);
  }
  if (visual_shadow_no_commit_en)
  {
    // ponytail: the visual map remains live so the next frame follows the same
    // frontend lifecycle as normal LIVO; only production state/covariance and
    // the visual-to-LiDAR observation-hint bridge are forbidden to commit.
    restoreVisualShadowProductionState(state_before_visual_update);
    const double state_delta = ((*state) - state_before_visual_update).norm();
    const double covariance_delta =
        (state->cov - cov_before_visual_update).cwiseAbs().maxCoeff();
    if (state_delta != 0.0 || covariance_delta != 0.0)
      throw std::runtime_error("visual shadow failed to restore production state");
    const std::string shadow_reason = visual_ekf_updated
        ? "shadow_no_commit_candidate_accepted"
        : "shadow_no_commit_" + visual_ekf_skip_reason;
    logVisualDelta(img_time, total_points, saturated_fraction,
                   max_tile_saturated_fraction, intensity_std, shadow_reason,
                   state_before_visual_update, visual_candidate_state,
                   last_visual_total_nis, false);
    logVisualFunnel(shadow_reason, true, false, false);
    logVisualAdaptiveCovarianceRelaxed(
        shadow_reason, true, false, false, visual_ekf_updated,
        state_before_visual_update, visual_candidate_state);
    last_visual_update_accepted = false;
  }
  else
  {
    logVisualFunnel(visual_ekf_updated ? "none" : visual_ekf_skip_reason,
                    true, false, visual_ekf_updated);
    logVisualAdaptiveCovarianceRelaxed(
        visual_ekf_updated ? "none" : visual_ekf_skip_reason,
        true, visual_ekf_updated, false, false,
        state_before_visual_update, *state);
    last_visual_update_accepted = visual_ekf_updated;
  }
  rememberVisualGuardPose();
}
