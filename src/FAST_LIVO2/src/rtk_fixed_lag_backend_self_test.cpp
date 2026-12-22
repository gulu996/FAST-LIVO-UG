#include "rtk_fixed_lag_backend.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <functional>
#include <iostream>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fast_livo_backend {

struct RtkFixedLagBackendSelfTestAccess {
  static bool captureOnlyAdmission() {
    RtkFixedLagBackend b;
    b.config_.enable=false; b.config_.save_results=false; b.config_.save_text_log=false;
    b.config_.uwb_factor_backend_en=true;
    auto m=boost::make_shared<uwb_serial_driver::UwbRangeArray>();
    m->protocol="H743_FRAME7_V2_CAPTURE_ONLY"; m->header.stamp=ros::Time(10,0);
    m->timestamp_source=m->HOST_RECEIVE_LOCAL;
    m->timestamp_uncertainty_ns=std::numeric_limits<uint64_t>::max();
    m->mapping_state="RECEIVE_TIME_MAPPED";
    uwb_serial_driver::UwbRange r; r.source_format="FRAME7_V2";
    r.anchor_id=1; r.valid=true; r.raw_range_m=r.corrected_range_m=3.; m->ranges={r};
    auto rejected = [&](const std::string& reason) {
      b.uwbRangeCallback(m);
      return b.last_reject_reason_=="UWB_"+reason && b.pending_uwb_.empty() &&
             b.uwb_factor_count_==0 && b.uwb_parsed_==0;
    };
    if (!rejected("FRAME7_MEASUREMENT_TIME_UNVERIFIED")) return false;
    m->mapping_state="FUSION_VALID"; m->absolute_offset_known=true;
    m->timestamp_source=m->TIM5_RELATIVE_LIVOX; m->timestamp_uncertainty_ns=1;
    m->ranges[0].time_valid=m->ranges[0].time_consistent=true;
    if (!rejected("FRAME7_MEASUREMENT_TIME_UNVERIFIED")) return false;
    m->protocol="uwb3";
    if (!rejected("FRAME7_MEASUREMENT_TIME_UNVERIFIED")) return false;
    m->protocol="frame7"; m->ranges[0].source_format="uwb3";
    if (!rejected("FRAME7_MEASUREMENT_TIME_UNVERIFIED")) return false;
    m->protocol="legacy"; m->ranges[0].source_format="pairs";
    m->mapping_state="RECEIVE_TIME_MAPPED";
    if (!rejected("RECEIVE_TIME_ONLY")) return false;
    m->mapping_state="FUSION_VALID"; m->mapping_source="HOST_ARRIVAL_ONLY";
    if (!rejected("RECEIVE_TIME_ONLY")) return false;
    return b.uwb_received_==6 && b.uwb_invalid_rejected_==6 &&
           b.seen_uwb3_events_.empty() && b.seen_generic_uwb_events_.empty();
  }
  static bool genericIngressOrdering() {
    RtkFixedLagBackend b;b.config_.enable=false;b.config_.save_results=false;b.config_.save_text_log=false;
    b.config_.uwb_factor_backend_en=true;
    UwbAnchorConfig a;a.id=1;a.enabled=true;a.position=gtsam::Point3(10,0,0);b.config_.uwb_anchors[1]=a;
    auto m=boost::make_shared<uwb_serial_driver::UwbRangeArray>();m->protocol="SIMULATED";
    m->header.stamp=ros::Time(12,0);m->round_sequence=12;
    uwb_serial_driver::UwbRange r;r.anchor_id=1;r.valid=true;r.raw_range_m=3;m->ranges={r};
    b.uwbRangeCallback(m);if(b.last_reject_reason_!="UWB_SIMULATED_DISABLED")return false;
    b.config_.uwb_allow_simulated=true;
    b.uwbRangeCallback(m);
    if (b.last_reject_reason_ != "UWB_INVALID" || !b.pending_uwb_.empty()) return false;
    m->timestamp_source=m->REPLAY_PRESERVED;
    m->timestamp_uncertainty_ns=1000000;
    b.uwbRangeCallback(m);
    m->header.stamp=ros::Time(11,0);m->round_sequence=11;b.uwbRangeCallback(m);
    if(b.pending_uwb_.size()!=2||b.pending_uwb_.front().aligned_stamp!=ros::Time(11,0))return false;
    b.uwbRangeCallback(m);if(b.uwb_duplicate_rejected_!=1)return false;
    // New timestamp with the same event identity is also a duplicate.
    m->header.stamp=ros::Time(13,0);b.uwbRangeCallback(m);
    if(b.uwb_duplicate_rejected_!=2||b.pending_uwb_.size()!=2)return false;
    m->protocol="legacy"; m->timestamp_source=m->HOST_RECEIVE_LOCAL;
    m->timestamp_uncertainty_ns=1000000; m->ranges[0].source_format="pairs";
    b.uwbRangeCallback(m);
    return b.pending_uwb_.size()==3&&b.uwb_factor_count_==0;
  }

  static bool uwbPendingCapacityBeforeInitialization() {
    RtkFixedLagBackend backend;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.uwb_factor_backend_en = true;
    backend.config_.max_active_states = 2;  // Queue limit is 20 per state.
    for (int i = 1; i <= 45; ++i) {
      RtkFixedLagBackend::UwbMeasurement measurement;
      measurement.anchor_id = 1;
      measurement.aligned_stamp = ros::Time(i, 0);
      backend.insertPendingUwb(measurement);
      backend.processPendingUwb();  // Alignment is deliberately not ready.
      if (backend.pending_uwb_.size() > 40) return false;
    }
    return backend.pending_uwb_.size() == 40 &&
           backend.pending_uwb_.front().aligned_stamp == ros::Time(6, 0) &&
           backend.uwb_rejected_ == 5 && backend.uwb_factor_count_ == 0;
  }

  static bool uwb3DiagnosticContract() {
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.uwb_diagnostics_en = true;
    backend.config_.uwb_factor_backend_en = false;
    backend.config_.save_results = true;
    backend.config_.save_text_log = false;
    backend.config_.uwb_time_offset_s = 1.14; // Must be ignored for UWB3.
    auto msg = boost::make_shared<uwb_serial_driver::UwbRangeArray>();
    msg->protocol = "uwb3";
    msg->header.stamp = ros::Time(100, 123);
    msg->mapping_state = "RELATIVE_VALID";
    msg->timestamp_uncertainty_ns = std::numeric_limits<std::uint64_t>::max();
    uwb_serial_driver::UwbRange r;
    r.source_format = "uwb3";
    r.protocol_version = 1;
    r.anchor_id = 1;
    r.device_segment = 88;
    r.device_session = 123;
    r.sequence = 10;
    r.crc_valid = r.device_valid = r.valid = r.time_valid = r.time_consistent = true;
    r.status = "OK";
    r.start_us = 100;
    r.end_us = 104;
    r.measure_us = 102;
    r.report_us = 200;
    r.raw_range_m = r.raw_distance_m = 9.876;
    r.distance_m = 1.234;
    r.quality_valid = false;
    r.rx_power_dbm = r.fp_power_dbm = std::nan("");
    msg->ranges = {r};
    backend.uwbRangeCallback(msg);
    if (backend.last_reject_reason_ != "UWB_TIME_MAPPING_NOT_FUSION_VALID") return false;
    if (backend.pending_file_batch_.uwb_lines.back().find(
        "100.000000123,100.000000123,1,9.876000000,0.000000000,1.234000000") != 0) return false;
    // ROS bool fields are uint8_t: CSV must contain digits, never NUL/SOH bytes.
    const auto &csv = backend.pending_file_batch_.uwb_lines.back();
    if (csv.find('\0') != std::string::npos || csv.find('\1') != std::string::npos ||
        csv.find(",1,1,0,18446744073709551615,") == std::string::npos) return false;
    backend.uwbRangeCallback(msg);
    if (backend.last_reject_reason_ != "UWB_DUPLICATE_EVENT") return false;
    ++msg->ranges[0].sequence; // Same distance, new attempt.
    backend.uwbRangeCallback(msg);
    if (backend.last_reject_reason_ != "UWB_TIME_MAPPING_NOT_FUSION_VALID") return false;
    ++msg->ranges[0].device_session;
    backend.uwbRangeCallback(msg);
    if (backend.last_reject_reason_ != "UWB_TIME_MAPPING_NOT_FUSION_VALID") return false;
    ++msg->ranges[0].device_segment;
    msg->mapping_state = "FUSION_VALID"; // A synthetic assertion cannot enable the optimizer.
    msg->absolute_offset_known = true;
    msg->timestamp_uncertainty_ns = 10000000;
    msg->timestamp_source = msg->TIM5_RELATIVE_LIVOX;
    msg->host_measure_monotonic_ns = 100000000;
    msg->anchor_epoch = 1;
    backend.uwbRangeCallback(msg);
    if (backend.last_reject_reason_ != "UWB_UWB_BACKEND_DISABLED") return false;
    ++msg->ranges[0].sequence;
    msg->ranges[0].status = "RX_ERROR";
    backend.uwbRangeCallback(msg);
    if (!(backend.last_reject_reason_ == "UWB_INVALID_UWB3_RANGE" &&
           backend.uwb_duplicate_rejected_ == 1 && backend.uwb_invalid_rejected_ == 4 &&
           backend.pending_uwb_.empty() && backend.uwb_factor_count_ == 0 &&
           backend.active_uwb_factors_ == 0)) return false;
    // A complete UWB3 contract still enters the original backend queue. This
    // tests software admission, not physical hardware synchronization.
    backend.config_.uwb_factor_backend_en = true;
    UwbAnchorConfig a; a.id=1; a.enabled=true; a.position=gtsam::Point3(10,0,0);
    backend.config_.uwb_anchors[1]=a;
    ++msg->ranges[0].sequence; msg->ranges[0].status="OK";
    backend.uwbRangeCallback(msg);
    return backend.pending_uwb_.size()==1 && backend.uwb_parsed_==1 &&
           backend.pending_uwb_.front().aligned_stamp==msg->header.stamp &&
           backend.pending_uwb_.front().corrected_range_m==1.234;
  }
  struct GnssWeightResult {
    double fixed_quality_scale = 0.0;
    double fixed_satellite_scale = 0.0;
    double float_quality_scale = 0.0;
    double float_satellite_scale = 0.0;
    double recovery_initial_scale = 0.0;
    double recovery_rejected_later_scale = 0.0;
    double recovery_float_hold_scale = 0.0;
    double recovery_before_fixed_stable_scale = 0.0;
    double recovery_midpoint_scale = 0.0;
    double recovery_finished_scale = 0.0;
    bool recovery_started_before_accept = false;
    bool recovery_fade_started_before_fixed_stable = false;
    bool recovery_float_rate_limited_before_period = false;
    bool recovery_float_rate_allowed_at_period = false;
    bool recovery_float_rate_applied_to_fixed = false;
    bool recovery_float_rate_applied_after_fade = false;
  };

  struct AuthoritativeCovarianceResult {
    gtsam::Vector3 legacy_sigmas = gtsam::Vector3::Zero();
    gtsam::Vector3 fixed_like_sigmas = gtsam::Vector3::Zero();
    gtsam::Vector3 float_like_sigmas = gtsam::Vector3::Zero();
    gtsam::Vector3 clamped_sigmas = gtsam::Vector3::Zero();
    gtsam::Vector3 recovery_sigmas = gtsam::Vector3::Zero();
    double authoritative_quality_scale = 0.0;
    double authoritative_satellite_scale = 0.0;
    double recovery_scale = 0.0;
  };

  struct BoundaryResult {
    bool alignment_ready = false;
    std::set<std::int64_t> factor_stamps;
    std::size_t alignment_pending = 0;
    std::size_t graph_pending = 0;
    std::size_t alignment_pair_count = 0;
    std::size_t graph_gnss_factor_count = 0;
    std::uint64_t moved_to_graph_pending = 0;
    std::uint64_t transition_rejected = 0;
    std::uint64_t transition_waiting = 0;
    std::uint64_t terminal_rejected = 0;
    std::uint64_t silent_drop_count = 0;
    std::uint64_t duplicate_factor_count = 0;
    std::int64_t alignment_cutoff_stamp_ns = -1;
    std::int64_t conservation_delta = 0;
  };

  struct EndOfStreamResult {
    std::size_t graph_pending = 0;
    std::size_t processable_graph_pending = 0;
    std::uint64_t live_rejected = 0;
    std::uint64_t rejected = 0;
    std::uint64_t time_rejected = 0;
    std::uint64_t factors = 0;
    std::int64_t last_processed_stamp_ns = -1;
    std::int64_t conservation_delta = 0;
    std::int64_t processable_conservation_delta = 0;
    std::uint64_t silent_drop_count = 0;
    std::uint64_t processable_silent_drop_count = 0;
    std::string last_reject_reason;
  };

  static void runStandaloneUwb() {
    auto check = [](bool ok, const char *message) {
      if (!ok) throw std::runtime_error(message);
    };
    RtkFixedLagBackend b;
    b.config_.enable = false;  // Suppress ROS I/O in the in-process graph.
    b.config_.save_results = b.config_.save_text_log = false;
    b.config_.uwb_factor_backend_en = b.config_.uwb_align = true;
    b.config_.uwb_adaptive_noise_en = true;
    b.config_.livo_continuous_time_noise_en = true;
    b.config_.raw_odom_gravity_aligned = true;
    b.config_.uwb_tag_lever_arm_body_m = {0.3, 0.1, 0.0};
    b.config_.uwb_alignment_min_samples = 60;
    b.config_.uwb_alignment_min_span_m = 4;
    b.gnss_factor_enabled_ = false;
    b.alignment_.valid = true;
    const gtsam::Point3 anchors[] = {{0,0,1}, {8,0,1}, {3,6,1}};
    const auto rotation = gtsam::Rot3::Rz(1.3);
    const gtsam::Point3 offset(2,-3,1);
    for (int i = 0; i < 3; ++i)
      b.config_.uwb_anchors[i] = {i, true, anchors[i], 0.1};
    b.validateParameters();

    auto report = [&](double t, std::string key, std::string value) {
      auto d = boost::make_shared<diagnostic_msgs::DiagnosticArray>();
      d->header.stamp.fromSec(t);
      d->status.resize(1);
      auto &status = d->status.front();
      status.name = "fast_livo/lio_degeneracy";
      status.values.resize(1);
      status.values[0].key = key;
      status.values[0].value = value;
      b.lioDiagnosticsCallback(d);
    };
    check(!b.lioDegradedAt(ros::Time(1,0)), "missing diagnostics boosted UWB");
    report(3, "map_frozen", "0");
    report(2, "map_frozen", "1");
    report(2.1, "map_frozen", "invalid");
    check(!b.lioDegradedAt(ros::Time(1,0)) && b.lioDegradedAt(ros::Time(2,200000000)) &&
          !b.lioDegradedAt(ros::Time(2,600000000)) && !b.lioDegradedAt(ros::Time(3,0)),
          "diagnostic causality or expiry");
    report(4, "lio_hold_active", "1");
    report(4.1, "lio_hold_active", "0");
    check(b.lioDegradedAt(ros::Time(4,0)) && !b.lioDegradedAt(ros::Time(4,100000000)),
          "hold entry or recovery");
    report(5, "visual_innovation_rejected", "1");
    check(!b.lioDegradedAt(ros::Time(5,0)),
          "visual rollback alone must not force nominal UWB weight when LIO is healthy");
    {
      diagnostic_msgs::DiagnosticArrayPtr d(new diagnostic_msgs::DiagnosticArray);
      d->header.stamp.fromSec(5.2);
      d->status.resize(1);
      d->status[0].name = "fast_livo/lio_degeneracy";
      d->status[0].values.resize(2);
      d->status[0].values[0].key = "visual_innovation_rejected";
      d->status[0].values[0].value = "1";
      d->status[0].values[1].key = "is_degenerate";
      d->status[0].values[1].value = "1";
      b.lioDiagnosticsCallback(d);
      check(b.lioDegradedAt(ros::Time(5,200000000)),
            "visual rollback paired with true LIO degradation must still boost UWB");
      diagnostic_msgs::DiagnosticArrayPtr d2(new diagnostic_msgs::DiagnosticArray);
      d2->header.stamp.fromSec(5.3);
      d2->status.resize(1);
      d2->status[0].name = "fast_livo/lio_degeneracy";
      d2->status[0].values.resize(2);
      d2->status[0].values[0].key = "visual_innovation_rejected";
      d2->status[0].values[0].value = "1";
      d2->status[0].values[1].key = "is_degenerate";
      d2->status[0].values[1].value = "0";
      b.lioDiagnosticsCallback(d2);
      check(!b.lioDegradedAt(ros::Time(5,300000000)),
            "clearing LIO degradation while visual rollback remains must clear boost");
    }
    UwbAlignment flat, collinear, corrupted;
    for (int i = 0; i < 80; ++i) {
      const double t = 10 + i * 0.1;
      const gtsam::Point3 p(i*0.17, 2*std::sin(i*0.15), std::cos(i*0.12));
      nav_msgs::OdometryPtr odom(new nav_msgs::Odometry);
      odom->header.stamp.fromSec(t);
      odom->pose.pose = b.poseToMessage(gtsam::Pose3(gtsam::Rot3(), p));
      b.rawOdomCallback(odom);
      auto msg = uwb_serial_driver::UwbRangeArrayPtr(new uwb_serial_driver::UwbRangeArray);
      msg->header.stamp = odom->header.stamp;
      msg->timestamp_source = msg->DEVICE_TIME_MAPPED_LOCAL;
      msg->timestamp_uncertainty_ns = 1000000;
      msg->round_sequence = i+1;
      for (int j = 0; j < 3; ++j) {
        uwb_serial_driver::UwbRange r;
        r.anchor_id = j;
        r.valid = true;
        const gtsam::Point3 a = rotation.rotate(anchors[j]) + offset;
        r.raw_range_m = (p + b.config_.uwb_tag_lever_arm_body_m - a).norm() + 0.1;
        if (i == 0) r.source_format = "FrAmE7";
        if (i == 79) r.raw_range_m += 1.5;
        msg->ranges.push_back(r);
        const gtsam::Point3 level(p.x(),p.y(),0), line(j*4,0,1);
        check(!flat.add({j,level,anchors[j],(level-anchors[j]).norm()},t,30,4,.1),
              "vertical mirror ambiguity must not lock");
        check(!collinear.add({j,p,line,(p-line).norm()},t,30,4,.1),
              "collinear anchors must not lock");
        check(!corrupted.add({j,p,anchors[j],100.0+i},t,30,4,.1),
              "inconsistent ranges must not lock");
      }
      const auto before = b.uwb_factor_count_;
      if (i == 78) report(t, "is_degenerate", "1");
      b.uwbRangeCallback(msg);
      if (i == 0)
        check(b.uwb_invalid_rejected_ == 3 && b.uwb_alignment_.samples.empty(),
              "FRAME7 leaked into alignment");
      if (!b.alignmentReady()) check(!b.uwb_factor_count_, "factor before alignment");
      if (i == 79)
        check(before == b.uwb_factor_count_ && b.last_reject_reason_ == "UWB_NIS_GATE",
              "adaptive sigma bypassed nominal NIS gate");
    }
    check(b.uwb_lio_degraded_factors_ == 3, "diagnostic did not reach accepted factors");
    check(b.alignmentReady() && b.uwb_alignment_.rotation.isApprox(rotation.matrix(),1e-5) &&
          b.uwb_alignment_.translation.isApprox(offset,1e-5), "4-DoF fit failed");
    check(!b.backend_halted_ && b.livo_factor_count_ && b.uwb_factor_count_ &&
          !b.gnss_factor_count_ && b.uwb_accepted_ + b.uwb_rejected_ +
          b.uwb_calibration_count_ == b.uwb_received_, "standalone graph accounting");

    UwbResidualWindow window;
    for (int i=0; i<10; ++i) window.record(0, i*.1, .32, gtsam::Vector3::UnitX());
    check(window.noiseScale(0,1,.15,4,20) > 4, "one biased anchor increased trust");
    for (int i=0; i<10; ++i) window.record(1, 1+i*.1, -.32, gtsam::Vector3::UnitY());
    const double scale = window.noiseScale(0,2,.15,4,20);
    check(window.noiseScale(0,1,.15,4,20) > 4 &&
          scale >= 1.0 && scale < std::sqrt(20.0/1.1) &&
          window.noiseScale(0,28,.15,4,20) == 4, "residual window time or confidence");
    UwbResidualWindow moving;
    for (int i = 0; i < 16; ++i) {
      for (int j = 0; j < 2; ++j) {
        const double angle = .2 * i + j;
        const gtsam::Vector3 ray(std::cos(angle), std::sin(angle), 0.);
        moving.record(j, i*.1, .25 * ray.x(), ray);
      }
    }
    check(moving.noiseScale(0,1.6,.15,4,20) == 1., "coherent displacement missed");
    std::cout << "standalone UWB: PASS (4-DoF, observability, FRAME7, nominal NIS, adaptive noise)\n";
  }

  static bool rejectsNonFiniteLeverArm() {
    RtkFixedLagBackend backend;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.antenna_lever_arm_body_m =
        gtsam::Point3(std::nan(""), 0.0, 0.0);
    try {
      backend.validateParameters();
    } catch (const std::invalid_argument &) {
      return true;
    }
    return false;
  }

  static bool runGravityConsistencyCheck() {
    const auto check = [](bool condition, const char *message) {
      if (!condition) throw std::runtime_error(message);
    };
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.livo_gravity_consistency_en = true;
    bool rejected = false;
    try { backend.validateParameters(); }
    catch (const std::invalid_argument &) { rejected = true; }
    check(rejected, "gravity consistency accepted an undeclared raw frame");
    backend.config_.raw_odom_gravity_aligned = true;
    backend.validateParameters();
    backend.config_.prior_roll_pitch_sigma_rad = std::nan("");
    rejected = false;
    try { backend.validateParameters(); }
    catch (const std::invalid_argument &) { rejected = true; }
    check(rejected, "gravity consistency accepted a non-finite sigma");
    backend.config_.prior_roll_pitch_sigma_rad = 0.05;

    const gtsam::Key key = gtsam::Symbol('x', 0);
    const gtsam::Pose3 raw(gtsam::Rot3::RzRyRx(0.2, -0.1, 0.5),
                           gtsam::Point3(1.0, 2.0, 3.0));
    gtsam::NonlinearFactorGraph factors;
    rejected = false;
    try {
      backend.appendGravityConsistencyFactor(
          key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(std::nan(""), 0, 0)),
          factors);
    } catch (const std::invalid_argument &) { rejected = true; }
    check(rejected && factors.empty(), "invalid raw pose inserted a gravity factor");
    backend.appendGravityConsistencyFactor(key, raw, factors);
    const auto factor = boost::dynamic_pointer_cast<gtsam::Pose3AttitudeFactor>(
        factors.at(0));
    check(bool(factor), "gravity consistency did not use the native attitude factor");
    const gtsam::Pose3 yaw_and_translation(
        gtsam::Rot3::Rz(1.1).compose(raw.rotation()),
        gtsam::Point3(-10.0, 20.0, 9.0));
    gtsam::Matrix analytical;
    check(factor->evaluateError(yaw_and_translation, analytical).norm() < 1e-12,
          "gravity factor constrained yaw or actual height");
    const auto evaluate = [&](const gtsam::Pose3 &pose) -> gtsam::Vector2 {
      return factor->evaluateError(pose);
    };
    const gtsam::Matrix numerical =
        gtsam::numericalDerivative11<gtsam::Vector2, gtsam::Pose3>(
            evaluate, yaw_and_translation, 1e-6);
    check((analytical - numerical).norm() < 1e-6 &&
              analytical.rightCols(3).norm() < 1e-12,
          "gravity factor Jacobian or zero translation sensitivity is wrong");
    const gtsam::Pose3 tilted(
        gtsam::Rot3::Rx(0.15).compose(yaw_and_translation.rotation()),
        yaw_and_translation.translation());
    check(factor->evaluateError(tilted).norm() > 0.1,
          "gravity factor did not observe roll/pitch inconsistency");

    // Real graph insertion paths, with changing body tilt and non-flat height.
    for (const bool enabled : {false, true}) {
      RtkFixedLagBackend graph_backend;
      graph_backend.config_.enable = false;
      graph_backend.config_.save_results = false;
      graph_backend.config_.save_text_log = false;
      graph_backend.config_.livo_gravity_consistency_en = enabled;
      graph_backend.config_.raw_odom_gravity_aligned = true;
      graph_backend.initial_map_to_odom_ = gtsam::Pose3(
          gtsam::Rot3::Rz(0.4), gtsam::Point3(10.0, -3.0, 5.0));
      check(graph_backend.initializeGraph({ros::Time(1, 0), raw}),
            "actual initial graph insertion failed");
      const std::vector<std::string> triggers{"motion", "gnss", "uwb"};
      for (std::size_t i = 0; i < triggers.size(); ++i) {
        const gtsam::Pose3 next(
            gtsam::Rot3::RzRyRx(0.2 + 0.01 * i, -0.1, 0.6 + 0.1 * i),
            gtsam::Point3(2.0 + i, 2.0, 3.0 + std::sin(i + 1.0)));
        check(graph_backend.createGraphNode(
                  {ros::Time(static_cast<uint32_t>(i + 2), 0), next},
                  triggers[i], nullptr),
              "actual shared motion/GNSS/UWB node insertion failed");
        const auto estimated = graph_backend.keyframes_.back().optimized_pose;
        check(estimated.equals(graph_backend.initial_map_to_odom_.compose(next), 1e-8),
              "gravity consistency flattened height or changed an exact raw motion");
      }
      check(graph_backend.gravity_factor_count_ == (enabled ? 4u : 0u) &&
                graph_backend.active_gravity_factors_ == (enabled ? 4u : 0u),
            "gravity factor accounting differs from actual node insertions");
    }

    // A soft inconsistent attitude prior must not overwhelm observed vertical.
    gtsam::NonlinearFactorGraph graph;
    const gtsam::Pose3 identity_raw(gtsam::Rot3(), gtsam::Point3(0, 0, 3));
    backend.appendGravityConsistencyFactor(key, identity_raw, graph);
    const gtsam::Pose3 initial(gtsam::Rot3::RzRyRx(0.2, 0.1, 0.5),
                               gtsam::Point3(4, -2, 3));
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        key, initial, gtsam::noiseModel::Isotropic::Sigma(6, 1.0)));
    gtsam::Values values;
    values.insert(key, initial);
    const auto result = gtsam::LevenbergMarquardtOptimizer(graph, values)
                            .optimize().at<gtsam::Pose3>(key);
    check(std::acos(result.rotation().matrix()(2, 2)) < 0.01 &&
              (result.translation() - initial.translation()).norm() < 1e-8,
          "soft gravity consistency failed to suppress tilt or constrained height");
    return true;
  }

  static void initializeTestGraph(
      RtkFixedLagBackend &backend,
      const RtkFixedLagBackend::RawOdomSample &sample,
      double prior_sigma = 0.1) {
    gtsam::ISAM2Params parameters;
    parameters.findUnusedFactorSlots = true;
    backend.smoother_.reset(new gtsam::IncrementalFixedLagSmoother(
        backend.config_.lag_seconds, parameters));

    const gtsam::Key key = gtsam::Symbol('x', 0);
    const gtsam::Pose3 map_pose =
        backend.initial_map_to_odom_.compose(sample.pose);
    gtsam::Vector6 sigmas;
    sigmas.setConstant(prior_sigma);
    const auto noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    gtsam::NonlinearFactorGraph factors;
    factors.add(gtsam::PriorFactor<gtsam::Pose3>(key, map_pose, noise));
    gtsam::Values values;
    values.insert(key, map_pose);
    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    timestamps[key] = sample.stamp.toSec();
    if (!backend.updateSmoother(factors, values, timestamps))
      throw std::runtime_error("test graph initialization failed");

    backend.keyframes_.push_back(RtkFixedLagBackend::Keyframe{
        0, key, sample.stamp, sample.pose, map_pose, true});
    backend.next_keyframe_id_ = 1;
    backend.total_nodes_created_ = 1;
    backend.initialized_ = true;
  }

  static void runGnssBiasChecks() {
    auto check = [](bool ok, const char *message) {
      if (!ok) throw std::runtime_error(message);
    };
    // Same straight motion, either the receiver jumps or LIVO drifts.
    auto simulate = [&](bool guard, int gap, double drift, bool degraded, bool resume) {
      RtkFixedLagBackend b;
      auto &c = b.config_;
      check(!c.gnss_correlated_bias_guard_en, "GNSS bias guard must be opt-in");
      c.enable = c.save_results = c.save_text_log = false;
      c.graph_mode = "global_isam2";
      c.livo_continuous_time_noise_en = true;
      c.gnss_correlated_bias_guard_en = guard;
      c.gnss_multipath_sigma_xy_m = 0.25;
      c.gnss_multipath_sigma_z_m = 0.40;
      c.gnss_degraded_floor_scale = 0.8;
      b.validateParameters();
      RtkFixedLagBackend::GnssMeasurement fix;
      fix.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
      fix.covariance_authoritative = true;
      fix.sigmas = fix.reported_sigmas = gtsam::Vector3::Constant(0.03);
      const int start = 30 + gap, end = start + 29;
      int inflated = 0;
      double error = 0;
      for (int t = 1; t <= end + (resume ? 30 : drift ? 0 : 120); ++t) {
        const double offset = drift * std::min(1.0, std::max(0.0, (t - 30.0) / gap));
        fix.stamp = ros::Time(t, 0);
        RtkFixedLagBackend::RawOdomSample raw{
            fix.stamp, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(t + offset, 0, 0))};
        check(t == 1 ? b.initializeGraph(raw) : b.createGraphNode(raw, "motion", nullptr),
              "bias test graph insertion failed");
        if (t <= 30 || (t >= start && (t <= end || resume))) {
          if (degraded && t >= start) {
            auto msg = boost::make_shared<diagnostic_msgs::DiagnosticArray>();
            msg->header.stamp = fix.stamp;
            msg->status.resize(1);
            auto &status = msg->status.front();
            status.name = "fast_livo/lio_degeneracy";
            status.values.resize(1);
            status.values.front().key = "is_degenerate";
            status.values.front().value = "1";
            b.lioDiagnosticsCallback(msg);
          }
          const bool biased = !drift && t >= start && t <= end;
          fix.position = {t + (biased ? 0.45 : 0.0), 0, 0};
          check(b.addGnssFactor(fix, b.keyframes_.back()), "unexpected Fixed rejection");
          if (b.gnss_bias_.run >= 3) ++inflated;
          if (t > end) check(!b.gnss_bias_.run, "bias latch survived clean RTK");
        }
        b.refreshEstimateAndPublish();
        error = (b.graphPose(b.keyframes_.back().key).translation() - gtsam::Point3(t,0,0)).norm();
      }
      check(!b.backend_halted_ && inflated == (guard && !drift ? 28 : 0),
            "bias confirmation, recovery or degradation bypass failed");
      std::cout << "GNSS bias guard=" << guard << " gap=" << gap << " drift=" << drift
                << " degraded=" << degraded << " resume=" << resume << " inflated=" << inflated
                << " error_m=" << error << std::endl;
      return error;
    };
    const double baseline = simulate(false, 10, 0, false, false);
    check(baseline > 0.15 && simulate(true, 10, 0, false, false) < 0.4 * baseline,
          "short-gap bias propagated through 120 s outage");
    check(simulate(true, 180, 0.8, false, false) < 0.15, "long outage recovery suppressed");
    check(simulate(true, 1, 0, false, true) < 0.05, "continuous bias did not clear");
    check(simulate(true, 10, 0.45, true, false) < 0.20, "degraded LIO rescue suppressed");
  }

  static void runGnssNoiseChecks() {
    auto check = [](bool ok, const char *message) {
      if (!ok) throw std::runtime_error(message);
    };
    RtkFixedLagBackend b;
    auto &c = b.config_;
    c.enable = c.save_results = c.save_text_log = false;
    c.livo_continuous_time_noise_en = true;
    c.gnss_multipath_sigma_xy_m = 0.25;
    c.gnss_multipath_sigma_z_m = 0.40;
    c.gnss_degraded_floor_scale = 0.8;
    c.gnss_limit_factor_rate = true;
    c.gnss_node_min_interval_s = 1.0;
    c.alignment_outlier_floor_m = 0.5;
    c.alignment_min_pairs = 20;
    c.alignment_min_baseline_m = 15.0;
    b.validateParameters();

    const auto variance = [&](int hz) -> gtsam::Vector6 {
      return 10 * hz * b.livoProcessSigmas(1.0 / hz).array().square().matrix();
    };
    check(variance(1).isApprox(variance(5), 1e-12) &&
              std::abs(variance(5)[0] - 10 * 0.0004 * 0.0004) < 1e-14 &&
              std::abs(variance(5)[3] - 10 * 0.008 * 0.008) < 1e-14 &&
              b.livoProcessSigmas(1e-9).minCoeff() > 0,
          "10 s integrated variance changed with node frequency");

    // An isolated false Fixed must neither rotate the fit nor supply its span.
    const auto yaw = gtsam::Rot3::Rz(0.4);
    for (int i = 0; i <= 20; ++i) {
      const gtsam::Point3 p(i, 0, 0);
      b.alignment_pairs_.push_back({p, yaw.rotate(p), i + 1});
    }
    b.alignment_pairs_.back().enu_position.y() += 14;
    c.alignment_min_baseline_m = 20;
    check(!b.tryFinishAlignment(), "trimmed pair supplied the alignment baseline");
    c.alignment_min_baseline_m = 15;
    check(b.tryFinishAlignment() && b.alignment_.pair_count == 20 &&
              std::abs(b.alignment_.yaw_rad - 0.4) < 1e-10 &&
              b.alignment_last_used_gnss_stamp_ns_ == 21,
          "startup outlier corrupted yaw or was recycled into the graph");

    // 1) Stationary multipath startup height-jump flooding (300 bad points at
    //    origin with +3.0 m Z jump) followed by 30 clean moving points over 18 m.
    //    Spatial sampling must collapse the stationary cluster and preserve
    //    zero GNSS conservation delta while locking onto the true transform.
    {
      RtkFixedLagBackend sm;
      auto &sc = sm.config_;
      sc.enable = false;
      sc.save_results = false;
      sc.save_text_log = false;
      sc.alignment_min_pairs = 20;
      sc.alignment_min_baseline_m = 15.0;
      sc.alignment_max_rmse_m = 0.5;
      sc.alignment_outlier_floor_m = 0.5;
      sc.alignment_min_sample_distance_m = 0.30;
      sc.alignment_max_pair_time_diff_s = 0.12;
      sc.max_raw_odom_interpolation_gap_s = 0.35;
      sc.raw_odom_buffer_seconds = 100.0;
      sm.validateParameters();

      const gtsam::Rot3 true_yaw = gtsam::Rot3::Rz(1.1);
      const gtsam::Point3 true_trans(100.0, -50.0, -164.5);
      gtsam::Vector3 sigmas(0.05, 0.05, 0.08);

      double t = 10.0;
      for (int i = 0; i < 300; ++i, t += 0.1) {
        const gtsam::Point3 odom_p(0.0, 0.0, 0.0);
        sm.raw_odom_buffer_.push_back(
            {ros::Time(t), gtsam::Pose3(gtsam::Rot3(), odom_p)});
        RtkFixedLagBackend::GnssMeasurement m;
        m.stamp = ros::Time(t);
        m.position = true_yaw.rotate(odom_p) + true_trans +
                     gtsam::Point3(0.4, -0.3, 3.0);
        m.sigmas = m.reported_sigmas = sigmas;
        m.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
        sm.pending_alignment_gnss_.push_back(m);
        ++sm.gnss_received_;
      }
      for (int i = 1; i <= 35; ++i, t += 0.2) {
        const gtsam::Point3 odom_p(0.6 * i, 0.1 * i, 0.02 * i);
        sm.raw_odom_buffer_.push_back(
            {ros::Time(t), gtsam::Pose3(gtsam::Rot3(), odom_p)});
        RtkFixedLagBackend::GnssMeasurement m;
        m.stamp = ros::Time(t);
        m.position = true_yaw.rotate(odom_p) + true_trans;
        m.sigmas = m.reported_sigmas = sigmas;
        m.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
        sm.pending_alignment_gnss_.push_back(m);
        ++sm.gnss_received_;
        sm.tryCollectAlignmentPairs();
        if (sm.alignment_.valid) break;
      }
      check(sm.alignment_.valid,
            "spatial sampling failed to recover from stationary multipath jump");
      check(std::abs(sm.alignment_.yaw_rad - 1.1) < 1e-6 &&
                (sm.alignment_.translation - true_trans).norm() < 1e-5,
            "stationary multipath startup corrupted recovered 4-DoF alignment");
      check(sm.gnssConservationDelta() == 0,
            "stationary alignment skipping broke GNSS conservation accounting");
    }

    // 2) Stationary clean origin + 1 distant multipath outlier must NOT align.
    {
      RtkFixedLagBackend deg;
      auto &dc = deg.config_;
      dc.enable = false;
      dc.save_results = false;
      dc.save_text_log = false;
      dc.alignment_min_pairs = 20;
      dc.alignment_min_baseline_m = 15.0;
      dc.alignment_max_rmse_m = 0.5;
      dc.alignment_outlier_floor_m = 0.5;
      dc.alignment_min_sample_distance_m = 0.30;
      dc.raw_odom_buffer_seconds = 100.0;
      deg.validateParameters();

      double t = 10.0;
      for (int i = 0; i < 100; ++i, t += 0.1) {
        deg.raw_odom_buffer_.push_back(
            {ros::Time(t), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0))});
        RtkFixedLagBackend::GnssMeasurement m;
        m.stamp = ros::Time(t);
        m.position = gtsam::Point3(10.0, 20.0, 30.0);
        m.sigmas = m.reported_sigmas = gtsam::Vector3::Constant(0.05);
        m.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
        deg.pending_alignment_gnss_.push_back(m);
        ++deg.gnss_received_;
      }
      deg.raw_odom_buffer_.push_back(
          {ros::Time(t), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(25.0, 0.0, 0.0))});
      RtkFixedLagBackend::GnssMeasurement far;
      far.stamp = ros::Time(t);
      far.position = gtsam::Point3(35.0, 24.0, 34.0);
      far.sigmas = far.reported_sigmas = gtsam::Vector3::Constant(0.05);
      far.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
      deg.pending_alignment_gnss_.push_back(far);
      ++deg.gnss_received_;
      deg.tryCollectAlignmentPairs();
      check(!deg.alignment_.valid && deg.alignment_pairs_.size() == 2,
            "stationary origin + 1 distant outlier falsely triggered alignment");
    }

    // 3) >60% multipath transit (45 bad pairs) followed by 25 clean pairs over
    //    18 m: single-pass OLS+median fails, deterministic 2-point 4-DoF
    //    consensus must recover the exact clean transform.
    {
      RtkFixedLagBackend heavy;
      auto &hc = heavy.config_;
      hc.enable = false;
      hc.save_results = false;
      hc.save_text_log = false;
      hc.alignment_min_pairs = 20;
      hc.alignment_min_baseline_m = 15.0;
      hc.alignment_max_rmse_m = 0.5;
      hc.alignment_outlier_floor_m = 0.5;
      heavy.validateParameters();

      const gtsam::Rot3 true_yaw = gtsam::Rot3::Rz(-0.7);
      const gtsam::Point3 true_trans(-200.0, 300.0, -50.0);
      for (int i = 0; i < 45; ++i) {
        const gtsam::Point3 p(0.5 * i, 0.2 * std::sin(i * 0.3), 0.0);
        const gtsam::Point3 mp(2.5 + 0.05 * i, -1.8, 4.5 + 0.1 * (i % 5));
        heavy.alignment_pairs_.push_back(
            {p, true_yaw.rotate(p) + true_trans + mp, i + 1});
      }
      for (int i = 0; i < 25; ++i) {
        const gtsam::Point3 p(25.0 + 0.75 * i, 10.0 + 0.1 * i, 5.0 + 0.05 * i);
        heavy.alignment_pairs_.push_back(
            {p, true_yaw.rotate(p) + true_trans, 100 + i});
      }
      check(heavy.tryFinishAlignment(),
            "deterministic 4-DoF consensus failed under >60% multipath outliers");
      check(heavy.alignment_.pair_count == 25 &&
                std::abs(heavy.alignment_.yaw_rad - (-0.7)) < 1e-6 &&
                (heavy.alignment_.translation - true_trans).norm() < 1e-5,
            "4-DoF consensus alignment corrupted by >60% multipath transit");
    }

    RtkFixedLagBackend::GnssMeasurement fix;
    fix.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    fix.covariance_authoritative = true;
    fix.sigmas = fix.reported_sigmas = gtsam::Vector3::Constant(0.03);
    fix.stamp = ros::Time(10, 0);
    b.lio_health_[fix.stamp] = true;
    check(std::abs(b.gnssEffectiveSigmas(fix).x() - std::hypot(0.03, 0.20)) < 1e-12,
          "degradation changed the reported noise or failed to reduce the floor");
    fix.stamp = ros::Time(11, 0);
    check(std::abs(b.gnssEffectiveSigmas(fix).x() - std::hypot(0.03, 0.25)) < 1e-12,
          "expired health report still boosts GNSS");
    b.initial_map_to_odom_ = gtsam::Pose3();
    check(b.initializeGraph({fix.stamp, gtsam::Pose3()}), "GNSS graph initialization");
    fix.position.setZero();
    check(b.addGnssFactor(fix, b.keyframes_.back()), "first healthy Fixed");
    // Exact match to a motion keyframe must still respect the factor interval.
    fix.stamp.fromSec(11.2);
    check(b.createGraphNode({fix.stamp, gtsam::Pose3()}, "motion", nullptr), "motion node");
    b.raw_odom_buffer_.push_back({fix.stamp, gtsam::Pose3()});
    b.pending_factor_gnss_.push_back(fix);
    b.processPendingGnss();
    check(b.gnss_rate_limited_ == 1 && b.gnss_factor_count_ == 1, "reuse bypassed GNSS rate");
    for (int i = 0; i < 14; ++i) {
      fix.stamp = ros::Time(12 + i, 0);
      check(b.createGraphNode({fix.stamp, gtsam::Pose3()}, "gnss", nullptr), "GNSS node");
      fix.position.x() = i < 12 ? 14.0 : (i == 12 ? 2.0 : 0.0);
      const bool added = b.addGnssFactor(fix, b.keyframes_.back());
      if (i < 13)
        check(!added && b.gnss_factor_count_ == 1 &&
                  b.last_reject_reason_ == (i < 12 ? "GNSS_RESIDUAL_TOO_LARGE" : "GNSS_NIS_TOO_LARGE"),
              "false Fixed crossed the residual or NIS gate");
      else
        check(added && b.gnss_factor_count_ == 2 &&
                  b.smoother_->calculateEstimate<gtsam::Pose3>(b.keyframes_.back().key)
                      .translation().norm() < 1e-8, "clean Fixed failed to recover");
    }

    check(!c.gnss_adaptive_floor_en, "adaptive floor must be opt-in");
    c.gnss_adaptive_floor_en = true;
    b.validateParameters();
    for (int i=0; i<24; ++i) {
      fix.stamp = ros::Time(26+i,0);
      const double a = i * M_PI / 8;
      fix.position = gtsam::Point3(20*std::cos(a),20*std::sin(a),0);
      check(b.createGraphNode({fix.stamp, gtsam::Pose3(gtsam::Rot3(), fix.position)}, "gnss", nullptr)
            && b.addGnssFactor(fix,b.keyframes_.back()), "clean adaptive Fixed rejected");
      if (i<8) check(b.last_floor_scale_==1.0, "adaptive warmup");
    }
    check(b.last_floor_scale_ < 0.5 && b.last_floor_scale_ >= 0.4, "open-sky floor");
    const auto clean_count = b.gnss_factor_count_;
    const auto anchor = fix.position;
    for (int i=0; i<12; ++i) {
      fix.stamp = ros::Time(50+i,0);
      fix.position = anchor + gtsam::Vector3(14.3,0,0);
      check(b.createGraphNode({fix.stamp,gtsam::Pose3(gtsam::Rot3(),anchor)}, "gnss", nullptr)
            && !b.addGnssFactor(fix,b.keyframes_.back()) && b.last_reject_reason_=="GNSS_RESIDUAL_TOO_LARGE" &&
            b.gnss_factor_count_==clean_count, "false Fixed entered adaptive graph");
    }
    fix.position = anchor;
    fix.stamp = ros::Time(62,0);
    check(b.createGraphNode({fix.stamp,gtsam::Pose3(gtsam::Rot3(),anchor)}, "gnss", nullptr) &&
          b.addGnssFactor(fix,b.keyframes_.back()) && b.accepted_fixes_.size()==1 &&
          b.last_floor_scale_==1.0, "gap recovery retained stale confidence");
    for (int i=0;i<16;++i) {
      const double a = i * M_PI / 8;
      const gtsam::Point3 p(20*std::cos(a),20*std::sin(a),0);
      b.accepted_fixes_.push_back({p,p+gtsam::Vector3(0,0,(i%2 ? 0.2 : -0.2)),i});
    }
    check(b.adaptiveFloorScale({anchor,anchor,0},gtsam::Rot3())==1.0, "multipath tightened floor");
    std::cout << "adaptive GNSS: open, obstruction, gap, 12/12 false Fixed PASS\n";

    // Straight, level motion in a 1 degree tilted raw frame. Correlated
    // height errors start after an initial clear-sky segment.
    auto peakPitch = [&](bool continuous) {
      RtkFixedLagBackend graph;
      graph.config_.enable = graph.config_.save_results = graph.config_.save_text_log = false;
      graph.config_.min_gnss_sigma_z_m = 0.03;
      if (continuous) graph.config_ = c;
      const auto tilt = gtsam::Rot3::Ry(M_PI / 180);
      double peak = 0;
      for (int i = 0; i <= 225; ++i) {
        const double t = 0.2 * i;
        const gtsam::Point3 truth(1.5 * t, 0, 0);
        fix.stamp.fromSec(1 + t);
        const RtkFixedLagBackend::RawOdomSample sample{
            fix.stamp, gtsam::Pose3(tilt, tilt.rotate(truth))};
        check(i ? graph.createGraphNode(sample, "motion", nullptr) : graph.initializeGraph(sample),
              "tilt test node insertion failed");
        if (!continuous || i % 5 == 0) {
          fix.position = truth;
          if (t > 15) fix.position.z() += 0.35 * std::sin((t - 15) / 3.0);
          check(graph.addGnssFactor(fix, graph.keyframes_.back()), "tilt test lost GNSS");
          graph.refreshEstimateAndPublish();
        }
        const double pitch = graph.keyframes_.back().optimized_pose.rotation().pitch();
        peak = std::max(peak, std::abs(pitch) * 180 / M_PI);
      }
      return peak;
    };
    const double loose = peakPitch(false), integrated = peakPitch(true);
    std::cout << "GNSS tilt peak deg legacy=" << loose << " continuous=" << integrated << std::endl;
    check(integrated < 2 && integrated < 0.7 * loose, "GNSS induced excessive tilt");
  }

  static bool runGnssReacquisitionCheck() {
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.gnss_recovery_gap_threshold_s = 5.0;
    backend.config_.gnss_recovery_fixed_confirm_factors = 3;
    backend.config_.gnss_recovery_fixed_max_gap_s = 0.5;
    backend.config_.gnss_reacquisition_consistency_m = 0.5;
    backend.last_added_gnss_factor_stamp_ns_ = 1'000'000'000LL;
    RtkFixedLagBackend::GnssMeasurement measurement;
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    const auto candidate = [&](double stamp, double offset, double nis = 1.0) {
      measurement.stamp.fromSec(stamp);
      return backend.confirmGnssReacquisition(
          measurement, gtsam::Vector3(offset, 0.0, 0.0), nis);
    };
    const auto check = [](bool condition, const char *message) {
      if (!condition) throw std::runtime_error(message);
    };
    check(!candidate(10.0, 6.0) && !candidate(10.2, 6.0) &&
              !candidate(10.4, 6.0),
          "disabled reacquisition changed the old absolute gate");
    backend.config_.gnss_reacquisition_en = true;
    backend.config_.livo_continuous_time_noise_en = true;
    check(!candidate(10.0, 6.0) && !candidate(10.2, 6.0) && !candidate(10.4, 6.0),
          "legacy recovery bypassed the continuous-time residual gate");
    backend.config_.livo_continuous_time_noise_en = false;
    backend.config_.gnss_multipath_sigma_xy_m = 0.25;
    check(!candidate(10.0, 6.0) && !candidate(10.2, 6.0) && !candidate(10.4, 6.0),
          "legacy recovery bypassed the multipath residual gate");
    backend.config_.gnss_multipath_sigma_xy_m = 0.0;
    check(!candidate(4.0, 6.0), "reacquisition started without an outage");
    check(!candidate(10.0, 6.0) && !candidate(10.2, 6.1) &&
              candidate(10.4, 6.2),
          "consistent Fixed return did not confirm");
    check(!candidate(10.6, 20.0) && !candidate(10.8, 6.0) &&
              !candidate(11.0, 6.0) && candidate(11.2, 6.0),
          "isolated Fixed spike was accepted or failed to reset candidates");
    check(!candidate(11.4, 6.0, 20.0) && !candidate(11.6, 6.0) &&
              !candidate(11.8, 6.0) && candidate(12.0, 6.0),
          "NIS failure bypassed the gate or failed to reset candidates");
    check(!candidate(13.0, 6.0) && !candidate(13.2, 6.0) &&
              candidate(13.4, 6.0),
          "a long candidate gap failed to reset confirmation");
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    check(!candidate(13.6, 6.0), "Float triggered Fixed reacquisition");
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    check(!candidate(13.8, 6.0) && !candidate(14.0, 6.0) &&
              candidate(14.2, 6.0),
          "Float did not break the Fixed candidate streak");
    check(!candidate(14.2, 6.0) && !candidate(14.4, 6.0),
          "duplicate candidate time did not reset confirmation");

    // Exercise the real factor insertion, not only the candidate helper.
    backend.gnss_reacquisition_candidate_count_ = 0;
    initializeTestGraph(backend,
                        {ros::Time(20, 0), gtsam::Pose3()}, 10.0);
    measurement.position = gtsam::Point3(6.0, 0.0, 0.0);
    measurement.sigmas = gtsam::Vector3::Constant(0.1);
    for (int i = 0; i < 3; ++i) {
      measurement.stamp.fromSec(20.0 + 0.2 * i);
      const bool added = backend.addGnssFactor(measurement,
                                               backend.keyframes_.front());
      check(added == (i == 2),
            "the real graph accepted an unconfirmed return or rejected a confirmed one");
    }
    const auto pose = backend.smoother_->calculateEstimate<gtsam::Pose3>(
        backend.keyframes_.front().key);
    check(backend.gnss_factor_count_ == 1 &&
              backend.gnss_reacquisition_candidate_count_ == 0 &&
              (pose.translation() - measurement.position).norm() < 0.1,
          "confirmed reacquisition did not correct the graph or clear candidates");
    return true;
  }

  static BoundaryResult runAlignmentBoundaryOrder(bool gnss_first) {
    constexpr std::int64_t kSecondNs = 1000000000LL;
    const std::int64_t first_stamp_ns = 10 * kSecondNs;
    const std::int64_t cutoff_stamp_ns =
        first_stamp_ns + 200000000LL;
    const std::int64_t boundary_stamp_ns =
        first_stamp_ns + 300000000LL;
    const auto stamp = [](std::int64_t nanoseconds) {
      ros::Time value;
      value.fromNSec(static_cast<std::uint64_t>(nanoseconds));
      return value;
    };

    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.alignment_min_pairs = 3;
    backend.config_.alignment_min_baseline_m = 2.0;
    backend.config_.alignment_max_rmse_m = 0.01;
    for (int index = 0; index < 3; ++index) {
      const std::int64_t pair_stamp_ns =
          first_stamp_ns + index * 100000000LL;
      const gtsam::Point3 position(static_cast<double>(index), 0.0, 0.0);
      backend.alignment_pairs_.push_back(
          AlignmentPair{position, position, pair_stamp_ns});
      backend.raw_odom_buffer_.push_back(RtkFixedLagBackend::RawOdomSample{
          stamp(pair_stamp_ns), gtsam::Pose3(gtsam::Rot3(), position)});
    }
    backend.alignment_gnss_used_ = backend.alignment_pairs_.size();
    backend.gnss_received_ = backend.alignment_pairs_.size();

    gtsam::Vector3 sigmas;
    sigmas.setConstant(0.1);
    const RtkFixedLagBackend::GnssMeasurement boundary{
        stamp(boundary_stamp_ns), gtsam::Point3(3.0, 0.0, 0.0), sigmas};
    if (gnss_first) {
      backend.pending_alignment_gnss_.push_back(boundary);
      ++backend.gnss_received_;
    } else {
      backend.raw_odom_buffer_.push_back(RtkFixedLagBackend::RawOdomSample{
          stamp(boundary_stamp_ns),
          gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3.0, 0.0, 0.0))});
    }

    BoundaryResult result;
    result.alignment_ready = backend.tryFinishAlignment();
    if (!result.alignment_ready)
      throw std::runtime_error("test alignment did not finish");
    if (gnss_first) {
      backend.raw_odom_buffer_.push_back(RtkFixedLagBackend::RawOdomSample{
          stamp(boundary_stamp_ns),
          gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3.0, 0.0, 0.0))});
    } else {
      backend.insertPendingGnss(boundary);
      ++backend.gnss_received_;
    }

    gtsam::Pose3 boundary_pose;
    double interval_s = 0.0;
    std::string interpolation_reason;
    if (!backend.interpolateRawPose(boundary.stamp, &boundary_pose, &interval_s,
                                    &interpolation_reason)) {
      throw std::runtime_error("boundary raw interpolation failed: " +
                               interpolation_reason);
    }
    initializeTestGraph(
        backend, RtkFixedLagBackend::RawOdomSample{boundary.stamp,
                                                   boundary_pose});
    if (backend.pending_factor_gnss_.size() != 1)
      throw std::runtime_error("boundary GNSS was not uniquely graph-ready");

    const std::uint64_t rejected_before = backend.gnss_rejected_;
    const bool factor_added = backend.addGnssFactor(
        backend.pending_factor_gnss_.front(), backend.keyframes_.front());
    if (factor_added) {
      result.factor_stamps.insert(backend.last_added_gnss_factor_stamp_ns_);
    } else {
      result.terminal_rejected = backend.gnss_rejected_ - rejected_before;
    }
    backend.last_processed_gnss_stamp_ns_ = boundary_stamp_ns;
    backend.pending_factor_gnss_.pop_front();
    for (const auto &factor : backend.smoother_->getFactors()) {
      if (factor && boost::dynamic_pointer_cast<GnssPositionArmFactor>(factor))
        ++result.graph_gnss_factor_count;
    }

    result.alignment_pending = backend.pending_alignment_gnss_.size();
    result.graph_pending = backend.pending_factor_gnss_.size();
    result.alignment_pair_count = backend.alignment_.pair_count;
    result.moved_to_graph_pending =
        backend.alignment_transition_to_graph_pending_;
    result.transition_rejected = backend.alignment_transition_rejected_;
    result.transition_waiting = backend.alignment_transition_waiting_;
    result.silent_drop_count = backend.gnssSilentDropCount();
    result.duplicate_factor_count = backend.gnss_duplicate_factor_count_;
    result.alignment_cutoff_stamp_ns =
        backend.alignment_last_used_gnss_stamp_ns_;
    result.conservation_delta = backend.gnssConservationDelta();
    return result;
  }

  static EndOfStreamResult runEndOfStreamGnssCheck() {
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.alignment_.valid = true;
    gtsam::Vector3 sigmas;
    sigmas.setConstant(0.1);
    backend.raw_odom_buffer_.push_back(RtkFixedLagBackend::RawOdomSample{
        ros::Time(10, 252913237), gtsam::Pose3()});
    backend.pending_factor_gnss_.push_back(
        RtkFixedLagBackend::GnssMeasurement{
            ros::Time(10, 300000000), gtsam::Point3(), sigmas});
    backend.gnss_received_ = 1;
    backend.processPendingGnss();
    const std::uint64_t live_rejected = backend.gnss_rejected_;
    backend.finalizePendingGraphGnss();

    RtkFixedLagBackend processable;
    processable.config_.enable = false;
    processable.config_.save_results = false;
    processable.config_.save_text_log = false;
    processable.raw_odom_buffer_.push_back(RtkFixedLagBackend::RawOdomSample{
        ros::Time(10, 400000000), gtsam::Pose3()});
    processable.pending_factor_gnss_.push_back(
        RtkFixedLagBackend::GnssMeasurement{
            ros::Time(10, 300000000), gtsam::Point3(), sigmas});
    processable.gnss_received_ = 1;
    processable.finalizePendingGraphGnss();
    return EndOfStreamResult{
        backend.pending_factor_gnss_.size(),
        processable.pending_factor_gnss_.size(), live_rejected,
        backend.gnss_rejected_, backend.gnss_time_rejected_,
        backend.gnss_factor_count_,
        backend.last_processed_gnss_stamp_ns_, backend.gnssConservationDelta(),
        processable.gnssConservationDelta(), backend.gnssSilentDropCount(),
        processable.gnssSilentDropCount(),
        backend.last_reject_reason_};
  }

  static std::pair<bool, bool> runFilteredFixedAlignmentResetCheck() {
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.alignment_pairs_.push_back(
        AlignmentPair{gtsam::Point3(), gtsam::Point3(), 1000000000LL});
    gtsam::Vector3 sigmas;
    sigmas.setConstant(0.1);
    backend.pending_alignment_gnss_.push_back(
        RtkFixedLagBackend::GnssMeasurement{
            ros::Time(1, 0), gtsam::Point3(), sigmas});

    fast_livo::GnssStatusPtr filtered_fixed(new fast_livo::GnssStatus());
    filtered_fixed->header.stamp = ros::Time(1, 100000000);
    filtered_fixed->filtered_quality = fast_livo::GnssStatus::RTK_FIXED;
    filtered_fixed->accepted = false;
    filtered_fixed->reject_reason = "H_ACC_TOO_LARGE";
    backend.gnssStatusCallback(filtered_fixed);
    const bool quality_gate_preserved =
        backend.alignment_pairs_.size() == 1 &&
        backend.pending_alignment_gnss_.size() == 1;

    fast_livo::GnssStatusPtr fixed_lost(new fast_livo::GnssStatus());
    fixed_lost->header.stamp = ros::Time(1, 200000000);
    fixed_lost->filtered_quality = fast_livo::GnssStatus::INVALID;
    fixed_lost->accepted = false;
    fixed_lost->reject_reason = "INVALID_FIX";
    backend.gnssStatusCallback(fixed_lost);
    const bool true_loss_reset = backend.alignment_pairs_.empty() &&
                                 backend.pending_alignment_gnss_.empty();
    // With alignment_reset_on_quality_drop=false, brief Float drops must not
    // wipe already collected Fixed alignment pairs.
    backend.config_.alignment_reset_on_quality_drop = false;
    backend.alignment_pairs_.push_back(
        AlignmentPair{gtsam::Point3(1, 0, 0), gtsam::Point3(1, 0, 0), 1300000000LL});
    fast_livo::GnssStatusPtr float_drop(new fast_livo::GnssStatus());
    float_drop->header.stamp = ros::Time(1, 400000000);
    float_drop->filtered_quality = fast_livo::GnssStatus::RTK_FLOAT;
    float_drop->accepted = false;
    float_drop->reject_reason = "QUALITY_NOT_ENABLED";
    backend.gnssStatusCallback(float_drop);
    const bool preserved_when_disabled = backend.alignment_pairs_.size() == 1;
    return {quality_gate_preserved && preserved_when_disabled, true_loss_reset};
  }

  static bool runGnssQualityPolicyCheck() {
    RtkFixedLagBackend backend;
    backend.config_.accept_rtk_fixed = true;
    backend.config_.accept_rtk_float = true;
    backend.config_.accept_differential = false;
    backend.config_.accept_single = false;
    return backend.gnssQualityAccepted(fast_livo::GnssStatus::RTK_FIXED) &&
           backend.gnssQualityAccepted(fast_livo::GnssStatus::RTK_FLOAT) &&
           !backend.gnssQualityAccepted(fast_livo::GnssStatus::DIFFERENTIAL) &&
           !backend.gnssQualityAccepted(fast_livo::GnssStatus::SINGLE) &&
           !backend.gnssQualityAccepted(fast_livo::GnssStatus::INVALID);
  }

  static GnssWeightResult runGnssWeightCheck() {
    RtkFixedLagBackend backend;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.rtk_float_sigma_scale = 3.0;
    backend.config_.rtk_float_reference_satellites = 10;
    backend.config_.rtk_float_satellite_sigma_scale_max = 1.5;
    backend.config_.gnss_recovery_gap_threshold_s = 5.0;
    backend.config_.gnss_recovery_ramp_duration_s = 10.0;
    backend.config_.gnss_recovery_initial_sigma_scale = 4.0;
    backend.config_.gnss_recovery_fixed_confirm_factors = 3;
    backend.config_.gnss_recovery_fixed_max_gap_s = 0.5;
    backend.config_.gnss_recovery_float_factor_rate_hz = 1.0;

    fast_livo::GnssStatus status;
    status.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    status.num_sv = 7;
    GnssWeightResult result;
    result.fixed_quality_scale = backend.gnssQualitySigmaScale(
        status, &result.fixed_satellite_scale);

    status.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    result.float_quality_scale = backend.gnssQualitySigmaScale(
        status, &result.float_satellite_scale);

    backend.last_added_gnss_factor_stamp_ns_ = 1'000'000'000LL;
    result.recovery_initial_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(11, 0));
    result.recovery_rejected_later_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(16, 0));
    result.recovery_started_before_accept =
        backend.gnss_recovery_start_stamp_ns_ >= 0;
    // Simulate the first successful Float factor insertion at t=16 s.
    RtkFixedLagBackend::GnssMeasurement measurement;
    backend.gnss_recovery_start_stamp_ns_ = 16'000'000'000LL;
    backend.last_added_gnss_factor_stamp_ns_ = 16'000'000'000LL;
    measurement.stamp = ros::Time(16, 0);
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    backend.commitGnssRecoveryAcceptedFactor(measurement);
    backend.last_added_recovery_float_factor_stamp_ns_ = 16'000'000'000LL;
    measurement.stamp = ros::Time(16, 900'000'000);
    result.recovery_float_rate_limited_before_period =
        backend.gnssRecoveryFloatFactorRateLimited(measurement);
    measurement.stamp = ros::Time(17, 0);
    result.recovery_float_rate_allowed_at_period =
        !backend.gnssRecoveryFloatFactorRateLimited(measurement);
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    measurement.stamp = ros::Time(16, 100'000'000);
    result.recovery_float_rate_applied_to_fixed =
        backend.gnssRecoveryFloatFactorRateLimited(measurement);
    backend.gnss_recovery_fade_start_stamp_ns_ = 16'000'000'000LL;
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    result.recovery_float_rate_applied_after_fade =
        backend.gnssRecoveryFloatFactorRateLimited(measurement);
    backend.gnss_recovery_fade_start_stamp_ns_ = -1;
    backend.last_added_gnss_factor_stamp_ns_ = 26'000'000'000LL;
    result.recovery_float_hold_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(26, 0));

    // A Float between Fixed factors breaks continuity, so three new accepted
    // Fixed factors are required before the time-based fade can start.
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    measurement.stamp = ros::Time(26, 200'000'000);
    backend.commitGnssRecoveryAcceptedFactor(measurement);
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    measurement.stamp = ros::Time(26, 400'000'000);
    backend.commitGnssRecoveryAcceptedFactor(measurement);
    for (int i = 0; i < 2; ++i) {
      measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
      measurement.stamp = ros::Time(26, 600'000'000 + i * 200'000'000);
      backend.commitGnssRecoveryAcceptedFactor(measurement);
    }
    result.recovery_fade_started_before_fixed_stable =
        backend.gnss_recovery_fade_start_stamp_ns_ >= 0;
    backend.last_added_gnss_factor_stamp_ns_ = 27'000'000'000LL;
    result.recovery_before_fixed_stable_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(27, 0));
    measurement.raw_quality = fast_livo::GnssStatus::RTK_FIXED;
    measurement.stamp = ros::Time(27, 0);
    backend.commitGnssRecoveryAcceptedFactor(measurement);

    backend.last_added_gnss_factor_stamp_ns_ = 32'000'000'000LL;
    result.recovery_midpoint_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(32, 0));
    backend.last_added_gnss_factor_stamp_ns_ = 37'000'000'000LL;
    result.recovery_finished_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(37, 0));
    return result;
  }

  static AuthoritativeCovarianceResult runAuthoritativeCovarianceCheck() {
    RtkFixedLagBackend backend;
    backend.config_.min_gnss_sigma_xy_m = 0.03;
    backend.config_.min_gnss_sigma_z_m = 0.05;
    backend.config_.max_gnss_sigma_xy_m = 2.0;
    backend.config_.max_gnss_sigma_z_m = 3.0;
    backend.config_.rtk_float_sigma_scale = 3.0;
    backend.config_.rtk_float_reference_satellites = 10;
    backend.config_.rtk_float_satellite_sigma_scale_max = 1.5;
    backend.config_.gnss_recovery_gap_threshold_s = 5.0;
    backend.config_.gnss_recovery_ramp_duration_s = 10.0;
    backend.config_.gnss_recovery_initial_sigma_scale = 4.0;

    fast_livo::GnssStatus status;
    status.raw_quality = fast_livo::GnssStatus::RTK_FLOAT;
    status.num_sv = 7;
    double quality_scale = 0.0;
    double satellite_scale = 0.0;
    AuthoritativeCovarianceResult result;
    result.legacy_sigmas = backend.gnssBaseSigmas(
        gtsam::Vector3(0.25, 0.25, 0.5), status, &quality_scale,
        &satellite_scale);

    status.covariance_authoritative = true;
    result.fixed_like_sigmas = backend.gnssBaseSigmas(
        gtsam::Vector3(0.25, 0.25, 0.5), status,
        &result.authoritative_quality_scale,
        &result.authoritative_satellite_scale);
    result.float_like_sigmas = backend.gnssBaseSigmas(
        gtsam::Vector3(1.5, 1.5, 2.5), status, &quality_scale,
        &satellite_scale);
    result.clamped_sigmas = backend.gnssBaseSigmas(
        gtsam::Vector3(5.0, 4.0, 8.0), status, &quality_scale,
        &satellite_scale);

    backend.last_added_gnss_factor_stamp_ns_ = 1'000'000'000LL;
    result.recovery_scale =
        backend.updateGnssRecoverySigmaScale(ros::Time(11, 0));
    result.recovery_sigmas = backend.clampGnssSigmas(
        result.fixed_like_sigmas, result.recovery_scale);
    return result;
  }

  static gtsam::Pose3 runResultReferenceCheck() {
    const gtsam::Pose3 body_pose(gtsam::Rot3::Rz(M_PI_2),
                                 gtsam::Point3(1.0, 2.0, 3.0));
    return RtkFixedLagBackend::resultReferencePose(
        body_pose, gtsam::Point3(0.180, 0.010, -1.192));
  }

  static bool runStandardFixedLagCheck() {
    RtkFixedLagBackend backend;
    backend.config_.enable = false;
    backend.config_.save_results = false;
    backend.config_.save_text_log = false;
    backend.config_.lag_seconds = 2.0;
    backend.config_.uwb_factor_backend_en = true;
    initializeTestGraph(
        backend, RtkFixedLagBackend::RawOdomSample{ros::Time(1, 0),
                                                   gtsam::Pose3()});
    gtsam::Vector6 sigmas;
    sigmas.setConstant(0.1);
    const auto noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    for (int index = 1; index <= 10; ++index) {
      const gtsam::Key previous = gtsam::Symbol('x', index - 1);
      const gtsam::Key current = gtsam::Symbol('x', index);
      const gtsam::Pose3 pose(
          gtsam::Rot3(), gtsam::Point3(static_cast<double>(index), 0.0, 0.0));
      gtsam::NonlinearFactorGraph factors;
      factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
          previous, current,
          gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0.0, 0.0)), noise));
      gtsam::Values values;
      values.insert(current, pose);
      gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
      timestamps[current] = index + 1;
      if (!backend.updateSmoother(factors, values, timestamps)) return false;
    }

    const auto &timestamps = backend.smoother_->timestamps();
    const gtsam::Values estimate = backend.smoother_->calculateEstimate();
    return timestamps.count(gtsam::Symbol('x', 0)) == 0 &&
           timestamps.size() <= 3 &&
           estimate.exists(gtsam::Symbol('x', 10)) &&
           (estimate.at<gtsam::Pose3>(gtsam::Symbol('x', 10)).translation() -
            gtsam::Point3(10.0, 0.0, 0.0)).norm() < 1e-8;
  }
};

}  // namespace fast_livo_backend

namespace {

void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}

void testAlignment() {
  constexpr double yaw = 0.4;
  const gtsam::Rot3 rotation = gtsam::Rot3::Rz(yaw);
  const gtsam::Point3 translation(12.0, -3.0, 1.5);
  std::vector<fast_livo_backend::AlignmentPair> pairs;
  for (int i = 0; i < 30; ++i) {
    const gtsam::Point3 odom(0.5 * i, std::sin(0.2 * i), 0.05 * i);
    pairs.push_back({odom, rotation.rotate(odom) + translation});
  }
  const auto result =
      fast_livo_backend::RtkFixedLagBackend::estimateSe2Alignment(pairs);
  require(result.valid, "alignment must be observable");
  require(std::abs(result.yaw_rad - yaw) < 1e-10,
          "alignment yaw is wrong");
  require((result.translation - translation).norm() < 1e-10,
          "alignment translation is wrong");
  require(result.rmse_m < 1e-10, "alignment RMSE is wrong");
  require(result.baseline_m > 10.0, "alignment baseline is wrong");
}

void testKeyframeSelection() {
  fast_livo_backend::BackendConfig config;
  const gtsam::Pose3 origin;
  require(!fast_livo_backend::RtkFixedLagBackend::shouldCreateKeyframe(
              origin, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1, 0, 0)),
              0.1, config),
          "small motion must not create a keyframe");
  require(fast_livo_backend::RtkFixedLagBackend::shouldCreateKeyframe(
              origin, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.8, 0, 0)),
              0.1, config),
          "translation threshold must create a keyframe");
  require(fast_livo_backend::RtkFixedLagBackend::shouldCreateKeyframe(
              origin,
              gtsam::Pose3(
                  gtsam::Rot3::Rz(9.0 / 180.0 * 3.14159265358979323846),
                  gtsam::Point3()),
              0.1, config),
          "rotation threshold must create a keyframe");
  require(fast_livo_backend::RtkFixedLagBackend::shouldCreateKeyframe(
              origin, origin, 1.0, config),
          "time threshold must create a keyframe");
}

void testLeverArmFactor() {
  const gtsam::Pose3 pose(
      gtsam::Rot3::Rz(3.14159265358979323846 / 2.0),
      gtsam::Point3(1.0, 2.0, 3.0));
  const gtsam::Point3 lever_arm(1.0, 0.0, 0.0);
  const gtsam::Point3 antenna(1.0, 3.0, 3.0);
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(3, 0.1);
  fast_livo_backend::GnssPositionArmFactor factor(
      gtsam::Symbol('x', 0), antenna, lever_arm, noise);
  gtsam::Matrix jacobian;
  require(factor.evaluateError(pose, jacobian).norm() < 1e-12,
          "lever arm prediction is wrong");
  require(jacobian.rows() == 3 && jacobian.cols() == 6,
          "lever arm Jacobian dimensions are wrong");
  require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
              rejectsNonFiniteLeverArm(),
          "non-finite antenna lever arm was not rejected");
}

void testUwbRangeFactorJacobian() {
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, 0.2);
  const std::vector<gtsam::Pose3> poses{
      gtsam::Pose3(gtsam::Rot3::RzRyRx(0.2, -0.1, 0.4),
                   gtsam::Point3(1.0, 2.0, 0.5)),
      gtsam::Pose3(gtsam::Rot3::RzRyRx(-0.4, 0.3, -0.2),
                   gtsam::Point3(-3.0, 0.7, 2.1)),
      gtsam::Pose3(gtsam::Rot3::RzRyRx(0.8, 0.1, -0.5),
                   gtsam::Point3(8.0, -4.0, 1.2))};
  const std::vector<gtsam::Point3> anchors{
      gtsam::Point3(4.0, -1.0, 0.2), gtsam::Point3(-2.0, 5.0, 1.4),
      gtsam::Point3(0.5, 0.3, -2.0)};
  const std::vector<gtsam::Point3> lever_arms{
      gtsam::Point3(0.15, -0.08, 0.11),
      gtsam::Point3(-0.12, 0.04, 0.20),
      gtsam::Point3(0.05, 0.18, -0.09)};

  for (std::size_t index = 0; index < poses.size(); ++index) {
    const double measured =
        (poses[index].transformFrom(lever_arms[index]) - anchors[index])
            .norm() -
        0.25;
    fast_livo_backend::UwbRangeFactor factor(
        gtsam::Symbol('x', index), anchors[index], measured,
        lever_arms[index], noise);
    gtsam::Matrix analytical;
    const gtsam::Vector1 error = factor.evaluateError(poses[index], analytical);
    const std::function<gtsam::Vector1(const gtsam::Pose3 &)> evaluate =
        [&](const gtsam::Pose3 &pose) {
          return factor.evaluateError(pose);
        };
    const gtsam::Matrix16 numerical =
        gtsam::numericalDerivative11<gtsam::Vector1, gtsam::Pose3>(
            evaluate, poses[index], 1e-6);
    require(std::abs(error(0) - 0.25) < 1e-10,
            "UWB range residual sign is wrong");
    require((analytical - numerical).cwiseAbs().maxCoeff() < 1e-6,
            "UWB range analytical Jacobian disagrees with numerical derivative");
  }
}

void testRawPoseInterpolation() {
  const ros::Time stamp0(10, 0);
  const ros::Time stamp1(10, 100000000);
  const ros::Time target(10, 50000000);
  const gtsam::Pose3 pose0(gtsam::Rot3(), gtsam::Point3(0.0, 0.0, 0.0));
  const gtsam::Pose3 pose1(
      gtsam::Rot3::Rz(3.14159265358979323846 / 2.0),
      gtsam::Point3(2.0, 4.0, 6.0));
  gtsam::Pose3 interpolated;
  double interval_s = 0.0;
  std::string reason;
  require(fast_livo_backend::RtkFixedLagBackend::interpolatePose(
              stamp0, pose0, stamp1, pose1, target, 0.15, &interpolated,
              &interval_s, &reason),
          "valid raw pose interpolation was rejected");
  require((interpolated.translation() - gtsam::Point3(1.0, 2.0, 3.0))
                  .norm() < 1e-12,
          "raw pose translation interpolation is wrong");
  require(std::abs(gtsam::Rot3::Logmap(interpolated.rotation()).z() -
                   3.14159265358979323846 / 4.0) < 1e-12,
          "raw pose SLERP is wrong");
  require(std::abs(interval_s - 0.1) < 1e-12,
          "raw pose interpolation interval is wrong");
  require(!fast_livo_backend::RtkFixedLagBackend::interpolatePose(
              stamp0, pose0, stamp1, pose1, target, 0.05, &interpolated,
              &interval_s, &reason) &&
              reason == "RAW_ODOM_INTERPOLATION_GAP_TOO_LARGE",
          "oversized interpolation gap was not rejected precisely");
}

void testAlignmentBoundaryTransition() {
  constexpr std::int64_t kSecondNs = 1000000000LL;
  const std::int64_t cutoff_stamp_ns =
      10 * kSecondNs + 200000000LL;
  const std::int64_t boundary_stamp_ns =
      10 * kSecondNs + 300000000LL;
  const auto gnss_first = fast_livo_backend::
      RtkFixedLagBackendSelfTestAccess::runAlignmentBoundaryOrder(true);
  const auto raw_first = fast_livo_backend::
      RtkFixedLagBackendSelfTestAccess::runAlignmentBoundaryOrder(false);

  require(gnss_first.alignment_ready && raw_first.alignment_ready,
          "both callback orders must finish alignment");
  require(gnss_first.alignment_pair_count == 3 &&
              raw_first.alignment_pair_count == 3,
          "alignment must use the same three timestamped pairs");
  require(gnss_first.alignment_cutoff_stamp_ns == cutoff_stamp_ns &&
              raw_first.alignment_cutoff_stamp_ns == cutoff_stamp_ns,
          "alignment cutoff must come from the last actually used pair");
  require(gnss_first.alignment_pending == 0 &&
              raw_first.alignment_pending == 0 &&
              gnss_first.graph_pending == 0 && raw_first.graph_pending == 0,
          "both pending queues must be empty after terminal processing");
  require(gnss_first.factor_stamps == raw_first.factor_stamps &&
              gnss_first.factor_stamps ==
                  std::set<std::int64_t>{boundary_stamp_ns},
          "factor stamp sets must match across callback orders");
  require(gnss_first.graph_gnss_factor_count == 1 &&
              raw_first.graph_gnss_factor_count == 1 &&
              gnss_first.terminal_rejected == 0 &&
              raw_first.terminal_rejected == 0,
          "boundary GNSS must have exactly one factor terminal state");
  require(gnss_first.moved_to_graph_pending == 1 &&
              raw_first.moved_to_graph_pending == 0 &&
              gnss_first.transition_waiting == 1 &&
              raw_first.transition_waiting == 0,
          "alignment transition counters are wrong");
  require(gnss_first.transition_rejected == 0 &&
              raw_first.transition_rejected == 0 &&
              gnss_first.silent_drop_count == 0 &&
              raw_first.silent_drop_count == 0 &&
              gnss_first.conservation_delta == 0 &&
              raw_first.conservation_delta == 0,
          "silent_drop_count must be zero in both callback orders");
  require(gnss_first.duplicate_factor_count == 0 &&
              raw_first.duplicate_factor_count == 0,
          "duplicate_factor_count must be zero");
}

void testEndOfStreamGnssRejection() {
  const auto result = fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
      runEndOfStreamGnssCheck();
  require(result.live_rejected == 0 && result.graph_pending == 0 &&
              result.rejected == 1 && result.time_rejected == 1 &&
              result.factors == 0,
          "future GNSS must wait live, then be rejected at end of stream");
  require(result.processable_graph_pending == 1,
          "end-of-stream handling must not hide a processable graph backlog");
  require(result.last_processed_stamp_ns == 10300000000LL &&
              result.conservation_delta == 0 &&
              result.processable_conservation_delta == 0 &&
              result.silent_drop_count == 0 &&
              result.processable_silent_drop_count == 0 &&
              result.last_reject_reason ==
                  "GNSS_NO_RAW_ODOM_BRACKET_AT_END_OF_STREAM",
          "end-of-stream GNSS rejection lost its stamp, reason, or accounting");
}

void testFilteredFixedDoesNotResetAlignment() {
  const auto result = fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
      runFilteredFixedAlignmentResetCheck();
  require(result.first,
          "a filtered RTK_FIXED record must not reset collected alignment");
  require(result.second,
          "a confirmed RTK fixed loss must reset collected alignment");
}

void testGnssQualityPolicy() {
  require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
              runGnssQualityPolicyCheck(),
          "backend GNSS quality policy did not honor configured classes");
}

void testGnssWeightingAndRecoveryRamp() {
  const auto result = fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
      runGnssWeightCheck();
  require(std::abs(result.fixed_quality_scale - 1.0) < 1e-12 &&
              std::abs(result.fixed_satellite_scale - 1.0) < 1e-12,
          "Fixed covariance must remain unchanged");
  require(std::abs(result.float_quality_scale - 3.0) < 1e-12 &&
              std::abs(result.float_satellite_scale -
                       std::sqrt(10.0 / 7.0)) < 1e-12,
          "Float quality/satellite covariance inflation is wrong");
  require(std::abs(result.recovery_initial_scale - 4.0) < 1e-12 &&
              std::abs(result.recovery_rejected_later_scale - 4.0) < 1e-12 &&
              !result.recovery_started_before_accept &&
              std::abs(result.recovery_float_hold_scale - 4.0) < 1e-12 &&
              std::abs(result.recovery_before_fixed_stable_scale - 4.0) <
                  1e-12 &&
              !result.recovery_fade_started_before_fixed_stable &&
              result.recovery_float_rate_limited_before_period &&
              result.recovery_float_rate_allowed_at_period &&
              !result.recovery_float_rate_applied_to_fixed &&
              !result.recovery_float_rate_applied_after_fade &&
              std::abs(result.recovery_midpoint_scale - 2.5) < 1e-12 &&
              std::abs(result.recovery_finished_scale - 1.0) < 1e-12,
          "GNSS recovery must hold Float weak until stable Fixed factors");
}

void testAuthoritativeGnssCovariance() {
  const auto result = fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
      runAuthoritativeCovarianceCheck();
  const double legacy_scale = 3.0 * std::sqrt(10.0 / 7.0);
  require((result.legacy_sigmas -
           gtsam::Vector3(0.25 * legacy_scale, 0.25 * legacy_scale,
                          0.5 * legacy_scale))
                  .norm() < 1e-12,
          "non-authoritative Pose/legacy covariance behavior changed");
  require((result.fixed_like_sigmas - gtsam::Vector3(0.25, 0.25, 0.5))
                  .norm() < 1e-12 &&
              std::abs(result.authoritative_quality_scale - 1.0) < 1e-12 &&
              std::abs(result.authoritative_satellite_scale - 1.0) < 1e-12,
          "authoritative Fixed-like covariance was inflated again");
  require((result.float_like_sigmas - gtsam::Vector3(1.5, 1.5, 2.5))
                  .norm() < 1e-12,
          "authoritative Float-like covariance was inflated again");
  require((result.clamped_sigmas - gtsam::Vector3(2.0, 2.0, 3.0)).norm() <
              1e-12,
          "authoritative covariance did not retain configured max clamps");
  require(std::abs(result.recovery_scale - 4.0) < 1e-12 &&
              (result.recovery_sigmas - gtsam::Vector3(1.0, 1.0, 2.0))
                      .norm() < 1e-12,
          "authoritative covariance bypassed the existing recovery scale");
}

void testResultReferenceLeverArm() {
  const gtsam::Pose3 result =
      fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
          runResultReferenceCheck();
  require((result.translation() - gtsam::Point3(0.990, 2.180, 1.808)).norm() <
              1e-12 &&
              result.rotation().equals(gtsam::Rot3::Rz(M_PI_2), 1e-12),
          "saved result pose did not rotate the body-frame scoring lever arm");
}

void testTrueFixedLagMarginalization() {
  gtsam::IncrementalFixedLagSmoother smoother(2.0);
  gtsam::Vector6 sigmas;
  sigmas.setConstant(0.1);
  const auto noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);

  for (int i = 0; i <= 10; ++i) {
    const gtsam::Key key = gtsam::Symbol('x', i);
    const gtsam::Pose3 pose(gtsam::Rot3(), gtsam::Point3(i, 0.0, 0.0));
    gtsam::NonlinearFactorGraph factors;
    if (i == 0) {
      factors.add(gtsam::PriorFactor<gtsam::Pose3>(key, pose, noise));
    } else {
      factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
          gtsam::Symbol('x', i - 1), key,
          gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0.0, 0.0)),
          noise));
    }
    gtsam::Values values;
    values.insert(key, pose);
    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    timestamps[key] = i;
    smoother.update(factors, values, timestamps);
  }

  require(smoother.timestamps().size() <= 3,
          "fixed-lag state count grew beyond the 2-second window");
  for (const auto &entry : smoother.timestamps())
    require(entry.second >= 8.0,
            "fixed-lag smoother retained an expired variable");
}

void testUwbAndBetweenShareFixedLagGraph() {
  // Synthetic factor-level regression only: no hardware calibration or UWB3
  // time-validity claim. Both runs use identical node times, priors and noise.
  const auto run = [](bool add_ranges) {
    gtsam::IncrementalFixedLagSmoother smoother(2.0);
    gtsam::Vector6 sigmas;
    sigmas << 0.0003, 0.0003, 0.0003, 0.05, 0.001, 0.001;
    const auto between_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    const auto prior_noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.001);
    const auto range_noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(2.5),
        gtsam::noiseModel::Isotropic::Sigma(1, 0.10));
    const gtsam::Point3 anchor(15.0, 4.0, 0.0);
    for (int i = 0; i <= 10; ++i) {
      const gtsam::Key key = gtsam::Symbol('x', i);
      const gtsam::Pose3 raw(gtsam::Rot3(), gtsam::Point3(1.01 * i, 0, 0));
      gtsam::NonlinearFactorGraph factors;
      if (i == 0)
        factors.add(gtsam::PriorFactor<gtsam::Pose3>(key, raw, prior_noise));
      else
        factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
            gtsam::Symbol('x', i - 1), key,
            gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1.01, 0, 0)),
            between_noise));
      if (add_ranges)
        factors.add(fast_livo_backend::UwbRangeFactor(
            key, anchor, (gtsam::Point3(i, 0, 0) - anchor).norm(),
            gtsam::Point3::Zero(), range_noise));
      gtsam::Values values;
      values.insert(key, raw);
      gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
      timestamps[key] = i;
      smoother.update(factors, values, timestamps);
    }
    std::size_t between_count = 0, range_count = 0;
    for (const auto &factor : smoother.getFactors()) {
      if (dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3> *>(factor.get())) ++between_count;
      if (dynamic_cast<const fast_livo_backend::UwbRangeFactor *>(factor.get())) ++range_count;
    }
    require(smoother.timestamps().size() <= 3 && between_count >= 2,
            "shared graph lost BetweenFactors or failed fixed-lag marginalization");
    require(add_ranges ? range_count >= 2 : range_count == 0,
            "shared graph UWB factor presence is wrong");
    return smoother.calculateEstimate<gtsam::Pose3>(gtsam::Symbol('x', 10)).x();
  };
  const double baseline_x = run(false), ranges_x = run(true);
  require(std::abs(baseline_x - 10.1) < 1e-8 &&
              std::isfinite(ranges_x) && ranges_x < baseline_x - 1e-4 && ranges_x > 9.9,
          "UWB factor did not produce a bounded change in the shared graph");
  std::cout << "SYNTHETIC_SHARED_GRAPH baseline_x=" << baseline_x
            << " uwb_x=" << ranges_x << " (not a real-data fusion result)\n";
}

void testStandardFixedLagMarginalization() {
  require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
              runStandardFixedLagCheck(),
          "fixed-lag graph did not marginalize the initial key correctly");
}

}  // namespace

void testLocalizationQualityEvidence() {
  using fast_livo_backend::LocalizationQuality;
  LocalizationQuality q;
  q.status(1, true, 4, 4);
  q.factor(1, true, "ACCEPTED");
  require(q.observationState(1, true, true, 2, false, true) ==
              "NO_DETECTED_OBSERVATION_CONFLICT", "normal quality evidence");
  require(q.observationState(1, true, true, 1, false, true) ==
              "UWB_ANCHORS_INSUFFICIENT", "one anchor evidence");
  require(q.observationState(1, true, true, 2, true, true) ==
              "UWB_GEOMETRY_DEGENERATE", "geometry evidence");
  q.factor(1.5, false, "GNSS_NIS_TOO_LARGE");
  q.factor(1.5, false, "GNSS_NIS_TOO_LARGE");
  q.factor(1.4, false, "GNSS_NIS_TOO_LARGE");
  require(q.rejection_streak == 1 && !q.persistent_conflict &&
              q.ignored_old_evidence == 2, "duplicates cannot manufacture persistent conflict");
  q.factor(2, true, "ACCEPTED");
  require(!q.persistent_conflict, "isolated outlier does not request relocation");
  q.status(3, false, 0, 0);
  require(q.observationState(3, true, true, 2, false, true) ==
              "GNSS_UNAVAILABLE", "NoFix cannot be accepted quality");
  q.status(4, true, 4, 4);
  q.factor(4, false, "GNSS_NIS_TOO_LARGE");
  q.factor(4.5, false, "GNSS_NIS_TOO_LARGE");
  q.factor(5, false, "GNSS_NIS_TOO_LARGE");
  require(q.persistent_conflict && q.observationState(5, true, true, 0, false, true) ==
              "PERSISTENT_GNSS_UWB_STATE_CONFLICT_SOURCE_UNKNOWN", "historical conflict survives empty UWB support");
  q.status(5.5, true, 4, 4);
  q.factor(5.5, true, "ACCEPTED");
  require(q.persistent_conflict && q.reception_resumed && q.observationState(
              5.5, true, true, 2, false, true) ==
              "GNSS_RECEPTION_RESUMED_ABSOLUTE_UNCONFIRMED", "reacceptance cannot clear trust warning");
  q.status(3, true, 4, 4);
  require(q.status_stamp == 5.5, "late status cannot refresh availability");
  require(q.observationState(7, true, true, 2, false, true) ==
              "GNSS_UNAVAILABLE", "silent GNSS loss expires on sensor clock");
  LocalizationQuality coherent_shift;
  for (int i = 1; i <= 4; ++i) coherent_shift.factor(i, true, "ACCEPTED");
  require(!coherent_shift.persistent_conflict, "undetectable coherent shift is not fabricated as detected");
  // The quality observer consumes decisions, never re-gates NIS (including the
  // 9.036/8.963 UWB scheduling boundary), and has no trust/reset output API.
  require(!LocalizationQuality::fresh(1, 2, 1), "future stamps cannot be fresh");
  std::cout << "localization_quality_evidence_self_test: PASS" << std::endl;
}

int main() {
  ros::Time::init();
  try {
    testLocalizationQualityEvidence();
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
                uwbPendingCapacityBeforeInitialization(),
            "UWB queue capacity must hold before alignment/graph initialization");
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::captureOnlyAdmission(), "FRAME7 and receive-only timestamps cannot enter the graph");
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::genericIngressOrdering(), "generic UWB admission, ordering and duplicate identity");
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::uwb3DiagnosticContract(),
            "UWB3 metadata/time/bias/disabled-factor contract failed");
    testAlignment();
    testKeyframeSelection();
    testLeverArmFactor();
    testUwbRangeFactorJacobian();
    fast_livo_backend::RtkFixedLagBackendSelfTestAccess::runStandaloneUwb();
    testRawPoseInterpolation();
    testAlignmentBoundaryTransition();
    testEndOfStreamGnssRejection();
    testFilteredFixedDoesNotResetAlignment();
    testGnssQualityPolicy();
    testGnssWeightingAndRecoveryRamp();
    fast_livo_backend::RtkFixedLagBackendSelfTestAccess::runGnssNoiseChecks();
    fast_livo_backend::RtkFixedLagBackendSelfTestAccess::runGnssBiasChecks();
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
                runGnssReacquisitionCheck(),
            "consistent Fixed reacquisition checks failed");
    testAuthoritativeGnssCovariance();
    require(fast_livo_backend::RtkFixedLagBackendSelfTestAccess::
                runGravityConsistencyCheck(),
            "gravity consistency checks failed");
    testResultReferenceLeverArm();
    testTrueFixedLagMarginalization();
    testUwbAndBetweenShareFixedLagGraph();
    testStandardFixedLagMarginalization();
  } catch (const std::exception &error) {
    std::cerr << "rtk_fixed_lag_backend_self_test: FAIL: " << error.what()
              << std::endl;
    return 1;
  }
  std::cout << "rtk_fixed_lag_backend_self_test: PASS" << std::endl;
  return 0;
}
