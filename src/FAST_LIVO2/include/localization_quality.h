#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace fast_livo_backend {

// Read-only evidence bookkeeping. No estimator, admission, or reset operations.
struct LocalizationQuality {
  static constexpr double kFreshGnssS = 1.0;
  static constexpr double kFreshUwbS = 0.5;
  double status_stamp = -1.0, decision_stamp = -1.0;
  double accepted_stamp = -1.0, conflict_start = -1.0;
  double conflict_evidence_stamp = -1.0;
  bool status_usable = false, last_factor_accepted = false;
  bool persistent_conflict = false, reception_resumed = false;
  unsigned raw_quality = 0, filtered_quality = 0, rejection_streak = 0;
  std::uint64_t ignored_old_evidence = 0;
  std::string decision = "NO_FACTOR_DECISION";

  static bool fresh(double now, double stamp, double limit) {
    return std::isfinite(now) && stamp >= 0 && now >= stamp && now - stamp <= limit;
  }

  void status(double stamp, bool usable, unsigned raw, unsigned filtered) {
    if (!std::isfinite(stamp) || stamp <= 0 || stamp <= status_stamp) {
      ++ignored_old_evidence;
      return;
    }
    status_stamp = stamp;
    status_usable = usable;
    raw_quality = raw;
    filtered_quality = filtered;
  }

  // Called only after factor acceptance, or a position/NIS gate rejection.
  // Other ingress rejections remain in the existing backend counters/log.
  void factor(double stamp, bool accepted, const std::string &reason) {
    if (!std::isfinite(stamp) || stamp <= 0 || stamp <= decision_stamp) {
      ++ignored_old_evidence;
      return;
    }
    const bool contiguous = fresh(stamp, decision_stamp, kFreshGnssS);
    decision_stamp = stamp;
    last_factor_accepted = accepted;
    decision = reason;
    if (accepted) {
      if (persistent_conflict ||
          (accepted_stamp >= 0 && stamp - accepted_stamp > kFreshGnssS))
        reception_resumed = true;
      accepted_stamp = stamp;
      rejection_streak = 0;
      conflict_start = -1;
    } else {
      if (!contiguous || rejection_streak == 0) {
        rejection_streak = 0;
        conflict_start = stamp;
      }
      ++rejection_streak;
      if (rejection_streak >= 3 && stamp - conflict_start >= 1.0) {
        persistent_conflict = true;
        conflict_evidence_stamp = stamp;
      }
    }
  }

  std::string observationState(double now, bool gnss_enabled,
                               bool uwb_enabled, unsigned fresh_anchors,
                               bool degenerate, bool ever_uwb) const {
    if (gnss_enabled && (!status_usable || !fresh(now, status_stamp, kFreshGnssS)))
      return "GNSS_UNAVAILABLE";
    if (persistent_conflict && !last_factor_accepted)
      return ever_uwb ? "PERSISTENT_GNSS_UWB_STATE_CONFLICT_SOURCE_UNKNOWN"
                      : "PERSISTENT_GNSS_STATE_CONFLICT_SOURCE_UNKNOWN";
    if (reception_resumed)
      return "GNSS_RECEPTION_RESUMED_ABSOLUTE_UNCONFIRMED";
    if (gnss_enabled && !fresh(now, accepted_stamp, kFreshGnssS))
      return "GNSS_FACTOR_ACCEPTANCE_UNCONFIRMED";
    if (gnss_enabled && !last_factor_accepted) return "GNSS_GATE_REJECTION";
    if (uwb_enabled && fresh_anchors < 2) return "UWB_ANCHORS_INSUFFICIENT";
    if (uwb_enabled && degenerate) return "UWB_GEOMETRY_DEGENERATE";
    if (!gnss_enabled && !uwb_enabled) return "NO_ABSOLUTE_SENSOR_ENABLED";
    return "NO_DETECTED_OBSERVATION_CONFLICT";
  }
  // ponytail: evidence is latched for this process lifetime. No trusted external
  // confirmation contract exists yet; do not add automatic clearing/recovery.
};
}  // namespace fast_livo_backend
