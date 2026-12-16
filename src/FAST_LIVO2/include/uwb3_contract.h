#pragma once

#include <uwb_serial_driver/UwbRangeArray.h>
#include <cmath>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

// Transport/ingress contract only. No factor math, calibration or graph access.
namespace uwb3_contract {
using EventKey = std::tuple<std::uint64_t, std::uint32_t, std::uint32_t, std::uint16_t>;

inline bool isUwb3(const uwb_serial_driver::UwbRangeArray &message,
                   const uwb_serial_driver::UwbRange &range) {
  return message.protocol == "uwb3" || range.source_format == "uwb3";
}

inline EventKey eventKey(const uwb_serial_driver::UwbRange &range) {
  return std::make_tuple(range.device_segment, range.device_session,
                         range.sequence, range.anchor_id);
}

inline std::vector<uwb_serial_driver::UwbRangeArray> independentAttempts(
    const uwb_serial_driver::UwbRangeArray &message) {
  std::vector<uwb_serial_driver::UwbRangeArray> output;
  for (const auto &range : message.ranges) {
    output.push_back(message);
    output.back().ranges = {range};
  }
  return output;
}

inline std::string rejection(const uwb_serial_driver::UwbRangeArray &message,
                              const uwb_serial_driver::UwbRange &range) {
  if (message.protocol != "uwb3" || range.source_format != "uwb3") return "PROTOCOL_MISMATCH";
  if (range.duplicate) return "DUPLICATE_EVENT";
  const bool midpoint = range.end_us >= range.start_us &&
      range.measure_us == range.start_us + (range.end_us - range.start_us) / 2;
  if (!range.crc_valid || range.protocol_version != 1 || message.tag_id != 0 ||
      (range.anchor_id != 1 && range.anchor_id != 2) || !range.device_valid ||
      !range.valid || !range.time_valid || !range.time_consistent || !midpoint ||
      range.status != "OK" || !std::isfinite(range.distance_m) || range.distance_m <= 0)
    return "INVALID_UWB3_RANGE";
  if (range.sequence_state == "out_of_order" || range.sequence_state == "sequence_conflict")
    return "STALE_OR_CONFLICTING_EVENT";
  if (message.mapping_state == "INVALID" || message.mapping_state == "ACQUIRING")
    return "TIME_MAPPING_INVALID:" + message.mapping_reject_reason;
  if (message.mapping_state != "FUSION_VALID" || !message.absolute_offset_known ||
      message.timestamp_uncertainty_ns == std::numeric_limits<std::uint64_t>::max())
    return "TIME_MAPPING_NOT_FUSION_VALID";
  if (message.header.stamp.isZero() || message.timestamp_uncertainty_ns == 0 ||
      message.timestamp_source != message.TIM5_RELATIVE_LIVOX ||
      message.host_measure_monotonic_ns == 0 || message.anchor_epoch == 0)
    return "INVALID_UWB3_TIMESTAMP";
  if (message.apparent_age_ns < 0 || message.apparent_age_ns > 1000000000LL)
    return "STALE_UWB3_MEASUREMENT";
  return "";
}
}  // namespace uwb3_contract
