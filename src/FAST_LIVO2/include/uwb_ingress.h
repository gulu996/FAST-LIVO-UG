#pragma once
#include <uwb_serial_driver/UwbRangeArray.h>
#include <tuple>
#include <algorithm>
#include <cctype>
#include <string>

// Shared admission rules; never manufacture hardware time-mapping validity.
namespace uwb_ingress {
inline std::string captureOnlyRejection(const uwb_serial_driver::UwbRangeArray& m,
                                       const uwb_serial_driver::UwbRange& r) {
  auto lower = [](std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return std::tolower(c); });
    return text;
  };
  // FRAME7 has no verified RF measurement-time contract. Claimed validity bits
  // cannot promote this capture format, including a forged FUSION_VALID state.
  const auto protocol = lower(m.protocol), format = lower(r.source_format);
  if (protocol.find("frame7") != std::string::npos || format.find("frame7") != std::string::npos)
    return "FRAME7_MEASUREMENT_TIME_UNVERIFIED";
  // Explicit receipt-only provenance remains diagnostic even if a format label
  // is absent. Legacy generic senders without these markers keep their contract.
  if (lower(m.mapping_state) == "receive_time_mapped" ||
      lower(m.mapping_source) == "host_arrival_only" ||
      protocol.find("capture_only") != std::string::npos)
    return "RECEIVE_TIME_ONLY";
  return "";
}
inline bool simulated(const uwb_serial_driver::UwbRangeArray& m) {
  auto marked = [](std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return std::tolower(c); });
    return text.find("simulated") != std::string::npos;
  };
  if (marked(m.protocol) || marked(m.header.frame_id) || marked(m.mapping_state) || marked(m.mapping_source)) return true;
  for (const auto& r : m.ranges) if (marked(r.source_format)) return true;
  return false;
}
using EventKey = std::tuple<std::string, uint64_t, uint16_t, uint16_t, uint64_t, uint64_t>;
inline EventKey eventKey(const uwb_serial_driver::UwbRangeArray& m,
                         const uwb_serial_driver::UwbRange& r) {
  // Legacy senders without sequence IDs fall back to the original sensor stamp.
  return std::make_tuple(m.protocol, m.session_id, m.tag_id, r.anchor_id,
                         m.round_sequence, m.round_sequence ? 0 : m.header.stamp.toNSec());
}
} // namespace uwb_ingress
