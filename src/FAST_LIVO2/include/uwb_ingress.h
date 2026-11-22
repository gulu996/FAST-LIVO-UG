#pragma once
#include <uwb_serial_driver/UwbRangeArray.h>
#include <tuple>
#include <algorithm>
#include <cctype>
#include <string>

// Shared admission rules; never manufacture hardware time-mapping validity.
namespace uwb_ingress {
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
