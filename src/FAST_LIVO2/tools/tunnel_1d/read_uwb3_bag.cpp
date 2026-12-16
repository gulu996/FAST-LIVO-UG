// Read an original ROS recording without a master, topics or device access.
#include "uwb3_contract.h"
#include "uwb_ingress.h"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using Array = uwb_serial_driver::UwbRangeArray;
using Range = uwb_serial_driver::UwbRange;
constexpr int64_t kMaxAnchorDeltaNs = 100000000;  // LivoxImuTimeMapper default.
constexpr int64_t kMaxRecorderDelayNs = 250000000;  // Offline replay deadline.
constexpr uint64_t kMaxRosNs = (uint64_t{1} << 32)*1000000000 - 1;
constexpr char kTopic[] = "/uwb/backend_ranges";

std::string csv(const std::string& str) {
  std::string out = "\"";
  for (char c : str) {
    if (c == '"') out += '"';
    out += c;
  }
  return out + '"';
}

std::string admission(const Array& m, const Range& r) {
  auto reason = uwb_ingress::captureOnlyRejection(m, r);
  if (!reason.empty()) return reason;
  if (uwb_ingress::simulated(m)) return "SIMULATED_ON_HARDWARE_PATH";
  if (m.protocol != "uwb3" || r.source_format != "uwb3") return "PROTOCOL_MISMATCH";
  reason = uwb3_contract::rejection(m,r);
  if (!reason.empty()) return reason;
  if (m.ranges.size() != 1) return "EXPECTED_SINGLE_UWB3_ATTEMPT";
  if (!m.mapping_reject_reason.empty() || !r.rejection_reason.empty() ||
      r.reject_reason != r.ACCEPTED) return "UPSTREAM_REJECTION";
  if (m.mapping_source.empty()) return "MISSING_CLOCK_PROVENANCE";
  auto labels = m.header.frame_id + " " + m.mapping_source;
  std::transform(labels.begin(), labels.end(), labels.begin(),
                 [](unsigned char c){return std::tolower(c);});
  if (labels.find("replay") != std::string::npos ||
      labels.find("uncalibrated") != std::string::npos)
    return "REPLAY_OR_UNCALIBRATED_CLOCK";
  if (m.session_id != m.anchor_epoch || m.round_sequence != r.sequence ||
      !r.report_us || r.report_us < r.end_us)
    return "INCONSISTENT_WIRE_OR_EPOCH_IDENTITY";
  if (r.sequence_state != "first" && r.sequence_state != "next" &&
      r.sequence_state != "gap" && r.sequence_state != "wrap" &&
      r.sequence_state != "wrap_gap") return "UNVERIFIED_SEQUENCE";
  if (!r.quality_valid || !std::isfinite(r.rx_power_dbm) || !std::isfinite(r.fp_power_dbm))
    return "MISSING_RADIO_QUALITY";
  return {};
}

std::string delivery(const Array& m, const ros::Time& record, int64_t& arrival) {
  // Signed arithmetic only after bounding each original uint64. Measurement
  // and arrival are mapped separately through the very same Livox epoch.
  for (const auto ns : {m.host_receive_monotonic_ns, m.host_measure_monotonic_ns,
                        m.anchor_imu_stamp_ns, m.anchor_host_monotonic_ns})
    if (!ns || ns > kMaxRosNs) return "MISSING_OR_INVALID_CLOCK_EVIDENCE";
  if (!m.anchor_sequence || !m.anchor_uncertainty_ns ||
      m.anchor_uncertainty_ns == UINT64_MAX || m.host_receive_stamp.isZero() || record.isZero())
    return "MISSING_OR_INVALID_CLOCK_EVIDENCE";
  const int64_t anchor = m.anchor_host_monotonic_ns;
  const int64_t measure_dt = static_cast<int64_t>(m.host_measure_monotonic_ns) - anchor;
  const int64_t receive_dt = static_cast<int64_t>(m.host_receive_monotonic_ns) - anchor;
  if (receive_dt < measure_dt || std::abs(measure_dt) > kMaxAnchorDeltaNs ||
      std::abs(receive_dt) > kMaxAnchorDeltaNs) return "STALE_OR_INCONSISTENT_ANCHOR";
  const int64_t mapped_measure = static_cast<int64_t>(m.anchor_imu_stamp_ns) + measure_dt;
  if (mapped_measure != static_cast<int64_t>(m.header.stamp.toNSec()))
    return "HEADER_DOES_NOT_MATCH_ANCHOR";
  const int64_t delay = static_cast<int64_t>(record.toNSec()) -
                        static_cast<int64_t>(m.host_receive_stamp.toNSec());
  if (delay < 0 || delay > kMaxRecorderDelayNs) return "RECORDER_CLOCK_OR_DELAY";
  const int64_t candidate = static_cast<int64_t>(m.anchor_imu_stamp_ns) + receive_dt + delay;
  if (candidate < mapped_measure || candidate > static_cast<int64_t>(kMaxRosNs))
    return "INVALID_DELIVERY_TIME";
  arrival = candidate;
  return {};
}

void checkClockArithmetic() {
  // Clock arithmetic only. This test creates no valid hardware observation.
  Array m;
  m.anchor_imu_stamp_ns = 5000000000;
  m.anchor_host_monotonic_ns = 1000000000;
  m.anchor_sequence = 2;
  m.anchor_uncertainty_ns = 10000;
  m.host_measure_monotonic_ns = 980000000;
  m.host_receive_monotonic_ns = 1010000000;
  m.header.stamp.fromNSec(4980000000);
  m.host_receive_stamp = ros::Time(20,0);
  int64_t arrival = 0;
  if (!delivery(m,ros::Time(20,10000000),arrival).empty() || arrival != 5020000000)
    throw std::runtime_error("measurement/receipt/recorder time arithmetic");
  if (delivery(m,ros::Time(19,999999999),arrival) != "RECORDER_CLOCK_OR_DELAY" ||
      delivery(m,ros::Time(21,0),arrival) != "RECORDER_CLOCK_OR_DELAY")
    throw std::runtime_error("recorder-domain or delay gate");
  m.header.stamp.fromNSec(4980000001);
  if (delivery(m,ros::Time(20,0),arrival) != "HEADER_DOES_NOT_MATCH_ANCHOR")
    throw std::runtime_error("inconsistent header");
  std::cout << "PASS Livox measurement/receipt/recorder arithmetic and rejection checks\n";
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: tunnel_read_uwb3_bag ORIGINAL.bag > audit.csv\n";
    return 2;
  }
  try {
    if (std::string(argv[1]) == "--self-test-clock") {
      checkClockArithmetic();
      return 0;
    }
    rosbag::Bag bag(argv[1], rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(kTopic));
    if (!view.size()) throw std::runtime_error("bag lacks " + std::string(kTopic));
    std::set<uwb3_contract::EventKey> seen;
    std::set<uint64_t> retired_epochs;
    uint64_t current_epoch = 0;
    size_t accepted = 0, attempts = 0, empty = 0;
    int64_t last_delivery = 0;
    std::cout << "session,tag,anchor,sequence,t,arrival_s,range_m,valid,quality_valid,"
                 "rx_power_dbm,fp_power_dbm,time_uncertainty_s,reason,protocol,"
                 "source_format,mapping_state,mapping_source,range_rejection,mapping_rejection,"
                 "device_segment,device_session,anchor_epoch,header_ns,record_ns,host_receive_ns,"
                 "host_receive_monotonic_ns,host_measure_monotonic_ns,anchor_imu_stamp_ns,"
                 "anchor_host_monotonic_ns,sequence_state,duplicate,timestamp_source,"
                 "timestamp_uncertainty_ns,absolute_offset_known,time_valid,measure_us,"
                 "report_us,raw_distance_m,callerid\n"
              << std::setprecision(17);
    for (const auto& item : view) {
      const auto m = item.instantiate<Array>();
      if (!m) throw std::runtime_error("wrong /uwb/backend_ranges message schema");
      const auto connection = item.getConnectionHeader();
      const std::string caller = connection && connection->count("callerid")
                                     ? connection->at("callerid") : "";
      if (m->ranges.empty()) ++empty;
      for (const auto& r : m->ranges) {
        ++attempts;
        auto reason = admission(*m,r);
        int64_t arrival = 0;
        if (reason.empty()) reason = delivery(*m, item.getTime(), arrival);
        if (reason.empty() && retired_epochs.count(m->anchor_epoch)) reason = "RETIRED_ANCHOR_EPOCH";
        if (reason.empty() && arrival < last_delivery) reason = "MAPPED_DELIVERY_REGRESSION";
        if (reason.empty() && !seen.insert(uwb3_contract::eventKey(r)).second)
          reason = "DUPLICATE_DEVICE_EVENT";
        if (reason.empty()) {
          reason = "OK";
          last_delivery = arrival;
          if (current_epoch && current_epoch != m->anchor_epoch) retired_epochs.insert(current_epoch);
          current_epoch = m->anchor_epoch;
          ++accepted;
        }
        std::cout << r.device_segment << ':' << r.device_session << ':' << m->anchor_epoch << ','
                  << m->tag_id << ',' << r.anchor_id << ',' << r.sequence << ',';
        if (!m->header.stamp.isZero()) std::cout << m->header.stamp.toSec();
        std::cout << ',';
        if (arrival) std::cout << arrival*1e-9;
        std::cout << ',' << r.distance_m << ',' << int(r.valid) << ',' << int(r.quality_valid)
                  << ',' << r.rx_power_dbm << ',' << r.fp_power_dbm << ',';
        if (m->timestamp_uncertainty_ns && m->timestamp_uncertainty_ns != UINT64_MAX)
          std::cout << m->timestamp_uncertainty_ns*1e-9;
        std::cout << ',' << csv(reason) << ',' << csv(m->protocol) << ',' << csv(r.source_format)
                  << ',' << csv(m->mapping_state) << ',' << csv(m->mapping_source)
                  << ',' << csv(r.rejection_reason) << ',' << csv(m->mapping_reject_reason)
                  << ',' << r.device_segment << ',' << r.device_session << ',' << m->anchor_epoch
                  << ',' << m->header.stamp.toNSec() << ',' << item.getTime().toNSec()
                  << ',' << m->host_receive_stamp.toNSec() << ',' << m->host_receive_monotonic_ns
                  << ',' << m->host_measure_monotonic_ns << ',' << m->anchor_imu_stamp_ns
                  << ',' << m->anchor_host_monotonic_ns << ',' << csv(r.sequence_state)
                  << ',' << int(r.duplicate) << ',' << int(m->timestamp_source)
                  << ',' << m->timestamp_uncertainty_ns << ',' << int(m->absolute_offset_known)
                  << ',' << int(r.time_valid) << ',' << r.measure_us << ',' << r.report_us
                  << ',' << r.raw_distance_m << ',' << csv(caller) << '\n';
      }
    }
    std::cerr << "attempts=" << attempts << " accepted=" << accepted << " empty_arrays=" << empty << '\n';
    if (!std::cout.good() || !attempts) throw std::runtime_error("empty or unwritable audit stream");
  } catch (const std::exception& e) {
    std::cerr << "tunnel_read_uwb3_bag: " << e.what() << '\n';
    return 1;
  }
}
