#include "uwb_manager.h"
#include "uwb3_contract.h"
#include <ros/serialization.h>

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

struct UwbManagerSelfTestAccess {
  static void captureOnlyAdmission() {
    UwbManager m; m.setInputMode("external_topic");
    uwb_serial_driver::UwbRangeArray x;
    x.protocol="H743_FRAME7_V2_CAPTURE_ONLY"; x.header.stamp=ros::Time(10,0);
    x.timestamp_source=x.HOST_RECEIVE_LOCAL;
    x.timestamp_uncertainty_ns=std::numeric_limits<uint64_t>::max();
    x.mapping_state="RECEIVE_TIME_MAPPED";
    uwb_serial_driver::UwbRange r; r.source_format="FRAME7_V2";
    r.anchor_id=1; r.valid=true; r.raw_range_m=r.corrected_range_m=3.; x.ranges={r};
    m.ingestExternalRanges(x);
    // Neither forged timing flags nor changing just one format label grants admission.
    x.mapping_state="FUSION_VALID"; x.absolute_offset_known=true;
    x.timestamp_source=x.TIM5_RELATIVE_LIVOX; x.timestamp_uncertainty_ns=1;
    x.ranges[0].time_valid=x.ranges[0].time_consistent=true;
    m.ingestExternalRanges(x);
    x.protocol="uwb3"; m.ingestExternalRanges(x);
    x.protocol="frame7"; x.ranges[0].source_format="uwb3"; m.ingestExternalRanges(x);
    assert(m.transport_counts_["FRAME7_MEASUREMENT_TIME_UNVERIFIED"]==4);
    x.protocol="legacy"; x.ranges[0].source_format="pairs";
    x.mapping_state="RECEIVE_TIME_MAPPED"; m.ingestExternalRanges(x);
    x.mapping_state="FUSION_VALID"; x.mapping_source="HOST_ARRIVAL_ONLY"; m.ingestExternalRanges(x);
    assert(m.transport_counts_["RECEIVE_TIME_ONLY"]==2);
    assert(m.pendingMeasurementCount()==0 && m.seen_external_.empty());
    assert(m.transport_counts_["RECEIVED"]==6 && m.transport_counts_["FORWARDED"]==0);
  }
  static void ingressAccounting() {
    UwbManager m; m.setInputMode("external_topic");
    uwb_serial_driver::UwbRangeArray x; x.protocol="simulated";
    x.header.stamp=ros::Time(10,0);x.round_sequence=1;
    x.timestamp_source=x.REPLAY_PRESERVED;x.timestamp_uncertainty_ns=1;
    uwb_serial_driver::UwbRange r;r.anchor_id=1;r.valid=true;r.raw_range_m=3.;x.ranges={r};
    m.ingestExternalRanges(x);assert(m.transport_counts_["SIMULATED_DISABLED"]==1);
    m.allow_simulated_=true;m.ingestExternalRanges(x);m.ingestExternalRanges(x);
    assert(m.transport_counts_["DUPLICATE_EVENT"]==1);
    x.round_sequence=2;x.header.stamp=ros::Time(9,900000000);m.ingestExternalRanges(x);
    m.reorder_hold_s_=.05;
    auto batch=m.takeRecentMeasurements(10.0);
    assert(batch.size()==1&&batch.front().stamp==9.9&&m.pendingMeasurementCount()==1);
    m.publishBackendMeasurements(batch,9.); // No publisher: explicitly counted, not silently lost.
    batch=m.takeRecentMeasurements(10.6);assert(batch.empty());
    assert(m.transport_counts_["STALE_MEASUREMENT"]==1);
    x.timestamp_source=x.INVALID;m.ingestExternalRanges(x);
    x.timestamp_source=x.REPLAY_PRESERVED;x.timestamp_uncertainty_ns=0;m.ingestExternalRanges(x);
    x.timestamp_uncertainty_ns=1;m.max_queue_size_=2;
    for(int i=3;i<6;++i){x.round_sequence=i;x.header.stamp=ros::Time(11+i,0);m.ingestExternalRanges(x);}
    assert(m.transport_counts_["QUEUE_OVERFLOW"]==1);
    for(auto &q:m.measurement_queue_)q.arrival_steady-=std::chrono::seconds(2);
    m.diagnosticsTick(ros::WallTimerEvent());assert(m.transport_counts_["QUEUE_WAIT_TIMEOUT"]==2);
    m.en_=true;m.latest_raw_stamp_=10.;m.forwardMeasurementsAt(9.,1.);
    assert(m.latest_raw_stamp_==10.&&m.transport_counts_["RAW_CLOCK_REJECTED"]==1);
    // Legacy text replay keeps its existing explicit rewind/reset behavior.
    m.input_mode_="internal";m.input_source_="replay";m.forwardMeasurementsAt(9.,1.);assert(m.latest_raw_stamp_==9.);
    uint64_t terminal=0;for(const auto &n:m.transport_counts_)if(n.first!="RECEIVED"&&n.first!="RAW_CLOCK_REJECTED")terminal+=n.second;
    assert(terminal==m.transport_counts_["RECEIVED"]&&m.in_flight_==0&&m.pendingMeasurementCount()==0);
  }
};

int main()
{
  ros::Time::init();
  UwbManagerSelfTestAccess::captureOnlyAdmission();
  UwbManagerSelfTestAccess::ingressAccounting();
  double corrected_range_m = 0.0;
  UwbRejectReason range_reject_reason = UwbRejectReason::NONE;
  assert(correctUwbRangeValue(8.476, 0.316, corrected_range_m, range_reject_reason));
  assert(std::fabs(corrected_range_m - 8.160) < 1e-12);
  assert(range_reject_reason == UwbRejectReason::NONE);
  assert(correctUwbRangeValue(8.476, 0.0, corrected_range_m, range_reject_reason));
  assert(corrected_range_m == 8.476);
  assert(correctUwbRangeValue(8.476, -0.1, corrected_range_m, range_reject_reason));
  assert(std::fabs(corrected_range_m - 8.576) < 1e-12);
  assert(!correctUwbRangeValue(0.0, 0.0, corrected_range_m, range_reject_reason));
  assert(range_reject_reason == UwbRejectReason::INVALID_RAW_RANGE);
  assert(!correctUwbRangeValue(0.2, 0.3, corrected_range_m, range_reject_reason));
  assert(range_reject_reason == UwbRejectReason::INVALID_CORRECTED_RANGE);
  assert(!correctUwbRangeValue(std::numeric_limits<double>::infinity(), 0.0,
                               corrected_range_m, range_reject_reason));
  assert(range_reject_reason == UwbRejectReason::INVALID_RAW_RANGE);

  UwbRangeMeasurement debug_measurement;
  debug_measurement.anchor_id = 1;
  debug_measurement.raw_range_m = 8.476;
  debug_measurement.stamp = 10.0;
  debug_measurement.source_format = "uwbdbg";
  UwbRangeMeasurement distance_measurement = debug_measurement;
  distance_measurement.stamp = 10.012;
  distance_measurement.source_format = "distance";
  assert(isUwbReplayCrossFormatDuplicate(debug_measurement, distance_measurement, 0.05));
  distance_measurement.stamp = 10.2;
  assert(!isUwbReplayCrossFormatDuplicate(debug_measurement, distance_measurement, 0.05));

  UwbManager external_manager;
  external_manager.setInputMode("external_topic");
  uwb_serial_driver::UwbRangeArray external;
  external.header.stamp.fromSec(946684801.5);
  external.round_sequence = 12;
  external.timestamp_source = uwb_serial_driver::UwbRangeArray::HOST_RECEIVE_LOCAL;
  external.timestamp_uncertainty_ns = 1000000;
  uwb_serial_driver::UwbRange range;
  range.anchor_id = 3;
  range.raw_range_m = 8.5;
  range.range_bias_m = 0.1;
  range.corrected_range_m = 8.4;
  range.valid = true;
  range.source_format = "pairs";
  external.ranges.push_back(range);
  external_manager.ingestExternalRanges(external);
  assert(external_manager.pendingMeasurementCount() == 1);
  external.timestamp_uncertainty_ns = 0;
  external_manager.ingestExternalRanges(external);
  assert(external_manager.pendingMeasurementCount() == 1);

  external.protocol = "uwb3";
  external.mapping_state = "RELATIVE_VALID";
  external.timestamp_uncertainty_ns = std::numeric_limits<std::uint64_t>::max();
  external.anchor_epoch = 123;
  external.host_receive_monotonic_raw_ns = 987654321;
  external.ranges[0].source_format = "uwb3";
  external.ranges[0].device_session = 0x1234;
  external.ranges[0].device_segment = 5;
  external.ranges[0].sequence = 17;
  external.ranges[0].measure_us = 100;
  external.ranges[0].report_us = 200;
  external.ranges[0].distance_m = 1.234;
  const auto attempts = uwb3_contract::independentAttempts(external);
  assert(attempts.size() == 1);
  auto serialize = [](const uwb_serial_driver::UwbRangeArray &msg) {
    std::vector<std::uint8_t> bytes(ros::serialization::serializationLength(msg));
    ros::serialization::OStream stream(bytes.data(), bytes.size());
    ros::serialization::serialize(stream, msg);
    return bytes;
  };
  assert(serialize(external) == serialize(attempts.front()));
  external.ranges[0].duplicate=true;
  external_manager.ingestExternalRanges(external);
  assert(external_manager.diagnosticsJson().find("OBSERVED_UWB3_DUPLICATE")!=std::string::npos);
  assert(external_manager.pendingMeasurementCount() == 1); // UWB3 bypasses LIVO queue.

  external.mapping_state="FUSION_VALID"; external.mapping_source="TIM5_RELATIVE";
  external.absolute_offset_known=true; external.timestamp_uncertainty_ns=1000000;
  external.timestamp_source=external.TIM5_RELATIVE_LIVOX;
  external.host_measure_monotonic_ns=1000000;
  auto &legal=external.ranges[0]; legal.anchor_id=1; legal.protocol_version=1;
  legal.duplicate=false; legal.crc_valid=legal.device_valid=legal.valid=true;
  legal.time_valid=legal.time_consistent=true; legal.status="OK";
  legal.start_us=100; legal.end_us=104; legal.measure_us=102;
  assert(uwb3_contract::rejection(external,legal).empty());
  const auto before=serialize(external);
  external_manager.ingestExternalRanges(external);
  assert(serialize(external)==before);
  assert(external_manager.diagnosticsJson().find("\"OUTPUT_DISABLED\":2")!=std::string::npos);
  assert(external_manager.pendingMeasurementCount()==1);

  std::cout << "uwb_manager_self_test: PASS (range validation, replay deduplication and external timestamp ingress)\n";
}
