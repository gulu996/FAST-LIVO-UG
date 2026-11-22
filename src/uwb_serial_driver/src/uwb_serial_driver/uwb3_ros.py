"""UWB3 -> existing ROS message family; no ROS master needed for conversion."""
from sensor_time_msgs.msg import RawSerialFrame
from uwb_serial_driver.msg import UwbRange, UwbRangeArray
from .tim5_mapping import UINT64_MAX


def set_stamp(stamp, ns):
    stamp.secs, stamp.nsecs = divmod(max(0, ns), 1_000_000_000)


def chunk_message(chunk, receive, device):
    msg = RawSerialFrame()
    msg.protocol, msg.device = "UWB3_CHUNK", device
    msg.chunk_id = msg.source_sequence = receive.chunk_id
    msg.host_receive_monotonic_ns = receive.monotonic_ns
    msg.host_receive_monotonic_raw_ns = receive.raw_ns
    msg.receive_snapshot_span_ns = receive.span_ns
    set_stamp(msg.host_receive_stamp, receive.ros_ns)
    msg.data = chunk
    msg.line_end_offsets = [i for i, value in enumerate(chunk) if value == 10]
    # header stamp intentionally zero: a receive snapshot is not a measurement.
    msg.time_uncertainty_ns = UINT64_MAX
    return msg


def range_message(result):
    e, r, rx, clock = result.event, result.event.record, result.receive, result.clock
    msg = UwbRangeArray()
    msg.protocol = "uwb3"
    msg.header.frame_id = "livox_imu_relative_uncalibrated"
    if result.livox is not None and result.livox.success:
        set_stamp(msg.header.stamp, result.livox.mapped_stamp_ns)
        msg.session_id = result.livox.mapping_session_id
        msg.timestamp_source = msg.TIM5_RELATIVE_LIVOX
    msg.round_sequence, msg.tag_id = r.sequence, r.tag_id
    msg.mapping_state, msg.mapping_reject_reason = result.state, result.reason
    msg.mapping_source = "tim5_report_raw_lower_envelope+paired_monotonic+livox_imu_anchor"
    msg.absolute_offset_known = False
    msg.timestamp_uncertainty_ns = UINT64_MAX
    msg.relative_uncertainty_ns = clock.relative_uncertainty_ns
    msg.chunk_id, msg.line_end_offset = rx.chunk_id, result.line_end_offset
    msg.receive_snapshot_span_ns = rx.span_ns
    set_stamp(msg.host_receive_stamp, rx.ros_ns)
    msg.host_receive_monotonic_raw_ns, msg.host_receive_monotonic_ns = rx.raw_ns, rx.monotonic_ns
    msg.host_measure_monotonic_raw_ns = clock.measure_raw_ns
    msg.host_measure_monotonic_ns = clock.measure_monotonic_ns
    if result.anchor is not None:
        a = result.anchor
        msg.anchor_imu_stamp_ns, msg.anchor_host_monotonic_ns = a.imu_stamp_ns, a.host_monotonic_ns
        msg.anchor_update_monotonic_ns = a.update_monotonic_ns
        msg.anchor_epoch, msg.anchor_sequence = a.writer_epoch, a.write_sequence
        msg.anchor_uncertainty_ns = a.uncertainty_ns
        if msg.relative_uncertainty_ns:
            msg.relative_uncertainty_ns = min(UINT64_MAX, msg.relative_uncertainty_ns + a.uncertainty_ns)
    msg.clock_slope, msg.clock_drift_ppm = clock.slope, clock.drift_ppm
    msg.report_residual_ns, msg.apparent_age_ns = clock.residual_ns, clock.apparent_age_ns
    value = UwbRange()
    value.source_format = "uwb3"
    value.anchor_id, value.protocol_version = r.anchor_id, r.version
    value.device_segment, value.device_session, value.sequence = result.device_segment, r.session, r.sequence
    value.crc_valid, value.device_valid, value.valid = e.crc_valid, r.valid, e.range_valid
    value.time_consistent = e.time_consistent
    for name in ("status", "time_valid", "start_us", "end_us", "measure_us", "report_us",
                 "time_bracket_us", "raw_distance_m", "distance_m", "rx_power_dbm",
                 "fp_power_dbm", "quality_valid", "output_drops"):
        setattr(value, name, getattr(r, name))
    value.raw_range_m, value.corrected_range_m = r.raw_distance_m, r.distance_m
    value.range_bias_m = 0.0
    value.duplicate, value.sequence_state = e.duplicate, e.sequence_state
    value.sequence_delta = -1 if e.sequence_delta is None else e.sequence_delta
    value.reject_reason = value.ACCEPTED if e.range_valid else value.INVALID_STATUS
    value.rejection_reason, value.diagnostics = result.rejection, list(e.diagnostics)
    msg.ranges = [value]
    return msg
