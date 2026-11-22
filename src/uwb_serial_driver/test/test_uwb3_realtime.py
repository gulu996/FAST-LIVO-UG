#!/usr/bin/env python3
"""Synthetic clock/ROS serialization tests, NOT hardware acceptance."""
import ast
import io
import math
from pathlib import Path
import tempfile
import unittest
import sys
from unittest.mock import patch

# catkin invokes each file in isolation with nosetests -P.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sensor_time_bridge.imu_anchor import (
    AnchorReadResult, ImuAnchorSnapshot, IMU_TIME_ANCHOR_MAGIC,
    IMU_TIME_ANCHOR_VERSION, IMU_ANCHOR_CLOCK_GPS,
)
from uwb_serial_driver.tim5_mapping import (
    ReceiveSnapshot, Tim5ClockMapper, capture_receive, UINT64_MAX,
)
from uwb_serial_driver.uwb3_realtime import Uwb3Stream
from uwb_serial_driver.uwb3_ros import range_message, chunk_message
from uwb_serial_driver.uwb3_journal import Uwb3Journal
from uwb_serial_driver.msg import UwbRangeArray
from test_uwb3 import packet


class Reader:
    epoch_change_count = 0
    result = AnchorReadResult(False, failure_reason="missing")

    def read(self):
        return self.result

    def update(self, mono, epoch=7):
        self.result = AnchorReadResult(True, ImuAnchorSnapshot(
            IMU_TIME_ANCHOR_MAGIC, IMU_TIME_ANCHOR_VERSION, epoch, 2,
            1_600_000_000_000_000_000 + mono, mono, mono,
            IMU_ANCHOR_CLOCK_GPS, True, 10_000_000))


def rx(index, device_us=None, slope=1.00004, delay=2_000_000):
    device_us = 1_000_000 + index * 100_000 if device_us is None else device_us
    raw = 5_000_000_000_000 + round((device_us - 1_000_000) * 1000 * slope) + delay
    return ReceiveSnapshot(index, raw, raw + 37_000_000_000,
                           1_700_000_000_000_000_000 + raw, 1000)


def attempt(index, **kwargs):
    report = 1_000_000 + index * 100_000
    values = dict(sequence=index, anchor_id=1 + index % 2, report_us=report,
                  start_us=report - 5050, end_us=report - 4949, measure_us=report - 5000)
    values.update(kwargs)
    return packet(**values)


class ClockFitTest(unittest.TestCase):
    def test_synthetic_600_seconds_drift_and_jitter(self):
        mapper = Tim5ClockMapper()
        residuals = []
        for index in range(6001):
            report = 1_000_000 + index * 100_000
            receive = rx(index, delay=2_000_000 + (index % 7) * 30_000)
            mapper.observe(report, receive)
            mapped = mapper.map_measure(report - 5000, report, receive)
            self.assertNotEqual("FUSION_VALID", mapped.state)
            if mapped.state == "RELATIVE_VALID":
                residuals.append(abs(mapped.residual_ns))
        self.assertEqual("RELATIVE_VALID", mapped.state)
        self.assertLess(abs(mapped.drift_ppm - 40), 1.0)
        self.assertLess(max(residuals), 250_000)

    def test_acquisition_not_receive_time_fallback(self):
        mapper = Tim5ClockMapper()
        mapper.observe(1_100_000, rx(1))
        result = mapper.map_measure(1_095_000, 1_100_000, rx(1))
        self.assertEqual("ACQUIRING", result.state)
        self.assertEqual(0, result.measure_monotonic_ns)

    def test_known_drift_and_distinct_clock_domains(self):
        mapper = Tim5ClockMapper()
        for i in range(120):
            mapper.observe(1_000_000 + i * 100_000, rx(i))
        result = mapper.map_measure(12_895_000, 12_900_000, rx(119))
        self.assertEqual("RELATIVE_VALID", result.state)
        self.assertAlmostEqual(40, result.drift_ppm, places=5)
        self.assertEqual(37_000_000_000, result.measure_monotonic_ns - result.measure_raw_ns)
        self.assertEqual(5_000_200, result.apparent_age_ns)
        self.assertGreaterEqual(result.relative_uncertainty_ns, 1_000_000)

    def test_unknown_fixed_delay_cannot_be_identified(self):
        results = []
        for delay in (2_000_000, 52_000_000):
            mapper = Tim5ClockMapper()
            for i in range(120):
                mapper.observe(1_000_000 + i * 100_000, rx(i, delay=delay))
            results.append(mapper.map_measure(12_895_000, 12_900_000, rx(119, delay=delay)))
        self.assertEqual(50_000_000, results[1].measure_raw_ns - results[0].measure_raw_ns)
        self.assertEqual(results[0].drift_ppm, results[1].drift_ppm)
        self.assertTrue(all(r.state != "FUSION_VALID" for r in results))

    def test_uint64_device_epoch_integer_differences(self):
        mapper = Tim5ClockMapper()
        origin = (1 << 64) - 100_000_000
        for i in range(120):
            mapper.observe(origin + i * 100_000, rx(i))
        r = mapper.map_measure(origin + 119 * 100_000 - 5000,
                               origin + 119 * 100_000, rx(119))
        self.assertEqual("RELATIVE_VALID", r.state)
        self.assertAlmostEqual(40, r.drift_ppm, places=5)

    def test_one_observation_per_chunk(self):
        mapper = Tim5ClockMapper()
        mapper.observe(1_000_000, rx(1))
        mapper.observe(1_100_000, rx(1))
        self.assertEqual(1, len(mapper.samples))

    def test_regression_latches_invalid_until_explicit_boundary(self):
        mapper = Tim5ClockMapper()
        mapper.observe(1_100_000, rx(1))
        mapper.observe(1_000_000, rx(2))
        mapper.observe(1_300_000, rx(3))
        self.assertEqual("INVALID", mapper.state)
        mapper.reset()
        mapper.observe(1_300_000, rx(3))
        self.assertEqual("ACQUIRING", mapper.state)

    def test_bad_rate_and_jitter_are_rejected(self):
        mapper = Tim5ClockMapper()
        for i in range(120):
            mapper.observe(1_000_000 + i * 100_000, rx(i, slope=1.01))
        self.assertEqual("INVALID", mapper.state)
        mapper.reset()
        for i in range(120):
            mapper.observe(1_000_000 + i * 100_000, rx(i, delay=(i % 2) * 40_000_000))
        self.assertEqual("INVALID", mapper.state)

    def test_causal_output_immutable_after_future_observations(self):
        mapper = Tim5ClockMapper()
        for i in range(120):
            mapper.observe(1_000_000 + i * 100_000, rx(i))
        result = mapper.map_measure(12_895_000, 12_900_000, rx(119))
        original = result.measure_raw_ns
        for i in range(120, 140):
            mapper.observe(1_000_000 + i * 100_000, rx(i, delay=9_000_000))
        self.assertEqual(original, result.measure_raw_ns)

    def test_snapshot_captures_raw_monotonic_and_ros_separately(self):
        with patch("uwb_serial_driver.tim5_mapping.time.clock_gettime_ns", side_effect=[100, 120]), \
             patch("uwb_serial_driver.tim5_mapping.time.monotonic_ns", return_value=999):
            result = capture_receive(7, lambda: 123456)
        self.assertEqual(ReceiveSnapshot(7, 110, 999, 123456, 20), result)

    def test_serial_snapshot_immediately_follows_read(self):
        source = Path(__file__).parents[1] / "scripts/uwb_serial_node.py"
        tree = ast.parse(source.read_text())
        function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_run_serial")
        blocks = [node for node in ast.walk(function) if isinstance(node, ast.Try)]
        read_block = next(node for node in blocks if node.body and isinstance(node.body[0], ast.Assign)
                          and isinstance(node.body[0].value, ast.Call)
                          and isinstance(node.body[0].value.func, ast.Attribute)
                          and node.body[0].value.func.attr == "read")
        self.assertEqual("capture_receive", read_block.body[1].value.func.id)


class RealtimeRosTest(unittest.TestCase):
    def setUp(self):
        self.reader = Reader()
        self.stream = Uwb3Stream(self.reader, segment_base=100,
                                 clock=Tim5ClockMapper(min_samples=3, min_span_s=.2))
        self.stream.process_chunk(packet(info=True), rx(0))

    def feed(self, i, data=None, update=True):
        receive = rx(i)
        if update:
            self.reader.update(receive.monotonic_ns)
        return self.stream.process_chunk(attempt(i) if data is None else data, receive)

    def ready(self):
        for i in range(1, 10):
            result = self.feed(i)[0]
        self.assertEqual("RELATIVE_VALID", result.state)
        return result

    def test_no_info_no_identity_no_range_time(self):
        stream = Uwb3Stream(self.reader)
        result = stream.process_chunk(attempt(1), rx(1))[0]
        self.assertEqual("identity_not_confirmed", result.reason)
        self.assertIsNone(result.livox)

    def test_anchor_roles_cause_fatal_identity_mismatch(self):
        for node in (1, 2):
            stream = Uwb3Stream(self.reader)
            stream.process_chunk(packet(info=True, role="ANCHOR", node_id=node), rx(0))
            self.assertTrue(stream.fatal_reason)
            self.assertIsNone(stream.identity)

    def test_complete_fields_serialization_and_relative_uncertainty(self):
        result = self.ready()
        msg = range_message(result)
        self.assertEqual("RELATIVE_VALID", msg.mapping_state)
        self.assertEqual(UINT64_MAX, msg.timestamp_uncertainty_ns)
        self.assertGreaterEqual(msg.relative_uncertainty_ns, 11_000_000)
        self.assertFalse(msg.absolute_offset_known)
        self.assertEqual(result.clock.measure_monotonic_ns, msg.host_measure_monotonic_ns)
        self.assertEqual(1_600_000_000_000_000_000 + msg.host_measure_monotonic_ns,
                         msg.header.stamp.to_nsec())
        self.assertEqual(7, msg.anchor_epoch)
        self.assertEqual(101, msg.ranges[0].device_segment)
        self.assertEqual("ABSOLUTE_OFFSET_UNCALIBRATED", msg.ranges[0].rejection_reason)
        buffer = io.BytesIO()
        msg.serialize(buffer)
        restored = UwbRangeArray().deserialize(buffer.getvalue())
        self.assertEqual(msg, restored)

    def test_failure_nan_and_quality_independence(self):
        self.ready()
        failed = range_message(self.feed(10, attempt(10, valid=0, distance_m="nan", status="RX_ERROR"))[0])
        self.assertFalse(failed.ranges[0].valid)
        self.assertTrue(math.isnan(failed.ranges[0].distance_m))
        result = self.feed(11, attempt(11, quality_valid=0, rx_power_dbm="nan", fp_power_dbm="nan"))[0]
        self.assertTrue(result.event.range_valid)
        self.assertEqual("RELATIVE_VALID", result.state)
        self.assertTrue(math.isnan(range_message(result).ranges[0].rx_power_dbm))

    def test_raw_chunk_exact_bytes_and_offsets(self):
        chunk = b"partial\r\n" + attempt(1) + b"$UWB3,unfinished"
        msg = chunk_message(chunk, rx(1), "/dev/example")
        self.assertEqual(chunk, msg.data)
        self.assertEqual([i for i, b in enumerate(chunk) if b == 10], msg.line_end_offsets)
        self.assertEqual(0, msg.header.stamp.to_nsec())
        self.assertEqual(rx(1).ros_ns, msg.host_receive_stamp.to_nsec())

    def test_multiple_lines_same_chunk_share_snapshot(self):
        self.ready()
        before = len(self.stream.clock.samples)
        raw = attempt(10) + attempt(11)
        result = self.feed(11, raw)
        self.assertEqual([len(attempt(10)) - 1, len(raw) - 1], [r.line_end_offset for r in result])
        self.assertEqual(result[0].receive, result[1].receive)
        self.assertEqual(before + 1, len(self.stream.clock.samples))
        self.assertLess(result[0].clock.measure_monotonic_ns, result[1].clock.measure_monotonic_ns)

    def test_split_packet_uses_completing_chunk_snapshot(self):
        raw = attempt(1)
        self.assertEqual([], self.feed(1, raw[:-1]))
        result = self.feed(2, raw[-1:])[0]
        self.assertEqual(2, result.receive.chunk_id)
        self.assertEqual(0, result.line_end_offset)

    def test_same_session_new_info_resets_clock(self):
        first = self.ready()
        self.feed(10, packet(info=True))
        second = self.feed(11)[0]
        self.assertEqual(first.device_segment + 1, second.device_segment)
        self.assertEqual("ACQUIRING", second.state)

    def test_session_mismatch_cannot_enter_clock_fit(self):
        self.ready()
        before = len(self.stream.clock.samples)
        result = self.feed(10, attempt(10, session="000000AC"))[0]
        self.assertEqual("INVALID", result.state)
        self.assertEqual(before, len(self.stream.clock.samples))

    def test_duplicate_does_not_poison_next_mapping(self):
        self.ready()
        result = self.feed(10, attempt(9))[0]
        self.assertEqual("DUPLICATE_EVENT", result.rejection)
        self.assertEqual("RELATIVE_VALID", self.feed(11)[0].state)

    def test_stale_anchor_and_missing_anchor_rejected(self):
        self.ready()
        result = self.feed(12, update=False)[0]
        self.assertEqual("INVALID", result.state)
        self.assertEqual("stale_anchor_at_receive", result.reason)
        self.reader.result = AnchorReadResult(False, failure_reason="missing")
        result = self.feed(13, update=False)[0]
        self.assertEqual("anchor_missing", result.reason)

    def test_epoch_change_invalidates_then_recovers(self):
        self.ready()
        self.reader.result = AnchorReadResult(False, self.reader.result.snapshot, "epoch_changed")
        self.assertEqual("anchor_epoch_changed", self.feed(10, update=False)[0].reason)
        self.reader.update(rx(11).monotonic_ns, epoch=8)
        result = self.feed(11, update=False)[0]
        self.assertEqual("RELATIVE_VALID", result.state)
        self.assertEqual(8, result.livox.writer_epoch)

    def test_unknown_anchor_uncertainty_is_not_replaced_with_one_ns(self):
        from dataclasses import replace
        self.ready()
        for index, uncertainty in ((10, 0), (11, UINT64_MAX)):
            self.reader.update(rx(index).monotonic_ns)
            self.reader.result = AnchorReadResult(True, replace(self.reader.result.snapshot,
                                                                uncertainty_ns=uncertainty))
            result = self.feed(index, update=False)[0]
            self.assertEqual("anchor_uncertainty_unknown", result.reason)
            self.assertEqual("INVALID", result.state)
            message = range_message(result)
            self.assertEqual(UINT64_MAX, message.timestamp_uncertainty_ns)
            message.serialize(io.BytesIO())

    def test_time_invalid_report_still_contributes_rate_sample(self):
        self.ready()
        before = len(self.stream.clock.samples)
        result = self.feed(10, attempt(10, time_valid=0, start_us=0, end_us=0,
                                      measure_us=0, time_bracket_us=0))[0]
        self.assertEqual(before + 1, len(self.stream.clock.samples))
        self.assertEqual("invalid_device_measure_time", result.reason)

    def test_journal_original_chunk_reconstruction(self):
        import json
        with tempfile.TemporaryDirectory() as directory:
            journal = Uwb3Journal(directory)
            raw = attempt(1)
            receive = rx(1)
            journal.record_chunk(raw, receive)
            journal.record_event(self.feed(1)[0])
            journal.close("synthetic_test")
            self.assertEqual(raw, (Path(directory) / "raw.bin").read_bytes())
            metadata = json.loads((Path(directory) / "chunks.jsonl").read_text())
            self.assertEqual(len(raw), metadata["length"])
            summary = json.loads((Path(directory) / "summary.json").read_text())
            self.assertFalse(summary["absolute_time_validated"])
            self.assertEqual(1, summary["counts"]["attempts_received"])

    def test_node_publishes_single_attempts_without_legacy_filter(self):
        import importlib.util
        from unittest.mock import Mock
        path = Path(__file__).parents[1] / "scripts/uwb_serial_node.py"
        spec = importlib.util.spec_from_file_location("uwb_node_under_test", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        node = module.UwbSerialNode.__new__(module.UwbSerialNode)
        node.uwb3_first_receive_ns = None
        node.port = "/dev/mock-only"
        node.raw_pub, node.range_pub = Mock(), Mock()
        node._publish_status = Mock()
        node.filter = Mock()
        node.filter.filter.side_effect = AssertionError("legacy filter used")
        node.uwb3_stream = self.stream
        node.raw_line_count = node.parse_error_count = node.parsed_round_count = 0
        node.range_reject_count = node.timestamp_mapping_drop_count = 0
        with tempfile.TemporaryDirectory() as directory:
            node.uwb3_journal = Uwb3Journal(directory)
            for index in range(1, 8):
                receive = rx(index)
                self.reader.update(receive.monotonic_ns)
                node._handle_uwb3_chunk(attempt(index), receive)
            node.uwb3_journal.close("synthetic_node_test")
        self.assertEqual(7, node.raw_pub.publish.call_count)
        self.assertEqual(7, node.range_pub.publish.call_count)
        for call in node.range_pub.publish.call_args_list:
            self.assertEqual(1, len(call.args[0].ranges))
            self.assertEqual(1.234, call.args[0].ranges[0].distance_m)
            self.assertFalse(call.args[0].absolute_offset_known)
        node.filter.filter.assert_not_called()


if __name__ == "__main__":
    unittest.main()
