"""Shared byte/chunk processing for the ROS driver and offline clock tests."""
from dataclasses import dataclass
from itertools import groupby
import time

from sensor_time_bridge.imu_anchor import LivoxImuTimeMapper
from .parser import UwbParser
from .tim5_mapping import ClockMapping, Tim5ClockMapper, UINT64_MAX
from .uwb3 import Uwb3Framer, Uwb3Info, Uwb3Record


class _ChunkAnchorReader:
    """Use exactly the same real seqlock snapshot for all lines in a read."""
    epoch_change_count = 0
    result = None

    def read(self):
        return self.result


@dataclass
class RealtimeResult:
    event: object
    receive: object
    line_end_offset: int
    device_segment: int
    clock: object
    anchor: object
    livox: object = None
    state: str = "INVALID"
    reason: str = ""
    rejection: str = ""


class Uwb3Stream:
    def __init__(self, anchor_reader, parser=None, clock=None, segment_base=None):
        self.parser = parser or UwbParser(parser_mode="uwb3")
        self.framer = Uwb3Framer()
        self.clock = clock or Tim5ClockMapper()
        self.reader = anchor_reader
        self.cached_reader = _ChunkAnchorReader()
        self.anchor_mapper = LivoxImuTimeMapper(self.cached_reader)
        self.segment_base = time.monotonic_ns() if segment_base is None else segment_base
        self.segment = None
        self.identity = None
        self.fatal_reason = ""

    def reset_connection(self):
        self.parser.reset_connection()
        self.framer.reset_connection()
        self.clock.reset()
        self.identity = None
        self.segment = None
        self.fatal_reason = ""
        self.anchor_mapper = LivoxImuTimeMapper(self.cached_reader)

    def process_chunk(self, chunk, receive):
        # Reading the anchor is after the read snapshot and before parsing.
        anchor_read = self.reader.read()
        self.cached_reader.result = anchor_read
        self.cached_reader.epoch_change_count = self.reader.epoch_change_count
        events = [(self.parser.parse(frame), offset)
                  for frame, offset in self.framer.feed_with_offsets(chunk)]
        results = []
        for segment, grouped in groupby(events, key=lambda item: item[0].segment_id):
            group = list(grouped)
            if segment != self.segment:
                self.segment = segment
                self.clock.reset()
                self.identity = None
                self.anchor_mapper = LivoxImuTimeMapper(self.cached_reader)
            for event, _ in group:
                if isinstance(event.record, Uwb3Info):
                    info = event.record
                    if (event.version_supported and info.role == "TAG" and info.node_id == 0
                            and info.baudrate == 115200 and info.time_base.startswith("TIM5")):
                        self.identity = info
                    else:
                        self.fatal_reason = "device_identity_or_timebase_mismatch"
                        self.identity = None
            candidates = [event.record for event, _ in group if self._eligible(event)]
            if candidates:
                # A chunk supplies ONE receive timestamp, not one per line.
                self.clock.observe(candidates[-1].report_us, receive)
            for event, offset in group:
                result = RealtimeResult(event, receive, offset, self.segment_base + segment,
                                        ClockMapping(), anchor_read.snapshot)
                record = event.record
                if not isinstance(record, Uwb3Record):
                    result.reason = self.fatal_reason or ";".join(event.diagnostics)
                    result.rejection = result.reason
                    results.append(result)
                    continue
                if not self._eligible(event):
                    result.reason = (self.fatal_reason or "identity_not_confirmed"
                                     if self.identity is None else
                                     "session_or_sequence_invalid")
                elif not record.time_valid or not event.time_consistent:
                    result.reason = "invalid_device_measure_time"
                elif receive.span_ns > 5_000_000:
                    result.reason = "receive_snapshot_too_wide"
                else:
                    result.clock = self.clock.map_measure(record.measure_us, record.report_us, receive)
                    result.state, result.reason = result.clock.state, result.clock.reason
                    if result.state == "RELATIVE_VALID":
                        anchor = anchor_read.snapshot
                        if not anchor_read.success:
                            result.state, result.reason = "INVALID", "anchor_" + anchor_read.failure_reason
                        elif (not anchor.update_monotonic_ns
                              or abs(receive.monotonic_ns - anchor.update_monotonic_ns) > 100_000_000):
                            result.state, result.reason = "INVALID", "stale_anchor_at_receive"
                        elif anchor.uncertainty_ns == 0 or anchor.uncertainty_ns == UINT64_MAX:
                            result.state, result.reason = "INVALID", "anchor_uncertainty_unknown"
                        else:
                            result.livox = self.anchor_mapper.map_time(result.clock.measure_monotonic_ns)
                            if not result.livox.success:
                                result.state, result.reason = "INVALID", "anchor_" + result.livox.failure_reason
                if event.duplicate:
                    result.rejection = "DUPLICATE_EVENT"
                elif not event.range_valid:
                    result.rejection = "INVALID_RANGE:" + ";".join(event.diagnostics)
                elif result.state != "RELATIVE_VALID":
                    result.rejection = "TIME_MAPPING_INVALID:" + result.reason
                else:
                    # This implementation intentionally has no FUSION_VALID transition.
                    result.rejection = "ABSOLUTE_OFFSET_UNCALIBRATED"
                results.append(result)
        return results

    def _eligible(self, event):
        r = event.record
        return (isinstance(r, Uwb3Record) and self.identity is not None
                and not self.fatal_reason and event.version_supported
                and r.tag_id == 0 and r.anchor_id in (1, 2)
                and r.session == self.identity.session and r.report_us > 0
                and not event.duplicate
                and event.sequence_state not in ("out_of_order", "sequence_conflict"))
