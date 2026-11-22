"""Append-only audit records; raw bytes are never decoded for storage."""
import json
import math
from collections import Counter, defaultdict
from dataclasses import asdict
from pathlib import Path

from .tim5_mapping import percentile
from .uwb3 import Uwb3Record, Uwb3Info


def json_safe(value):
    if isinstance(value, bytes):
        return value.hex()
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


class Uwb3Journal:
    def __init__(self, directory):
        self.directory = Path(directory).expanduser()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.raw = (self.directory / "raw.bin").open("xb")
        self.chunks = (self.directory / "chunks.jsonl").open("x", buffering=1)
        self.events = (self.directory / "events.jsonl").open("x", buffering=1)
        self.counts, self.rejections, self.states = Counter(), Counter(), Counter()
        self.anchors = defaultdict(Counter)
        self.residuals, self.drifts, self.ages = [], [], []
        self.first_receive = self.last_receive = None
        self.last_state = None
        self.transitions = []
        self.startups = []
        self.last_output_drops = {}
        self.first_output_drops = {}
        self.offset = 0
        self.closed = False

    @staticmethod
    def write(stream, value):
        stream.write(json.dumps(json_safe(value), allow_nan=False, separators=(",", ":")) + "\n")

    def record_chunk(self, data, receive):
        self.raw.write(data)
        self.raw.flush()
        self.write(self.chunks, dict(asdict(receive), offset=self.offset, length=len(data),
                                     line_end_offsets=[i for i, b in enumerate(data) if b == 10]))
        self.offset += len(data)
        self.counts["chunks"] += 1
        if self.first_receive is None:
            self.first_receive = receive.monotonic_ns
        self.last_receive = receive.monotonic_ns

    def record_event(self, result):
        self.write(self.events, asdict(result))
        event = result.event
        if isinstance(event.record, Uwb3Info):
            self.startups.append(dict(asdict(event.record), device_segment=result.device_segment))
        self.counts["records"] += 1
        self.counts["crc_valid"] += event.crc_valid
        self.counts["parse_errors"] += event.kind == "error"
        self.counts["duplicates"] += event.duplicate
        self.counts["sequence_gap_attempts"] += max(0, (event.sequence_delta or 0) - 1) if event.sequence_state in ("gap", "wrap_gap") else 0
        if not isinstance(event.record, Uwb3Record):
            return
        r = event.record
        self.counts["attempts_received"] += 1
        self.counts["valid_ranges_received"] += event.range_valid
        anchor = self.anchors[r.anchor_id]
        anchor["received"] += 1
        anchor["duplicates"] += event.duplicate
        if not event.duplicate:
            anchor["unique_received"] += 1
            anchor["valid_unique_received"] += event.range_valid
        anchor["status:" + r.status] += 1
        key = (result.device_segment, r.session)
        if not event.duplicate and event.sequence_state not in ("out_of_order", "sequence_conflict"):
            previous = self.last_output_drops.get(key)
            if previous is None:
                self.first_output_drops[key] = r.output_drops
            else:
                delta = (r.output_drops - previous) & ((1 << 32) - 1)
                if delta < (1 << 31):
                    self.counts["output_drops_increment_during_capture"] += delta
                else:
                    self.counts["output_drops_counter_regressions"] += 1
            self.last_output_drops[key] = r.output_drops
        self.rejections[result.rejection] += 1
        self.states[result.state] += 1
        if result.state != self.last_state:
            self.transitions.append(dict(chunk_id=result.receive.chunk_id, state=result.state, reason=result.reason))
            self.last_state = result.state
        if result.clock.state == "RELATIVE_VALID":
            self.residuals.append(result.clock.residual_ns)
            self.drifts.append(result.clock.drift_ppm)
            self.ages.append(result.clock.apparent_age_ns)

    def close(self, reason="", framer=None):
        if self.closed:
            return
        self.closed = True
        for stream in (self.raw, self.chunks, self.events):
            stream.close()
        duration = 0 if self.first_receive is None else (self.last_receive - self.first_receive) / 1e9
        anchors = {}
        for key, counters in self.anchors.items():
            anchors[key] = dict(counters, received_success_fraction=(
                counters["valid_unique_received"] / counters["unique_received"]
                if counters["unique_received"] else None),
                received_hz=counters["unique_received"] / duration if duration else 0)
        def stats(values):
            return {name: percentile(values, q) if values else None
                    for name, q in (("median", .5), ("p95", .95), ("p99", .99))}
        summary = dict(counts=dict(self.counts), duration_s=duration,
                       startups=self.startups,
                       output_drops_first=self.first_output_drops,
                       output_drops_last=self.last_output_drops,
                       framing=({"overlong": framer.overlong_count,
                                 "incomplete": framer.incomplete_count,
                                 "bad_terminator": framer.invalid_terminator_count,
                                 "pending_bytes": framer.pending_bytes} if framer else {}),
                       anchors=anchors, mapping_states=dict(self.states), transitions=self.transitions,
                       rejection_reasons=dict(self.rejections), residual_ns=stats(self.residuals),
                       drift_ppm=stats(self.drifts), apparent_age_ns=stats(self.ages),
                       absolute_time_validated=False, uwb_factor_backend_en=False,
                       success_fraction_scope="unique received attempts; not true wireless success rate",
                       stop_reason=reason)
        with (self.directory / "summary.json").open("x") as stream:
            self.write(stream, summary)
