"""Causal, one-way TIM5 clock fit. Never certifies absolute synchronization.

Receive = rate * TIM5 + (clock offset + fixed path delay) + variable delay.
The lower envelope is an *apparent* offset; fixed delay is unidentifiable.
Fit uses integer differences before floating point, not uint64 timestamps.
RAW->MONOTONIC conversion uses the paired snapshot from the completing chunk.
"""
import math
import statistics
import time
from collections import deque
from dataclasses import dataclass


UINT64_MAX = (1 << 64) - 1


@dataclass(frozen=True)
class ReceiveSnapshot:
    chunk_id: int
    raw_ns: int
    monotonic_ns: int
    ros_ns: int
    span_ns: int


def capture_receive(chunk_id, ros_now_ns):
    """Call immediately after read(), before decoding, logging or publishing."""
    raw_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    mono = time.monotonic_ns()
    ros_ns = ros_now_ns()
    raw_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    return ReceiveSnapshot(chunk_id, raw_before + (raw_after - raw_before) // 2,
                           mono, ros_ns, raw_after - raw_before)


def percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return 0.0
    index = (len(ordered) - 1) * fraction
    lower = int(index)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)


@dataclass(frozen=True)
class ClockMapping:
    state: str = "ACQUIRING"
    reason: str = "clock_acquiring"
    measure_raw_ns: int = 0
    measure_monotonic_ns: int = 0
    slope: float = 1.0
    drift_ppm: float = 0.0
    residual_ns: int = 0
    apparent_age_ns: int = 0
    relative_uncertainty_ns: int = 0


class Tim5ClockMapper:
    def __init__(self, min_samples=40, min_span_s=10.0, window=600,
                 max_drift_ppm=1000.0, max_jitter_ns=20_000_000,
                 max_extrapolation_ns=1_000_000_000):
        if min_samples < 3 or window < min_samples or min_span_s <= 0:
            raise ValueError("invalid clock acquisition window")
        self.min_samples, self.min_span_ns = min_samples, int(min_span_s * 1e9)
        self.max_drift_ppm = max_drift_ppm
        self.max_jitter_ns = max_jitter_ns
        self.max_extrapolation_ns = max_extrapolation_ns
        self.samples = deque(maxlen=window)
        self.reset()

    def reset(self):
        self.samples.clear()
        self.state, self.reason = "ACQUIRING", "clock_acquiring"
        self.origin_device_ns = self.origin_raw_ns = 0
        self.slope, self.intercept_ns = 1.0, 0.0
        self.jitter_ns = 0
        self.last_chunk = self.last_report_ns = self.last_raw_ns = None
        self.last_mapped_ns = 0

    def observe(self, report_us, receive):
        # Exactly one observation per read chunk (caller selects latest report).
        if receive.chunk_id == self.last_chunk:
            return
        device_ns = report_us * 1000
        if self.last_report_ns is not None and (
                device_ns <= self.last_report_ns or receive.raw_ns <= self.last_raw_ns):
            self.state, self.reason = "INVALID", "nonmonotonic_clock_observation"
            return
        # Latch a reset/time-base violation until an explicit stream/INFO boundary.
        if self.state == "INVALID" and self.reason == "nonmonotonic_clock_observation":
            return
        self.last_chunk, self.last_report_ns = receive.chunk_id, device_ns
        self.last_raw_ns = receive.raw_ns
        self.samples.append((device_ns, receive.raw_ns))
        if (len(self.samples) < self.min_samples or
                device_ns - self.samples[0][0] < self.min_span_ns):
            self.state, self.reason = "ACQUIRING", "clock_acquiring"
            return
        self.origin_device_ns, self.origin_raw_ns = self.samples[0]
        pairs = [(d - self.origin_device_ns, h - self.origin_raw_ns) for d, h in self.samples]

        def fit(points):
            xmean = sum(x for x, _ in points) / len(points)
            ymean = sum(y for _, y in points) / len(points)
            den = sum((x - xmean) ** 2 for x, _ in points)
            return sum((x - xmean) * (y - ymean) for x, y in points) / den

        slope = fit(pairs)
        residuals = [y - slope * x for x, y in pairs]
        median = statistics.median(residuals)
        mad = statistics.median(abs(r - median) for r in residuals)
        good = [p for p, r in zip(pairs, residuals)
                if abs(r - median) <= max(1_000_000, 4.5 * mad)]
        if len(good) >= self.min_samples:
            slope = fit(good)
        residuals = [y - slope * x for x, y in pairs]
        self.slope = slope
        self.intercept_ns = percentile(residuals, 0.05)
        self.jitter_ns = int(math.ceil(percentile(residuals, 0.99) - percentile(residuals, 0.01)))
        if not math.isfinite(slope) or abs((slope - 1) * 1e6) > self.max_drift_ppm:
            self.state, self.reason = "INVALID", "clock_rate_out_of_bounds"
        elif self.jitter_ns > self.max_jitter_ns:
            self.state, self.reason = "INVALID", "receive_jitter_excessive"
        else:
            self.state, self.reason = "RELATIVE_VALID", ""

    def raw_time(self, device_us):
        return self.origin_raw_ns + round(self.slope * (device_us * 1000 - self.origin_device_ns)
                                         + self.intercept_ns)

    def map_measure(self, measure_us, report_us, receive):
        if self.state != "RELATIVE_VALID":
            return ClockMapping(state=self.state, reason=self.reason, slope=self.slope,
                                drift_ppm=(self.slope - 1) * 1e6)
        if report_us < measure_us or receive.raw_ns - self.last_raw_ns > self.max_extrapolation_ns:
            return ClockMapping(state="INVALID", reason="report_before_measure_or_stale_fit")
        measure_raw = self.raw_time(measure_us)
        # Paired clock difference, never feed RAW to the existing anchor mapper.
        measure_mono = receive.monotonic_ns + (measure_raw - receive.raw_ns)
        age = receive.monotonic_ns - measure_mono
        if measure_mono <= self.last_mapped_ns or measure_mono <= 0:
            return ClockMapping(state="INVALID", reason="nonmonotonic_measure_time")
        if age < -self.max_jitter_ns or age > self.max_extrapolation_ns:
            return ClockMapping(state="INVALID", reason="stale_or_future_measurement")
        self.last_mapped_ns = measure_mono
        # Known relative scatter only; unknown fixed delay is NOT included here.
        # RAW->MONO rate difference over the receive/measure interval is bounded
        # conservatively at 1000 ppm; no claim of a calibrated absolute bound.
        relative = max(1_000_000, self.jitter_ns + receive.span_ns + abs(age) // 1000)
        return ClockMapping("RELATIVE_VALID", "", measure_raw, measure_mono,
                            self.slope, (self.slope - 1) * 1e6,
                            receive.raw_ns - self.raw_time(report_us), age, relative)
