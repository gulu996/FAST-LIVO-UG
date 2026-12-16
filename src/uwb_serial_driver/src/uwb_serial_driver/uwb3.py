"""Offline UWB3 v1 parsing. No serial I/O, ROS time mapping or calibration.

Use one parser per input stream. Segment 0 means no INFO was observed yet;
every well-formed INFO opens a new segment even if session is unchanged.
Duplicate flags refer only to this stream/segment, not cross-port deduplication.
"""
import binascii
import math
import re
from collections import OrderedDict
from dataclasses import dataclass
from typing import Optional, Tuple, Union


KNOWN_STATUSES = frozenset((
    "OK", "INIT_ERROR", "TX_ERROR", "RESP_TIMEOUT", "FINAL_TIMEOUT",
    "RESULT_TIMEOUT", "RX_ERROR", "FRAME_ERROR", "RANGE_ERROR", "TIME_ERROR",
))
_UINT32_MASK = (1 << 32) - 1
_FLOAT = re.compile(r"[-+]?(?:(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][-+]?[0-9]+)?|nan|inf)", re.I)


def crc16_ccitt_false(payload: bytes) -> int:
    """CRC of the unmodified bytes between '$' and '*', excluding both."""
    return binascii.crc_hqx(payload, 0xFFFF)


@dataclass(frozen=True)
class Uwb3Record:
    version: int
    session: int
    sequence: int
    tag_id: int
    anchor_id: int
    valid: bool
    status: str
    time_valid: bool
    start_us: int
    end_us: int
    measure_us: int
    report_us: int
    time_bracket_us: int
    raw_distance_m: float
    distance_m: float
    rx_power_dbm: float
    fp_power_dbm: float
    quality_valid: bool
    output_drops: int
    session_hex: str  # Original spelling, including any leading zeroes.


@dataclass(frozen=True)
class Uwb3Info:
    version: int
    session: int
    node_id: int
    role: str
    baudrate: int
    round_period_ms: int
    time_base: str
    rf_port: int
    pdoa_mode: int
    session_hex: str

    @property
    def identity_valid(self) -> bool:
        return ((self.role == "TAG" and self.node_id == 0)
                or (self.role == "ANCHOR" and self.node_id in (1, 2)))


@dataclass(frozen=True)
class Uwb3Event:
    kind: str
    raw: bytes
    segment_id: int
    record: Optional[Union[Uwb3Record, Uwb3Info]] = None
    crc_valid: bool = False
    structure_valid: bool = False
    version_supported: bool = False
    time_consistent: bool = False
    range_valid: bool = False
    diagnostics: Tuple[str, ...] = ()
    duplicate: bool = False
    sequence_state: str = "not_checked"
    sequence_delta: Optional[int] = None


def _uint(text: str, bits: int, name: str, base: int = 10) -> int:
    pattern = r"(?:0[xX])?[0-9A-Fa-f]{1,8}" if base == 16 else r"[0-9]+"
    if not re.fullmatch(pattern, text):
        raise ValueError("invalid_" + name)
    value = int(text, base)
    if value >= (1 << bits):
        raise ValueError("invalid_" + name)
    return value


def _integer(text: str, name: str) -> int:
    if not re.fullmatch(r"-?[0-9]+", text):
        raise ValueError("invalid_" + name)
    return int(text)


def _boolean(text: str, name: str) -> bool:
    if text not in ("0", "1"):
        raise ValueError("invalid_" + name)
    return text == "1"


def _float(text: str, name: str) -> float:
    if not _FLOAT.fullmatch(text):
        raise ValueError("invalid_" + name)
    return float(text)  # Preserve NaN/Inf for diagnostics, never coerce to zero.


def _text(text: str, name: str) -> str:
    if not text or any(ord(char) < 33 or ord(char) > 126 for char in text):
        raise ValueError("invalid_" + name)
    return text


class Uwb3Parser:
    """Strict byte parser with a bounded duplicate window (4096 by default).

    Sequence delta is uint32 modular arithmetic over TAG attempts, shared by
    both anchors and success/failure. Deltas >= 2**31 are marked out_of_order
    (ambiguous after very long gaps), never inferred to mean a restart.
    Records are returned even when duplicate; no distance-based filtering.
    """

    def __init__(self, duplicate_window: int = 4096):
        if duplicate_window <= 0:
            raise ValueError("duplicate_window must be positive")
        self.duplicate_window = duplicate_window
        self.segment_id = 0
        self.startup = None
        self._last = {}
        self._seen = OrderedDict()

    def reset_connection(self) -> None:
        """Explicit stream boundary, not a device restart inferred from sequence."""
        self.segment_id += 1
        self.startup = None
        self._last.clear()
        self._seen.clear()

    def _sequence(self, record):
        source = (record.session, record.tag_id)
        key = source + (record.sequence, record.anchor_id)
        if key in self._seen:
            self._seen.move_to_end(key)
            return True, "duplicate", None
        self._seen[key] = None
        if len(self._seen) > self.duplicate_window:
            self._seen.popitem(last=False)
        previous = self._last.get(source)
        delta = None if previous is None else (record.sequence - previous) & _UINT32_MASK
        if delta is None:
            state = "first"
        elif delta == 0:
            state = "sequence_conflict"  # Same TAG attempt, different anchor.
        elif delta >= (1 << 31):
            state = "out_of_order"
        elif record.sequence < previous:
            state = "wrap" if delta == 1 else "wrap_gap"
        else:
            state = "next" if delta == 1 else "gap"
        if delta is None or 0 < delta < (1 << 31):
            self._last[source] = record.sequence
        return False, state, delta

    def parse(self, raw: bytes) -> Uwb3Event:
        if not isinstance(raw, bytes):
            raise TypeError("uwb3 requires original bytes for CRC before ASCII decode")
        crc_valid = False

        def error(reason):
            return Uwb3Event("error", raw, self.segment_id,
                             crc_valid=crc_valid, diagnostics=(reason,))

        # Remove only the exact transport terminator, never whitespace/strip.
        frame = raw[:-2] if raw.endswith(b"\r\n") else raw
        if not frame.startswith(b"$") or frame.count(b"*") != 1:
            return error("invalid_envelope")
        payload, checksum = frame[1:].split(b"*")
        if not re.fullmatch(rb"[0-9A-Fa-f]{4}", checksum):
            return error("invalid_crc_text")
        if crc16_ccitt_false(payload) != int(checksum, 16):
            return error("crc_mismatch")
        crc_valid = True
        try:
            fields = payload.decode("ascii").split(",")
        except UnicodeDecodeError:
            return error("non_ascii")
        name = fields[0]
        if name not in ("UWB3", "UWB3INFO"):
            return error("wrong_protocol")
        if len(fields) != (20 if name == "UWB3" else 10):
            return error("field_count")
        f = fields
        try:
            version = _uint(f[1], 8, "version")
            session = _uint(f[2], 32, "session", 16)
            if name == "UWB3INFO":
                record = Uwb3Info(
                    version, session, _integer(f[3], "node_id"),
                    _text(f[4], "role"), _uint(f[5], 32, "baudrate"),
                    _uint(f[6], 32, "round_period_ms"), _text(f[7], "time_base"),
                    # Vendor symbolic forms retain the same uint8 validation.
                    _uint(f[8][2:] if f[8].startswith("RF") else f[8], 8, "rf_port"),
                    _uint(f[9][1:] if f[9].startswith("M") else f[9], 8, "pdoa_mode"), f[2],
                )
            else:
                record = Uwb3Record(
                    version, session, _uint(f[3], 32, "sequence"),
                    _integer(f[4], "tag_id"), _integer(f[5], "anchor_id"),
                    _boolean(f[6], "valid"), _text(f[7], "status"),
                    _boolean(f[8], "time_valid"),
                    _uint(f[9], 64, "start_us"), _uint(f[10], 64, "end_us"),
                    _uint(f[11], 64, "measure_us"), _uint(f[12], 64, "report_us"),
                    _uint(f[13], 32, "time_bracket_us"),
                    _float(f[14], "raw_distance_m"), _float(f[15], "distance_m"),
                    _float(f[16], "rx_power_dbm"), _float(f[17], "fp_power_dbm"),
                    _boolean(f[18], "quality_valid"), _uint(f[19], 32, "output_drops"), f[2],
                )
        except ValueError as exc:
            return error(str(exc))

        diagnostics = []
        supported = version == 1
        if not supported:
            diagnostics.append("unsupported_version")
        if isinstance(record, Uwb3Info):
            self.reset_connection()
            self.startup = record
            if not record.identity_valid:
                diagnostics.append("unexpected_identity")
            if record.baudrate != 115200:
                diagnostics.append("unexpected_baudrate")
            return Uwb3Event(
                "info", raw, self.segment_id, record, True, True, supported,
                diagnostics=tuple(diagnostics),
            )

        if record.time_valid:
            time_consistent = (record.end_us >= record.start_us
                               and record.measure_us == record.start_us
                               + (record.end_us - record.start_us) // 2)
        else:
            time_consistent = (record.start_us == record.end_us
                               == record.measure_us == record.time_bracket_us == 0)
        if not time_consistent:
            diagnostics.append("invalid_time_fields")
        identity_valid = record.tag_id == 0 and record.anchor_id in (1, 2)
        if not identity_valid:
            diagnostics.append("unexpected_identity")
        if record.status not in KNOWN_STATUSES:
            diagnostics.append("unknown_status")
        elif record.status != "OK":
            diagnostics.append("status_" + record.status)
        if not record.valid:
            diagnostics.append("range_flag_false")
        if not record.time_valid:
            diagnostics.append("time_flag_false")
        distance_valid = math.isfinite(record.distance_m) and record.distance_m > 0
        if not distance_valid:
            diagnostics.append("invalid_distance")
        if not record.quality_valid:
            diagnostics.append("quality_unavailable")
        elif not (math.isfinite(record.rx_power_dbm) and math.isfinite(record.fp_power_dbm)):
            diagnostics.append("nonfinite_quality")
        if self.startup is not None and self.startup.session != record.session:
            diagnostics.append("startup_session_mismatch")
        duplicate, sequence_state, delta = False, "not_checked", None
        if supported and identity_valid:
            duplicate, sequence_state, delta = self._sequence(record)
            if sequence_state not in ("first", "next", "wrap"):
                diagnostics.append(sequence_state)
        range_valid = (supported and identity_valid and record.valid
                       and record.time_valid and time_consistent
                       and record.status == "OK" and distance_valid)
        return Uwb3Event(
            "range", raw, self.segment_id, record, True, True, supported,
            time_consistent, range_valid, tuple(diagnostics), duplicate,
            sequence_state, delta,
        )


class Uwb3Framer:
    """Bounded, pure-memory CRLF framer; emitted bytes include CRLF.

    A new '$' resynchronizes a truncated/overlong frame. Bare LF is rejected.
    On disconnect call reset_connection() on both framer and parser.
    No chunk is decoded and CRC failures cannot affect the next frame.
    """

    def __init__(self, max_frame_bytes: int = 1024):
        if max_frame_bytes < 2:
            raise ValueError("max_frame_bytes must be at least 2")
        self.max_frame_bytes = max_frame_bytes
        self._buffer = bytearray()
        self.overlong_count = 0
        self.incomplete_count = 0
        self.invalid_terminator_count = 0

    @property
    def pending_bytes(self) -> int:
        return len(self._buffer)

    def reset_connection(self) -> None:
        if self._buffer:
            self.incomplete_count += 1
        self._buffer.clear()

    def feed(self, chunk: bytes):
        return [frame for frame, _ in self.feed_with_offsets(chunk)]

    def feed_with_offsets(self, chunk: bytes):
        """Return (frame, LF byte offset) in the completing read chunk.

        All frames completed in a chunk share its receive snapshot. This does
        not infer separate byte/line arrival times from serial baudrate.
        """
        if not isinstance(chunk, bytes):
            raise TypeError("framer requires bytes")
        frames = []
        for offset, byte in enumerate(chunk):
            if byte == ord("$"):
                self.reset_connection()
                self._buffer.append(byte)
            elif self._buffer:
                self._buffer.append(byte)
                if len(self._buffer) > self.max_frame_bytes:
                    self.overlong_count += 1
                    self._buffer.clear()
                elif byte == ord("\n"):
                    if self._buffer.endswith(b"\r\n"):
                        frames.append((bytes(self._buffer), offset))
                    else:
                        self.invalid_terminator_count += 1
                    self._buffer.clear()
        return frames
