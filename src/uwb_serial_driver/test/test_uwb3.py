#!/usr/bin/env python3
"""Synthetic protocol injection only; real capture acceptance is separate."""
import math
import unittest
from unittest.mock import patch

from uwb_serial_driver.parser import DistanceRoundAssembler, UwbParser
from uwb_serial_driver.uwb3 import (
    KNOWN_STATUSES, Uwb3Framer, Uwb3Info, Uwb3Parser, Uwb3Record,
    crc16_ccitt_false,
)


RANGE_FIELDS = (
    "version session sequence tag_id anchor_id valid status time_valid "
    "start_us end_us measure_us report_us time_bracket_us raw_distance_m "
    "distance_m rx_power_dbm fp_power_dbm quality_valid output_drops"
).split()
RANGE_VALUES = (
    "1 000000AB 10 0 1 1 OK 1 100 105 102 999 5 1.234 1.234 -70 -72 1 0"
).split()
INFO_FIELDS = (
    "version session node_id role baudrate round_period_ms time_base rf_port pdoa_mode"
).split()
INFO_VALUES = "1 000000AB 0 TAG 115200 100 TIM5 1 0".split()


def reference_crc(payload):
    # Independent bitwise implementation prevents producer/parser self-agreement.
    crc = 0xFFFF
    for byte in payload:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def wire(payload):
    return b"$" + payload + b"*%04X\r\n" % reference_crc(payload)


def packet(info=False, **updates):
    names, values = (INFO_FIELDS, INFO_VALUES) if info else (RANGE_FIELDS, RANGE_VALUES)
    fields = dict(zip(names, values))
    if set(updates) - set(names):
        raise AssertionError("unknown test field")
    fields.update({name: str(value) for name, value in updates.items()})
    name = "UWB3INFO" if info else "UWB3"
    return wire((name + "," + ",".join(fields[key] for key in names)).encode("ascii"))


class Uwb3ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.parser = UwbParser(parser_mode="uwb3")

    def parse(self, **fields):
        return self.parser.parse(packet(**fields))

    def test_crc_standard_vector(self):
        self.assertEqual(0x29B1, crc16_ccitt_false(b"123456789"))
        self.assertEqual(0x29B1, reference_crc(b"123456789"))

    def test_normal_range_preserves_every_field_in_order(self):
        event = self.parse()
        expected = Uwb3Record(1, 171, 10, 0, 1, True, "OK", True,
                             100, 105, 102, 999, 5, 1.234, 1.234,
                             -70.0, -72.0, True, 0, "000000AB")
        self.assertEqual(expected, event.record)
        self.assertTrue(event.range_valid)
        self.assertTrue(event.crc_valid and event.structure_valid)
        self.assertEqual(packet(), event.raw)
        self.assertEqual(0, event.segment_id)

    def test_info_all_three_identities(self):
        for role, node in (("TAG", 0), ("ANCHOR", 1), ("ANCHOR", 2)):
            with self.subTest(role=role, node=node):
                event = self.parse(info=True, role=role, node_id=node)
                self.assertEqual(Uwb3Info(1, 171, node, role, 115200, 100,
                                         "TIM5", 1, 0, "000000AB"), event.record)
                self.assertTrue(event.record.identity_valid)
                self.assertEqual((), event.diagnostics)
                self.assertFalse(event.range_valid)

    def test_real_vendor_startup_bytes(self):
        # Original captures, including their original CRC; never regenerated.
        frames = [b'$UWB3INFO,1,AC900534,0,TAG,115200,200,TIM5_US,RF1,M0*5B29\r\n', b'$UWB3INFO,1,4A589B6D,0,TAG,115200,200,TIM5_US,RF1,M0*0285\r\n', b'$UWB3INFO,1,4B5F9B44,1,ANCHOR,115200,200,TIM5_US,RF1,M0*8792\r\n', b'$UWB3INFO,1,AD97051D,1,ANCHOR,115200,200,TIM5_US,RF1,M0*ED38\r\n', b'$UWB3INFO,1,0FEC8ED2,1,ANCHOR,115200,200,TIM5_US,RF1,M0*BAA3\r\n']
        for raw in frames:
            with self.subTest(raw=raw):
                event = self.parser.parse(raw)
                self.assertEqual("info", event.kind)
                self.assertTrue(event.crc_valid and event.structure_valid)
                self.assertTrue(event.record.identity_valid)
                self.assertEqual((1, 0), (event.record.rf_port, event.record.pdoa_mode))
                self.assertEqual(raw, event.raw)
                self.assertEqual((), event.diagnostics)
        self.assertEqual(len(frames), event.segment_id)

    def test_symbolic_info_fields_keep_strict_boundaries(self):
        event = self.parse(info=True, role="ANCHOR", node_id=2,
                           rf_port="RF1", pdoa_mode="M0")
        self.assertTrue(event.record.identity_valid)
        for field, prefix in (("rf_port", "RF"), ("pdoa_mode", "M")):
            for value in (prefix, prefix + "-1", prefix + "256", prefix + "1.0",
                          prefix + "nan", prefix.lower() + "1", prefix + "1 "):
                with self.subTest(field=field, value=value):
                    event = self.parse(info=True, **{field: value})
                    self.assertTrue(event.crc_valid)
                    self.assertEqual(("invalid_" + field,), event.diagnostics)
        # CRC still checks original bytes, before any symbolic-field parsing.
        raw = packet(info=True, rf_port="RF1", pdoa_mode="M0")
        self.assertEqual(("crc_mismatch",), self.parser.parse(raw.replace(b"RF1", b"RF2")).diagnostics)

    def test_info_wrong_identities_are_diagnostic(self):
        for role, node in (("TAG", 1), ("ANCHOR", 0), ("ANCHOR", 3), ("OTHER", 0)):
            with self.subTest(role=role, node=node):
                event = self.parse(info=True, role=role, node_id=node)
                self.assertFalse(event.record.identity_valid)
                self.assertIn("unexpected_identity", event.diagnostics)

    def test_info_bad_field_types(self):
        for field, value in (("node_id", "1.5"), ("baudrate", "-1"),
                             ("round_period_ms", "4294967296"),
                             ("rf_port", "-1"), ("pdoa_mode", "nan"),
                             ("time_base", ""), ("role", "TAG ")):
            with self.subTest(field=field):
                self.assertFalse(self.parse(info=True, **{field: value}).structure_valid)

    def test_unknown_info_configuration_preserved(self):
        event = self.parse(info=True, baudrate=9600, time_base="OTHER")
        self.assertEqual("OTHER", event.record.time_base)
        self.assertIn("unexpected_baudrate", event.diagnostics)

    def test_crc_corruption(self):
        event = self.parser.parse(packet().replace(b"1.234", b"9.234", 1))
        self.assertEqual(("crc_mismatch",), event.diagnostics)
        self.assertIsNone(event.record)

    def test_crc_length_and_nonhex(self):
        prefix = packet().split(b"*")[0]
        for crc in (b"", b"123", b"12345", b"GGGG", b" 123", b"+123"):
            with self.subTest(crc=crc):
                event = self.parser.parse(prefix + b"*" + crc + b"\r\n")
                self.assertEqual(("invalid_crc_text",), event.diagnostics)

    def test_missing_and_extra_fields_for_both_messages(self):
        for info in (False, True):
            payload = packet(info=info)[1:].split(b"*")[0]
            for changed in (payload.rsplit(b",", 1)[0], payload + b",extra"):
                with self.subTest(info=info, changed=changed):
                    event = self.parser.parse(wire(changed))
                    self.assertTrue(event.crc_valid)
                    self.assertEqual(("field_count",), event.diagnostics)

    def test_unknown_version_preserved_but_not_valid(self):
        for info in (False, True):
            event = self.parse(info=info, version=2)
            self.assertTrue(event.structure_valid)
            self.assertFalse(event.version_supported or event.range_valid)
            self.assertEqual(2, event.record.version)
            self.assertIn("unsupported_version", event.diagnostics)

    def test_crc_precedes_ascii_decoding(self):
        payload = b"UWB3,\xff"
        good_crc = wire(payload)
        event = self.parser.parse(good_crc)
        self.assertTrue(event.crc_valid)
        self.assertEqual(("non_ascii",), event.diagnostics)
        bad_crc = good_crc.replace(b"\xff", b"\xfe")
        self.assertEqual(("crc_mismatch",), self.parser.parse(bad_crc).diagnostics)

    def test_requires_original_bytes(self):
        for value in (packet().decode("ascii"), bytearray(packet()), None):
            with self.subTest(value=type(value)):
                with self.assertRaises(TypeError):
                    self.parser.parse(value)

    def test_no_strip_or_reencoding_before_crc(self):
        with patch("uwb_serial_driver.uwb3.crc16_ccitt_false", wraps=crc16_ccitt_false) as crc:
            event = self.parser.parse(wire(b"UWB3,1, 000000AB"))
            crc.assert_called_once_with(b"UWB3,1, 000000AB")
            self.assertTrue(event.crc_valid)
        for raw in (b" " + packet(), packet() + b" ", packet()[:-2] + b"\n"):
            self.assertFalse(self.parser.parse(raw).structure_valid)

    def test_optional_exact_crlf_and_lowercase_crc(self):
        raw = packet()[:-2]
        self.assertTrue(self.parser.parse(raw).range_valid)
        prefix, crc = raw.split(b"*")
        self.assertTrue(self.parser.parse(prefix + b"*" + crc.lower()).range_valid)

    def test_invalid_uint32_fields(self):
        for field in ("sequence", "time_bracket_us", "output_drops"):
            for value in ("-1", "4294967296", "1.0", "+1", " 1", "1_000", "0x10", ""):
                with self.subTest(field=field, value=value):
                    event = self.parse(**{field: value})
                    self.assertEqual(("invalid_" + field,), event.diagnostics)

    def test_session_hex_uint32_and_leading_zeroes(self):
        for text, value in (("00000001", 1), ("FFFFFFFF", 4294967295),
                            ("0x000000ab", 171), ("12345678", 0x12345678)):
            with self.subTest(text=text):
                event = self.parse(session=text)
                self.assertEqual(value, event.record.session)
                self.assertEqual(text, event.record.session_hex)
        for value in ("-1", "100000000", "0x100000000", "XYZ", "", " 00000001"):
            with self.subTest(value=value):
                self.assertEqual(("invalid_session",), self.parse(session=value).diagnostics)

    def test_invalid_uint64_fields(self):
        for field in ("start_us", "end_us", "measure_us", "report_us"):
            for value in ("-1", str(1 << 64), "1.0", "nan", "+1", " 1"):
                with self.subTest(field=field, value=value):
                    self.assertEqual(("invalid_" + field,), self.parse(**{field: value}).diagnostics)

    def test_uint_boundaries_and_integer_midpoint_no_float_rounding(self):
        maximum = (1 << 64) - 1
        event = self.parse(sequence=(1 << 32) - 1, start_us=maximum - 5,
                           end_us=maximum, measure_us=maximum - 3, report_us=maximum,
                           time_bracket_us=(1 << 32) - 1, output_drops=(1 << 32) - 1)
        self.assertTrue(event.range_valid)
        self.assertEqual(maximum - 3, event.record.measure_us)

    def test_version_and_bool_types(self):
        for version in ("-1", "256", "1.0"):
            self.assertEqual(("invalid_version",), self.parse(version=version).diagnostics)
        for field in ("valid", "time_valid", "quality_valid"):
            for value in ("2", "-1", "true", "1.0", "01"):
                with self.subTest(field=field, value=value):
                    self.assertEqual(("invalid_" + field,), self.parse(**{field: value}).diagnostics)

    def test_ids_must_be_integer_and_expected_identity(self):
        for field in ("tag_id", "anchor_id"):
            self.assertFalse(self.parse(**{field: "1.5"}).structure_valid)
        for fields in ({"tag_id": 1}, {"anchor_id": 0}, {"anchor_id": -1}, {"anchor_id": 3}):
            event = self.parse(**fields)
            self.assertFalse(event.range_valid)
            self.assertIn("unexpected_identity", event.diagnostics)

    def test_nan_inf_negative_and_zero_distance(self):
        for distance in ("nan", "inf", "-inf", "1e999", "-1.234", "0", "-0"):
            with self.subTest(distance=distance):
                event = self.parse(distance_m=distance)
                self.assertTrue(event.structure_valid)
                self.assertFalse(event.range_valid)
                self.assertIn("invalid_distance", event.diagnostics)
        self.assertTrue(math.isnan(self.parse(distance_m="nan").record.distance_m))

    def test_float_syntax_rejects_spaces_and_underscores(self):
        for field in ("raw_distance_m", "distance_m", "rx_power_dbm", "fp_power_dbm"):
            for value in (" 1", "1 ", "1_000", "", "garbage"):
                with self.subTest(field=field, value=value):
                    self.assertFalse(self.parse(**{field: value}).structure_valid)

    def test_time_invalid_with_nonzero_report_is_legal(self):
        event = self.parse(time_valid=0, start_us=0, end_us=0, measure_us=0,
                           time_bracket_us=0, report_us=999)
        self.assertTrue(event.structure_valid and event.time_consistent)
        self.assertFalse(event.range_valid)
        self.assertEqual(999, event.record.report_us)

    def test_time_invalid_requires_all_four_zero_fields(self):
        fields = dict(time_valid=0, start_us=0, end_us=0, measure_us=0, time_bracket_us=0)
        for field in ("start_us", "end_us", "measure_us", "time_bracket_us"):
            with self.subTest(field=field):
                event = self.parse(**dict(fields, **{field: 1}))
                self.assertFalse(event.time_consistent or event.range_valid)

    def test_failed_nan_never_filled_from_previous_success(self):
        self.assertTrue(self.parse().range_valid)
        event = self.parse(sequence=11, valid=0, status="RESP_TIMEOUT", distance_m="nan")
        self.assertFalse(event.range_valid)
        self.assertTrue(math.isnan(event.record.distance_m))
        self.assertEqual("next", event.sequence_state)

    def test_valid_flag_independent_from_quality_flag(self):
        event = self.parse(quality_valid=0, rx_power_dbm="nan", fp_power_dbm="nan")
        self.assertTrue(event.range_valid)
        self.assertFalse(event.record.quality_valid)
        self.assertTrue(math.isnan(event.record.rx_power_dbm))
        self.assertTrue(math.isnan(event.record.fp_power_dbm))
        self.assertFalse(self.parse(valid=0, quality_valid=1).range_valid)

    def test_nonfinite_quality_with_true_flag_is_diagnostic_only(self):
        event = self.parse(quality_valid=1, rx_power_dbm="inf")
        self.assertTrue(event.range_valid)
        self.assertIn("nonfinite_quality", event.diagnostics)

    def test_all_ten_statuses(self):
        expected = {"OK", "INIT_ERROR", "TX_ERROR", "RESP_TIMEOUT", "FINAL_TIMEOUT",
                    "RESULT_TIMEOUT", "RX_ERROR", "FRAME_ERROR", "RANGE_ERROR", "TIME_ERROR"}
        self.assertEqual(expected, KNOWN_STATUSES)
        for status in expected:
            with self.subTest(status=status):
                event = self.parse(status=status)
                self.assertEqual(status, event.record.status)
                self.assertEqual(status == "OK", event.range_valid)
                self.assertNotIn("unknown_status", event.diagnostics)

    def test_unknown_status_preserved_and_invalid(self):
        event = self.parse(status="FUTURE_ERROR")
        self.assertEqual("FUTURE_ERROR", event.record.status)
        self.assertIn("unknown_status", event.diagnostics)
        self.assertFalse(event.range_valid)

    def test_time_midpoint_and_order(self):
        for fields in ({"measure_us": 103}, {"end_us": 99}, {"measure_us": 999}):
            with self.subTest(fields=fields):
                event = self.parse(**fields)
                self.assertFalse(event.time_consistent or event.range_valid)
                self.assertIn("invalid_time_fields", event.diagnostics)
        self.assertTrue(self.parse(start_us=100, end_us=100, measure_us=100).range_valid)

    def test_report_and_bracket_have_no_invented_time_semantics(self):
        event = self.parse(report_us=1, time_bracket_us=9999)
        self.assertTrue(event.range_valid)
        self.assertEqual(102, event.record.measure_us)
        self.assertEqual(9999, event.record.time_bracket_us)

    def test_uwb3_never_uses_legacy_scale_bias_limits_or_filter(self):
        parser = UwbParser(parser_mode="uwb3", range_scale=1000, range_bias={1: 500},
                           min_range_m=100, max_range_m=101)
        with patch.object(parser, "make_range", side_effect=AssertionError("legacy path")):
            for sequence in range(20):
                event = parser.parse(packet(sequence=sequence))
                self.assertTrue(event.range_valid)
                self.assertEqual(1.234, event.record.distance_m)
        event = parser.parse(packet(raw_distance_m="1.5", distance_m="1.25"))
        self.assertEqual(1.5, event.record.raw_distance_m)
        self.assertEqual(1.25, event.record.distance_m)

    def test_explicit_protocol_modes_no_fallback(self):
        self.assertEqual("error", self.parser.parse(b"distance[1],1.234\r\n").kind)
        self.assertEqual("error", self.parser.parse(wire(b"OTHER,1,2")).kind)
        for mode in ("distance_round5", "distance", "uwb", "auto", "pairs", "values"):
            with self.subTest(mode=mode):
                legacy = UwbParser(parser_mode=mode)
                self.assertEqual([], legacy.parse(packet().decode("ascii")))
                with self.assertRaises(TypeError):
                    legacy.parse(packet())
        with self.assertRaises(ValueError):
            DistanceRoundAssembler(self.parser)
        assembler = DistanceRoundAssembler(UwbParser(parser_mode="distance_round5"))
        assembler.process("[UWBDBG]", now_s=0)
        self.assertEqual([], assembler.process(packet().decode("ascii"), now_s=0.1).ranges)
        self.assertEqual(0, assembler.pending_distance_line_count)


class Uwb3SequenceTest(unittest.TestCase):
    def setUp(self):
        self.parser = Uwb3Parser()

    def parse(self, **fields):
        return self.parser.parse(packet(**fields))

    def test_global_sequence_includes_both_anchors_and_failures(self):
        events = [self.parse(sequence=10, anchor_id=1),
                  self.parse(sequence=11, anchor_id=2, valid=0, status="RX_ERROR"),
                  self.parse(sequence=12, anchor_id=1)]
        self.assertEqual(["first", "next", "next"], [event.sequence_state for event in events])

    def test_uint32_wrap_is_not_restart(self):
        first = self.parse(sequence=0xFFFFFFFF)
        second = self.parse(sequence=0, anchor_id=2)
        self.assertEqual("wrap", second.sequence_state)
        self.assertEqual(1, second.sequence_delta)
        self.assertEqual(first.segment_id, second.segment_id)
        self.assertFalse(second.duplicate)

    def test_same_distance_different_sequence_are_distinct(self):
        events = [self.parse(sequence=index) for index in range(10)]
        self.assertTrue(all(event.range_valid and not event.duplicate for event in events))

    def test_same_event_duplicate_marked_but_retained(self):
        self.parse()
        event = self.parse()
        self.assertTrue(event.duplicate)
        self.assertIsInstance(event.record, Uwb3Record)
        self.assertEqual("duplicate", event.sequence_state)

    def test_same_sequence_different_sessions_not_duplicate(self):
        self.parse(session="000000AB")
        other = self.parse(session="000000AC")
        self.assertFalse(other.duplicate)
        self.assertEqual("first", other.sequence_state)
        self.assertTrue(self.parse(session="000000AB").duplicate)

    def test_every_info_starts_new_segment_even_same_session(self):
        info1 = self.parse(info=True)
        range1 = self.parse()
        info2 = self.parse(info=True)
        range2 = self.parse()
        self.assertEqual(info1.segment_id + 1, info2.segment_id)
        self.assertNotEqual(range1.segment_id, range2.segment_id)
        self.assertFalse(range2.duplicate)
        self.assertEqual("first", range2.sequence_state)

    def test_malformed_info_does_not_reset_segment(self):
        self.parse(info=True)
        event = self.parse()
        self.parser.parse(packet(info=True).replace(b"TAG", b"BAD"))
        after = self.parse()
        self.assertEqual(event.segment_id, after.segment_id)
        self.assertTrue(after.duplicate)

    def test_unknown_version_does_not_poison_sequence(self):
        self.parse(sequence=10)
        self.parse(version=2, sequence=10000)
        self.assertEqual("next", self.parse(sequence=11).sequence_state)

    def test_gap_out_of_order_conflict_and_wrap_gap(self):
        self.parse(sequence=10)
        self.assertEqual("gap", self.parse(sequence=13).sequence_state)
        self.assertEqual("out_of_order", self.parse(sequence=12).sequence_state)
        conflict = self.parse(sequence=13, anchor_id=2)
        self.assertFalse(conflict.duplicate)
        self.assertEqual("sequence_conflict", conflict.sequence_state)
        self.assertEqual("next", self.parse(sequence=14).sequence_state)
        parser = Uwb3Parser()
        parser.parse(packet(sequence=0xFFFFFFFE))
        event = parser.parse(packet(sequence=1))
        self.assertEqual("wrap_gap", event.sequence_state)
        self.assertEqual(3, event.sequence_delta)

    def test_reconnect_clears_sequence_and_startup_context(self):
        self.parse(info=True)
        first = self.parse()
        self.parser.reset_connection()
        second = self.parse()
        self.assertGreater(second.segment_id, first.segment_id)
        self.assertFalse(second.duplicate)
        self.assertIsNone(self.parser.startup)

    def test_session_mismatch_diagnostic(self):
        self.parse(info=True)
        self.assertIn("startup_session_mismatch", self.parse(session="000000AC").diagnostics)

    def test_duplicate_memory_is_bounded(self):
        parser = Uwb3Parser(duplicate_window=2)
        for sequence in range(3):
            parser.parse(packet(sequence=sequence))
        self.assertTrue(parser.parse(packet(sequence=2)).duplicate)
        self.assertFalse(parser.parse(packet(sequence=0)).duplicate)


class Uwb3FramerTest(unittest.TestCase):
    def test_every_two_chunk_split_including_cr_lf(self):
        raw = packet()
        for split in range(len(raw) + 1):
            with self.subTest(split=split):
                framer = Uwb3Framer()
                self.assertEqual([raw], framer.feed(raw[:split]) + framer.feed(raw[split:]))

    def test_single_byte_chunks(self):
        framer = Uwb3Framer()
        frames = []
        for byte in packet():
            frames.extend(framer.feed(bytes([byte])))
        self.assertEqual([packet()], frames)

    def test_multiple_frames_one_chunk(self):
        frames = [packet(info=True), packet(sequence=1), packet(sequence=2)]
        self.assertEqual(frames, Uwb3Framer().feed(b"".join(frames)))

    def test_incomplete_packet_waits(self):
        framer = Uwb3Framer()
        self.assertEqual([], framer.feed(packet()[:-1]))
        self.assertEqual(len(packet()) - 1, framer.pending_bytes)
        self.assertEqual([packet()], framer.feed(b"\n"))

    def test_overlong_bounded_and_recovers_without_newline(self):
        framer = Uwb3Framer(max_frame_bytes=256)
        self.assertEqual([], framer.feed(b"$" + b"x" * 100000))
        self.assertLessEqual(framer.pending_bytes, 256)
        self.assertEqual(1, framer.overlong_count)
        self.assertEqual([packet()], framer.feed(packet()))

    def test_exact_length_limit(self):
        raw = packet()
        self.assertEqual([raw], Uwb3Framer(len(raw)).feed(raw))
        framer = Uwb3Framer(len(raw) - 1)
        self.assertEqual([], framer.feed(raw))
        self.assertEqual(1, framer.overlong_count)

    def test_bad_crc_then_good_frame(self):
        bad = packet().replace(b"1.234", b"9.234", 1)
        frames = Uwb3Framer().feed(bad + packet())
        parser = Uwb3Parser()
        self.assertEqual(2, len(frames))
        self.assertFalse(parser.parse(frames[0]).crc_valid)
        self.assertTrue(parser.parse(frames[1]).range_valid)

    def test_half_packet_disconnect_reconnect(self):
        framer, parser = Uwb3Framer(), Uwb3Parser()
        parser.parse(packet(info=True))
        first = parser.parse(packet())
        self.assertEqual([], framer.feed(packet()[:30]))
        framer.reset_connection()
        parser.reset_connection()
        self.assertEqual(1, framer.incomplete_count)
        frames = framer.feed(packet()[30:] + packet())
        self.assertEqual([packet()], frames)
        event = parser.parse(frames[0])
        self.assertTrue(event.range_valid)
        self.assertFalse(event.duplicate)
        self.assertGreater(event.segment_id, first.segment_id)

    def test_noise_and_truncated_frame_resynchronize(self):
        framer = Uwb3Framer()
        self.assertEqual([packet()], framer.feed(b"debug text\r\n$UWB3,broken" + packet()))
        self.assertEqual(1, framer.incomplete_count)

    def test_lf_only_rejected_next_crlf_recovers(self):
        framer = Uwb3Framer()
        self.assertEqual([packet()], framer.feed(packet().replace(b"\r\n", b"\n") + packet()))
        self.assertEqual(1, framer.invalid_terminator_count)


if __name__ == "__main__":
    unittest.main()
