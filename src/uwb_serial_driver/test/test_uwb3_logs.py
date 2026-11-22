#!/usr/bin/env python3
import os
from pathlib import Path
import tempfile
import unittest
import sys

# catkin invokes each file in isolation with nosetests -P (no path adjustment).
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_uwb3 import packet
from uwb3_log_regression import EXPECTED, audit_file, run_regression


class LogAuditTest(unittest.TestCase):
    def test_audit_prefixes_crlf_lf_and_sha_without_modifying_file(self):
        # Synthetic harness check, explicitly not the real capture baseline.
        contents = (b"logger header\n[12:00] " + packet(info=True)
                    + b"[12:01] " + packet(sequence=1).replace(b"\r\n", b"\n")
                    + packet(sequence=2, valid=0, status="RX_ERROR", distance_m="nan"))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "synthetic.txt"
            path.write_bytes(contents)
            result = audit_file(path)
            self.assertEqual(3, result["records"])
            self.assertEqual(3, result["crc_valid"])
            self.assertEqual(2, result["attempts"])
            self.assertEqual(1, result["valid_ranges"])
            self.assertEqual(1, result["invalid_ranges"])
            self.assertEqual({"OK": 1, "RX_ERROR": 1}, result["statuses"])
            self.assertTrue(result["sha256_unchanged"])
            self.assertEqual(contents, path.read_bytes())

    def test_missing_logs_fail_acceptance(self):
        with tempfile.TemporaryDirectory() as directory:
            result = run_regression(directory)
        self.assertFalse(result["accepted"])
        self.assertFalse(result["sha256_all_unchanged"])
        self.assertEqual(set(EXPECTED), set(result["missing"]))

    def test_errors_are_counted_without_hiding_following_records(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "synthetic.txt"
            path.write_bytes(packet().replace(b"1.234", b"9.234", 1) + packet())
            result = audit_file(path)
        self.assertEqual(2, result["records"])
        self.assertEqual(1, result["crc_valid"])
        self.assertEqual(1, result["parse_errors"])
        self.assertEqual(1, result["valid_ranges"])


class RealUwb3LogsTest(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("UWB3_LOG_DIR"),
                         "real logs unavailable: set UWB3_LOG_DIR; synthetic tests are not acceptance")
    def test_five_original_logs_match_review_baseline(self):
        result = run_regression(os.environ["UWB3_LOG_DIR"])
        self.assertTrue(result["accepted"], result)
        self.assertEqual(495, result["totals"]["records"])
        self.assertEqual(495, result["totals"]["crc_valid"])
        self.assertEqual(490, result["totals"]["attempts"])
        self.assertEqual(469, result["totals"]["valid_ranges"])
        self.assertEqual(21, result["totals"]["invalid_ranges"])
        self.assertTrue(result["sha256_all_unchanged"])


if __name__ == "__main__":
    unittest.main()
