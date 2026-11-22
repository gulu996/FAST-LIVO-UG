#!/usr/bin/env python3
"""Read-only acceptance runner for the five named vendor captures.

Usage: PYTHONPATH=../src python3 uwb3_log_regression.py --log-dir /path/to/logs
The directory is searched recursively; missing/ambiguous files fail acceptance.
Only log prefixes before '$UWB3' and the log line terminator are excluded.
The CRC payload is always passed byte-for-byte to the parser.
"""
import argparse
import hashlib
import json
import re
from collections import Counter
from pathlib import Path

from uwb_serial_driver.uwb3 import Uwb3Info, Uwb3Parser, Uwb3Record


EXPECTED = {
    "uwb_recv_20261102_130711.txt": (306, 302, "TAG", 0),
    "uwb_recv_20261102_141256.txt": (184, 167, "TAG", 0),
    "uwb_recv_20261102_141359.txt": (0, 0, "ANCHOR", 1),
    "uwb_recv_20261102_141422.txt": (0, 0, "ANCHOR", 1),
    "uwb_recv_20261102_141429.txt": (0, 0, "ANCHOR", 1),
}
COUNT_FIELDS = (
    "records", "crc_valid", "attempts", "valid_ranges", "invalid_ranges",
    "info_records", "parse_errors", "field_structure_errors", "time_errors",
    "unsupported_versions", "unexpected_identities", "unknown_statuses", "duplicates",
)
_START = re.compile(rb"\$UWB3(?:INFO)?(?=,|\*|\r|\n|$)")


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def audit_file(path):
    """Count every received candidate; duplicates remain attempts, never filled."""
    path = Path(path)
    before = sha256(path)
    parser = Uwb3Parser()
    counts = Counter({key: 0 for key in COUNT_FIELDS})
    statuses, sequences = Counter(), Counter()
    infos, errors = [], []
    with path.open("rb") as stream:
        for line_number, line in enumerate(stream, 1):
            match = _START.search(line)
            if match is None:
                continue
            raw = line[match.start():]
            # Text captures may use LF-only line endings; no payload stripping.
            if raw.endswith(b"\n") and not raw.endswith(b"\r\n"):
                raw = raw[:-1]
            event = parser.parse(raw)
            counts["records"] += 1
            counts["crc_valid"] += event.crc_valid
            counts["parse_errors"] += event.kind == "error"
            counts["field_structure_errors"] += event.crc_valid and not event.structure_valid
            counts["time_errors"] += "invalid_time_fields" in event.diagnostics
            counts["unsupported_versions"] += "unsupported_version" in event.diagnostics
            counts["unexpected_identities"] += "unexpected_identity" in event.diagnostics
            counts["unknown_statuses"] += "unknown_status" in event.diagnostics
            counts["duplicates"] += event.duplicate
            if event.kind == "error" or "invalid_time_fields" in event.diagnostics:
                errors.append({"line": line_number, "diagnostics": event.diagnostics})
            if isinstance(event.record, Uwb3Record):
                counts["attempts"] += 1
                counts["valid_ranges"] += event.range_valid
                counts["invalid_ranges"] += not event.range_valid
                statuses[event.record.status] += 1
                sequences[event.sequence_state] += 1
            elif isinstance(event.record, Uwb3Info):
                counts["info_records"] += 1
                infos.append({"segment_id": event.segment_id, "role": event.record.role,
                              "node_id": event.record.node_id,
                              "session_hex": event.record.session_hex})
    after = sha256(path)
    return dict(counts, path=str(path), sha256_before=before, sha256_after=after,
                sha256_unchanged=before == after, statuses=dict(statuses),
                sequences=dict(sequences), startup_segments=infos, errors=errors)


def run_regression(log_dir):
    root = Path(log_dir)
    results, missing, ambiguous, mismatches = [], [], {}, []
    for name, (attempts, valid, role, node_id) in EXPECTED.items():
        matches = sorted(path for path in root.rglob(name) if path.is_file())
        if not matches:
            missing.append(name)
            continue
        if len(matches) != 1:
            ambiguous[name] = [str(path) for path in matches]
            continue
        result = audit_file(matches[0])
        results.append(result)
        expected = dict(records=attempts + 1, crc_valid=attempts + 1,
                        attempts=attempts, valid_ranges=valid,
                        invalid_ranges=attempts - valid, info_records=1,
                        parse_errors=0, field_structure_errors=0, time_errors=0,
                        unsupported_versions=0, unexpected_identities=0, unknown_statuses=0)
        for field, value in expected.items():
            if result[field] != value:
                mismatches.append("{}: {} expected {}, got {}".format(name, field, value, result[field]))
        identities = [(item["role"], item["node_id"]) for item in result["startup_segments"]]
        if identities != [(role, node_id)]:
            mismatches.append("{}: unexpected startup identities {}".format(name, identities))
        if not result["sha256_unchanged"]:
            mismatches.append(name + ": SHA256 changed during regression")
    totals = {key: sum(result[key] for result in results) for key in COUNT_FIELDS}
    return {"accepted": not (missing or ambiguous or mismatches),
            "log_dir": str(root), "missing": missing, "ambiguous": ambiguous,
            "baseline_mismatches": mismatches, "totals": totals, "files": results,
            "sha256_all_unchanged": (len(results) == len(EXPECTED)
                                     and all(result["sha256_unchanged"] for result in results))}


def main():
    argument_parser = argparse.ArgumentParser(description=__doc__)
    argument_parser.add_argument("--log-dir", required=True)
    arguments = argument_parser.parse_args()
    result = run_regression(arguments.log_dir)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result["accepted"] else (2 if result["missing"] or result["ambiguous"] else 1)


if __name__ == "__main__":
    raise SystemExit(main())
