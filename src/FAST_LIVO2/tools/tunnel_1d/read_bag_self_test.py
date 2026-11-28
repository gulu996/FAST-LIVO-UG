"""Negative typed-bag regression. Never promotes a clock to FUSION_VALID."""
import csv
import io
from pathlib import Path
import subprocess
import sys

import rosbag
import rospy
from uwb_serial_driver.msg import UwbRange, UwbRangeArray


def main(reader, path):
    expected = ["FRAME7_MEASUREMENT_TIME_UNVERIFIED", "PROTOCOL_MISMATCH",
                "SIMULATED_ON_HARDWARE_PATH", "TIME_MAPPING_NOT_FUSION_VALID"]
    formats = ["FRAME7", "unknown_device", "SIMULATED", "uwb3"]
    with path.open("xb") as raw, rosbag.Bag(raw, "w") as bag:
        for i, protocol in enumerate(formats):
            m = UwbRangeArray(protocol=protocol, tag_id=0, mapping_state="RELATIVE_VALID")
            m.header.stamp = rospy.Time.from_sec(5. + i)
            m.timestamp_uncertainty_ns = 2**64 - 1
            r = UwbRange(source_format=protocol, anchor_id=1, sequence=i,
                         protocol_version=1, crc_valid=True, device_valid=True, valid=True,
                         time_valid=protocol=="uwb3", time_consistent=protocol=="uwb3",
                         status="OK", distance_m=3.5,
                         start_us=8, measure_us=10, end_us=12, report_us=14)
            m.ranges = [r]
            bag.write("/uwb/backend_ranges", m, m.header.stamp)
    run = subprocess.run([reader, str(path)], capture_output=True, text=True, check=True)
    rows = list(csv.DictReader(io.StringIO(run.stdout)))
    assert [r["reason"] for r in rows] == expected
    assert [r["protocol"] for r in rows] == formats
    assert all(not r["arrival_s"] and not r["time_uncertainty_s"] for r in rows)
    assert "attempts=4 accepted=0" in run.stderr
    print("PASS typed bag: FRAME7, unknown, simulated and relative-only UWB3 rejected")


if __name__ == "__main__":
    main(sys.argv[1], Path(sys.argv[2]))
