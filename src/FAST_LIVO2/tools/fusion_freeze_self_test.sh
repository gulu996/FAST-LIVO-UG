#!/usr/bin/env bash
# Software checks only: no ROS launch, physical serial device or firmware access.
set -eo pipefail
fusion_ws="${1:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)}"
source /opt/ros/noetic/setup.bash
source "$fusion_ws/devel/setup.bash"
for target in rtk_fixed_lag_backend uwb_manager gnss_adapter gnss_fusion_policy gnss_fault_injector; do
  "$fusion_ws/devel/lib/fast_livo/${target}_self_test"
done
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$fusion_ws/src/uwb_serial_driver/test:${PYTHONPATH:-}"
python3 -B -m unittest test_parser test_exclusive_serial test_uwb3 test_uwb3_logs test_uwb3_realtime test_uwb_imu_anchor
python3 -B -m unittest discover -s "$fusion_ws/src/sensor_time_bridge/test" -p test_livox_imu_anchor.py
