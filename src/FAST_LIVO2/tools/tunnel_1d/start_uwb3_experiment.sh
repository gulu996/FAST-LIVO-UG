#!/usr/bin/env bash
set -eo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=$(cd -- "$script_dir/../../../.." && pwd)
alignment_mode=${1:-}
case "$alignment_mode" in
  ''|fixed_transform|online_initialize|corridor_parallel) ;;
  *) printf '用法：%s [fixed_transform|online_initialize|corridor_parallel] [配置文件]\n' "$0" >&2; exit 2 ;;
esac
config=$(realpath -e -- "${2:-$script_dir/../../config/mid360.yaml}")
[[ -f "$config" ]] || { printf '找不到实验配置：%s\n' "$config" >&2; exit 2; }
source /opt/ros/noetic/setup.bash
source "$workspace/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11324 ROS_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
python3 -B "$script_dir/experiment_config.py" "$config" "$alignment_mode"
build_dir="$HOME/.cache/fast_livo_ug/tunnel_1d_uwb3_experiment"
cmake -S "$script_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HOME/.local/gtsam-unstable-root/usr/local"
cmake --build "$build_dir" -j2
"$build_dir/tunnel_scalar_graph" --self-test
uwb_port=${UWB3_PORT:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}
if [[ ! -c "$uwb_port" || ! -r "$uwb_port" || ! -w "$uwb_port" ]] || fuser "$uwb_port" >/dev/null 2>&1; then
  printf 'UWB3 串口不存在、不可访问或已被占用：%s\n' "$uwb_port" >&2
  exit 1
fi
sensor_nic=$(ip -o -4 addr show | awk '$3=="inet" && $4=="192.168.1.50/24"{print $2; exit}')
if [[ -z "$sensor_nic" ]] || [[ $(cat "/sys/class/net/$sensor_nic/carrier" 2>/dev/null) != 1 ]]; then
  printf 'MID-360 网口需要 192.168.1.50/24 且链路已连接。\n' >&2
  exit 1
fi
output_root="$HOME/data"
mkdir -p "$output_root"
free_kib=$(df -Pk "$output_root" | awk 'NR==2{print $4}')
if [[ $free_kib -lt 5242880 ]]; then
  printf '录制目录需要至少 5 GiB 可用空间。\n' >&2
  exit 1
fi
if rosparam list >/dev/null 2>&1; then
  printf 'ROS master 11324 已运行，请先退出占用此端口的采集会话。\n' >&2
  exit 1
fi
run_dir="$output_root/$(date +%Y-%m-%d-%H%M%S)"
mkdir "$run_dir"
mkdir "$run_dir/frontend"
printf '实验日志和录制目录 %s\n' "$run_dir"
exec roslaunch -p 11324 fast_livo uwb3_tunnel_experimental.launch \
  enable_experiment:=true start_capture:=true run_dir:="$run_dir" uwb_port:="$uwb_port" \
  graph_binary:="$build_dir/tunnel_scalar_graph" alignment_mode:="$alignment_mode" config:="$config"
