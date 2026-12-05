# FAST-LIVO-UG 位置 UDP 上报

独立节点 `udp_position_reporter` 实现厂家 2026-11-29 JSON/UDP 约定。每个报文内是单个紧凑 JSON 对象，使用 ASCII、固定小数位、数值型坐标字段及布尔 `online`。没有透传前缀、换行或二进制数据。节点只读取定位状态，原始轨迹和融合轨迹各自输出。新的前端二进制已移除旧 `DEVICE_ID`/`POSE` 发送器。`mid360.yaml` 的旧配置块现在只标示旧链路关闭。独立发送使用 [完整 YAML 模板](../../config/udp_report.yaml)，配置须在节点启动前填写。

## 三种来源与坐标

| `pose_source` | 输入话题 | `origin_mode` | 使用的物理参考点 |
| --- | --- | --- | --- |
| `raw_livo` | `/backend/livo_odom_raw` | `manual` | FAST-LIVO 的 IMU/body 原点，`odom` 局部坐标 |
| `uwb_fused` | `/tunnel_1d_experiment/odom` | `manual` | 同一 IMU/body 原点，只有走廊纵向修正。须明确设 `allow_experimental_uwb: true` |
| `gnss_fused` | `/rtk_backend/optimized_odom` | `gnss` | 固定滞后 `map` 中的 IMU/body 位姿。GNSS 定位因子的量测参考点是天线，杆臂由现有因子处理 |

- 手工模式以首个有效**原始 LIVO**位姿作为原点参考，两条局部轨迹共用基准。初始 ENU 整体偏移由 `initial_east/north/up` 指定，保持两条轨迹的差异。启动上报器时应让它收到这次定位会话的首帧。如果已经错过首帧，需要给它将收到的首帧对应的实际位置和航向。重新初始化定位时重启上报器。
- `body_forward_axis` 按真实安装方向填写，如 `'+x'` 或 `'-y'`。不能从点云型号猜车头。初始航向为北 0°、东 90°，顺时针。发送航向由实时姿态计算，`yaw_unit` 支持 `rad`/`deg`，`yaw_convention` 支持 `north_cw`/`east_ccw`。
- GNSS 适配器发布的 `map` 是东、北、上。后端通过已有对齐把局部里程计映射到同一 ENU 并发布优化的 body 位姿。只有对应后端初始化、对齐就绪、已有 GNSS 因子且无后端错误时才可发送。原点取当前 GNSS 适配器的实际 manual 原点或通过 `/rosout` 接收其 `GNSS_ADAPTER_ORIGIN` / `ORIGIN_AVERAGE_SUCCESS` 日志。自动原点模式宜先启动发送器，再等 GNSS 初始化；若发送节点晚启动，可在 YAML 的三项 `origin_*` 录入当前这次定位会话日志中的实际原点。GNSS 模式始终直接用 ENU，没有再次应用初始航向或偏移。运行中发现已知原点与新日志原点相差超过 5 cm 时停止发送并给出诊断。
- **室内相对展示模式（`origin_mode: manual`，用于 `raw_livo` 与 `uwb_fused`）**。每次启动将配置中的 `origin_longitude/origin_latitude/origin_altitude` 固定用作所有报文的虚拟 `x/y/z`。两条轨迹共用首帧有效 `raw_livo` 锁定的参考点 `P_0` 和水平旋转 `R_z(theta)`。`relX/relY/relZ` 按 `initial + R_z(theta) * (P_livo - P_0)` 输出相对东、北、天位移，单位为米。实时姿态仍用于计算 `yaw`。
- **GNSS 模式（`origin_mode: gnss`，用于 `gnss_fused`）**：直接使用后端 `map` 系 ENU 坐标，并通过 WGS84 ECEF/ENU 反算经度 `x`、纬度 `y` 与 WGS84 椭球高 `z`，不重复应用局部旋转。
- `fallback_to_raw` 默认关闭。UWB 源丢失时允许显式回退，仍使用相同原始参考。GNSS 源回退需要已有对齐和新鲜的 `/rtk_backend/map_to_odom`，回退的原始位置先用现有变换进入同一个 ENU。诊断显示 `requested_source` 和 `actual_source`。所选源、IMU 或必需的基准无效时暂停发送。时间新鲜度以实际接收后的单调时钟及传感器时戳是否推进检查，同一时戳的重复或修订不会永远刷新有效时间。

## 辅助字段

- `acc` 取 `/livox/imu` 的模长。当前 MID‑360 ROS 驱动直接发布 `g`，发送器乘 `9.80665` 输出 m/s²（包括重力）。更换驱动时根据对应单位改 `imu_acceleration_unit`。没有新鲜 IMU 时暂停位置发送。
- `state` 取新鲜 GNSS 质量或 PVT 的真实信息，当前使用常见 NMEA GGA 编码 `0` 无有效状态、`1` 单点、`2` 差分、`4` Fixed、`5` Float。后端内部的恢复状态不映射成 Float。
- **旧版 Windows 上位机首次显示兼容开关（`legacy_gui_unlock_enabled`，默认 `false`）**：旧版 Windows 软件 `IMUassistantV1.0.exe` 首次显示某个 `peopleId` 前要求累计至少 5 帧 `state=4` 或 `state=5`。该开关开启后，**仅对本进程首次成功发送的前 `legacy_gui_unlock_frames` 帧（默认 5 帧，上限 20 帧）临时上报 `legacy_gui_unlock_state`（4 或 5）以解锁界面显示，解锁后从第 N+1 帧起立即恢复真实定位状态（室内为 `0`）**。**重要声明**：此机制仅作为旧版 Windows 上位机的显示兼容措施，**绝不代表真实 RTK Fixed/Float 解**；开关关闭时始终发送真实状态。节点 `/udp_position_reporter/diagnostics` 会同时分别记录 `real_state`、`reported_state`、`legacy_gui_unlock`（`OFF`/`ACTIVE`/`DONE`）与 `legacy_gui_unlock_progress`。
- `gpsWeek/gpsTime/deviceTime` 优先取 `/gnss/pvt_local` 中具有有效 UTC 标记的接收机周/周内秒，采用完整 GPS 周号，毫秒舍入跨周时同时更新周号。`zero` 占位为 `0`、`0.000`、`"0:0.000"`，非回环发送需要 `zero_time_confirmed: true`。`system_gps` 用主机 POSIX UTC、1980-01-06 GPS 基准和经 IERS/USNO 核验的当期 GPS−UTC 偏移。须填有效期与偏移、显式信任 UTC，且通过本机 `timedatectl` 同步检查；无条件时暂停发送。主机来源仅在本地诊断标记。参考 [IERS 闰秒公告](https://hpiers.obspm.fr/eoppc/bul/bulc/BULLETINC.GUIDE) 和 [USNO GPS−UTC](https://maia.usno.navy.mil/information/eo-values)。
- `online=true` 是协议字段。`deviceSeq` 每进程从 1 起，成功提交给本机 UDP socket 后递增。UDP 无服务器回执，`SENT_LOCALLY` 只说明本机发送成功。

## 启动和检查

确认所选定位源和 IMU 的启动方式。手工坐标模式先让上报器完成订阅，再开始对应的定位会话。每个终端加载相同的 ROS 工作区和 `ROS_MASTER_URI`。走廊实机一键入口通常使用 `http://127.0.0.1:11324`，传统 GNSS 入口跟随它的 `roslaunch` master。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11324 ROS_IP=127.0.0.1
roslaunch fast_livo udp_report.launch
```

可用 `config:=/绝对路径/udp_report.yaml` 指定另一份配置。模式切换只改 YAML 的 `pose_source` 与匹配的 `origin_mode` 后重启发送器。YAML 默认禁用，所有真实原点字段和编号为空，非回环发送另需 `allow_public_send: true`。当 ROS 使用模拟时间时主动拒绝非回环发送。发送节点不发送历史队列，只取当前有效位姿。

```bash
rostopic echo /udp_position_reporter/diagnostics
rostopic echo /udp_position_reporter/last_payload/data
ip -br link show
ip -4 route get 39.105.112.38
```

本机 `last_payload` 是发送成功的数据报内容。回放验证应把主机设为 `127.0.0.1`，且回放 `/livox/imu`。在另一终端提前启动如下接收器（本地 YAML 的目标端口同样填写 9001）：

```bash
python3 -u - <<'PY'
import json, socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
    rx.bind(('127.0.0.1', 9001))
    while True:
        data, addr = rx.recvfrom(2048)
        json.loads(data)
        print(addr, data.decode('ascii'))
PY
```

最小自动回环测试使用独立空 master。三个本地 ROS 话题源测试发送到临时回环端口。脚本使用实验数据，不用于后台联调。

```bash
export ROS_MASTER_URI=http://127.0.0.1:11371 ROS_IP=127.0.0.1
roscore -p 11371
```

在同环境另一个终端：

```bash
python3 -B "$HOME/catkin_ws/src/FAST_LIVO2/tools/udp_report/self_test.py" \
  --output "$(mktemp -d /tmp/fast-livo-udp-check-XXXXXXXX)"
```

## Windows 后台联调

1. 后台人员确认目标 UDP 端口 9001、正式分配的 `peopleId` 以及会话重启后 `deviceSeq` 从 1 重置是否可接受。
2. 确认 `yaw` 的单位和方向、`state` 枚举、WGS84 椭球高或正高、完整 GPS 周号和周内秒，以及无 GNSS 时选择零值还是已同步主机转换的 GPS 时间。
3. 用实测原点、设备起始 ENU/航向、前向轴及分配编号填写 YAML。先检查本地回环显示，确认字段和坐标。若上报对接使用 4G 路由，等 Linux 枚举网络接口后，用 `ip route get` 检查出口，再将 `allow_public_send` 和 `en` 打开。已作为 Linux 网卡接入的设备由系统路由承载，不运行 AT 状态机。
4. 与后台人员核对实际收包、经纬顺序、东/北方向和运动时航向。室内模式核对固定虚拟坐标及变化的相对坐标，GNSS 模式核对动态经纬高。通过对方接收记录确认已收到数据。实验 UWB 仍为 `TIME_UNVERIFIED`。
