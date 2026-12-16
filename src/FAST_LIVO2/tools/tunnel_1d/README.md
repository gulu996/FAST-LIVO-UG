# 隧道双站纵向位移实验

本目录提供合成 CSV 回放和独立的 ROS 双 UWB3 实验节点，两者共用 GTSAM 标量图。离线入口 `replay.py` 读取重力对齐的 LIO 位姿和测距文件，支持直廊与已测水平折线。真实走廊实验使用本文末尾的 ROS 入口，适用前后两站布局。

版本、实验结论、实机准入和最新长基线归档见[隧道研究交接](../../docs/handover/TUNNEL_1D_HANDOFF.md)。

## 运行

在 ROS Noetic 工作站，从 FAST_LIVO2 包目录运行。Python 使用已有的 NumPy、PyYAML 和 ROS tf 的四元数插值。GTSAM 需要与本机版本配套的 gtsam_unstable。

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
build_dir=$(mktemp -d /tmp/tunnel_1d_build_XXXXXXXX)
cmake -S tools/tunnel_1d -B "$build_dir" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HOME/.local/gtsam-unstable-root/usr/local"
cmake --build "$build_dir" --target tunnel_scalar_graph -j2
run_dir=$(mktemp -d "$HOME/fast_livo_ug_artifacts/tunnel_1d_XXXXXXXX")
python3 -B tools/tunnel_1d/self_test.py \
  --graph "$build_dir/tunnel_scalar_graph" --out "$run_dir/suite"
python3 -B tools/tunnel_1d/replay.py \
  --config config/experiments/tunnel_1d_synthetic.yaml \
  --poses "$run_dir/suite/straight/poses.csv" --events "$run_dir/suite/straight/events.csv" \
  --graph "$build_dir/tunnel_scalar_graph" --out "$run_dir/example"
```

加 `--lio-only` 并使用新的输出目录可运行同一节点计划与运动权重的对照。省略生产参数 `rtk_backend/uwb_fusion_mode` 或设为 `range_3d` 使用原后端。显式选择 `tunnel_1d` 时，标量计算由本入口执行；生产 Pose3 后端在该模式下关闭自己的 UWB 因子。GNSS 继续遵循原有配置。

## 选择因子跨度

现场用 `config/mid360.yaml` 的 `uwb_tunnel_1d.baseline`。合成回放用独立 YAML 的 `tunnel.baseline`，历史 JSON 可用顶层 `baseline`。省略整段保留原配对与输出。天线间距 `baseline_m` 不随因子跨度改变。以下片段选择 2 m，切到时间模式只改 `mode`。

```yaml
baseline:
  mode: long_baseline_dist  # short_baseline / long_baseline_dist / long_baseline_time
  distance_m: 2.0
  time_s: 2.0
  fallback: coast          # coast / short_baseline
  output: auto             # auto / smooth / legacy
  rate_mps: 0.25
  deadband_m: 0.002
```

* `short_baseline` 为默认值。稳定等待结束后，取两个连续且不复用的合格历元。跨度由实际采样决定，双站轮询示例为 0.20 s。
* 两种长边模式可在等待期暂存首个合格双站历元。稳定后取首个满足跨度的末端。距离用原始 LIO 的绝对净里程差，平行模式用 IMU 原点在锁定轴上的投影。时间用图节点时间差。中间历元只证明连续覆盖，四个端点事件各使用一次。站对、区段、会话变化，站点拒绝或超过 `max_epoch_gap_s` 均会中断，首端达到 20 s 图窗口就过期。倒车可构边，往返路程不累加。
* 首端中断后，`coast` 保持图上的已有修正，重新收集长边。`short_baseline` 在恢复后用两个全新的稳定历元尝试一条短边，再恢复长边。两者均不跨缺口补边，不降低门控。若整程没有完整历元，两者都无法产生因子。
* 长边或显式平滑时，文件回放与双话题回放的 `summary.json`、ROS 诊断均给出 `baseline`。查看 `counts.complete_epochs`、`support_only`、`long_candidates`、`coast`、`break_*`、`short_fallback` 和当前 `pending`、`fallback_pending`。中断按丢弃的首端计数，回退按尝试次数计数。最终入图以 `ACCEPTED` 为准。

先运行上方构建命令，再执行下面两项。平行模式需要已生成 `uwb_serial_driver` 消息的工作区环境。省略 `--archive` 可独立验证折返、分叉、限速和弯道。指定归档根目录时使用其中 `suidao2_uwb_semiphysical_20261128_9aSc0TM5` 的 20 份冻结输入。加 `--legacy` 并换新输出目录可复核旧映射。

```bash
python3 -B tools/tunnel_1d/corridor_parallel_self_test.py \
  --graph "$build_dir/tunnel_scalar_graph" --out "$run_dir/parallel"
python3 -B tools/tunnel_1d/baseline_self_test.py \
  --graph "$build_dir/tunnel_scalar_graph" --out "$run_dir/spans" \
  --archive "$HOME/fast_livo_ug_artifacts"
```

`scores.csv` 按种子和模式给出纵向 RMSE、入图数、附加横向单步峰值、横向偏移峰值及无新边时的附加水平单步峰值。相同的 LIO-only 图只计算一次。对照表和评分定义见[交接文档](../../docs/handover/TUNNEL_1D_HANDOFF.md#长基线与弯道回归)。

## 输入与诊断

| 输入 | 约定 |
|---|---|
| LIO CSV | `t,x,y,z,qx,qy,qz,qw`，位姿单调递增，单位四元数表示 body→地图。合成回放假设 LIO 位姿在其时间戳可用。 |
| 测距 CSV | `protocol,session,tag,anchor,sequence,t,arrival_s,range_m,valid,los_quality_ok`。按到达时间排序，测量时刻允许乱序。CSV 协议为 `SIMULATED`，tag 为 0，设备身份为协议、会话、标签、基站及会话内展开的事件序号。 |
| 信号质量 | 示例逐站配置 `rf_quality.min_fp_dbm` 与 `max_rx_fp_gap_db`；每次尝试提供 `quality_valid,rx_power_dbm,fp_power_dbm`。信号无效、首径偏弱、总功率高出首径过多均可拦截。示例数值仅用于合成自测。 |
| 证据 | 合成配置给出测量时钟、地图几何、杆臂及 LOS 调查。有效位、LOS 区域和当次质量分别检查。真实 FRAME7 或未知时钟无法产生研究因子。 |
| 路线 | `centerline` 的多个水平顶点定义累计里程。每个站需要人工沿线位置 `s`、地图中的天线 XYZ、已验证的 LOS 里程区间 `los_s`。实验预设路线半宽 2 m，可通过 `selection.max_cross_track_m` 指定。输入坐标须已统一。 |
| TAG | `tag_arm_body_m` 的方向是 IMU 原点到 TAG 天线，在 body 坐标中表达。所有采样使用完整姿态旋转杆臂。 |

节点按 LIO 时间顺序最终确定，回放最多等待节点后 0.25 s；关联距离不超过 0.05 s，插值的 LIO 间隔不超过 0.15 s。一个合成设备事件至多进入一个因子。每个事件都有接收行号，重复、迟到、失效、配对未完成及图内拒绝均可追溯。

* `trajectory.csv` 给出原始和优化里程、实际发布到文件的 XYZ/四元数、切向、区段、站对、修正、NIS、Huber 权重、活动图及耗时。原始 XYZ/姿态保存在输入 `poses.csv`。
* `selection.jsonl` 每个节点一行，含按里程选择的目标站对、当次有双站证据的站对、切换、逐事件原因、被清退的事件及相对边的四个身份。站对按里程升序，倒车时顺序定义相同。
* `events.csv` 每个输入尝试一行。只有 `used=1` 表示实际入图。`summary.json` 的 `fresh_pair_epoch_fraction_s` 按节点时间间隔统计形成合格双站历元的占比；可与因子数分别读取。

## 模型与边界

在同一直廊段，令水平单位切向为 u。基站 a、TAG 位置 T=p+Rℓ。记 x=u·(T−a)，ρ²=‖T−a−ux‖²。测距 r 给出的有符号轴向分量为 q=sign(x)√(r²−ρ²)。用 LIO 预测和已测前后关系核验符号，在站前后分支不明确、根号无效或方向导数过小时停用。单次测距反解导数为 r/q。α=q−x 是该次观测相对于 LIO 预测的轴向差。

一个站在两个配对历元 i、j 的位移估计为 Dₐ=(sⱼᴸ−sᵢᴸ)+αₐⱼ−αₐᵢ。α 在各次实际采样时刻计算，LIO 将相邻站异步测量带到共同节点。两站位移经一致性检查再组合成 D，边残差为 (sⱼ−sᵢ)−D，雅可比为 [−1,+1]。两个历元共四次测距；这些事件随即退休，下一条边重新收集。测距噪声按反解导数传播，异步搬移根据两端时间差和速度上界计入相关误差余量。相关余量是保守的实验建模假设，未标定真实射频时延。各节点另有一条相邻 LIO 运动边，首节点先验只确定里程零点。

只选择处于同一段、能夹住预测 TAG 的相邻站。LOS 区间和当次质量均须合格。默认站点死区 0.30 m，双站稳定时间 0.30 s，双站采样间隔上限 0.12 s，断流 1 s 后重建配对基准。几何灵敏度下限 |x|/r_pred=0.30。单站突跳、静态径向预差和两站增量不一致分别有检查。在站点边界停止添加边；切换只清理未使用的样本，图中已有边随 20 s 窗口正常边缘化。缺失一站时按 LIO 增量延续，直段保留先前累计修正。

图中唯一的 UWB 未知量是标量里程。高度和四元数直接沿用原记录。`output: auto` 对短基线用 `legacy`，对两种长基线用 `smooth`。可单独切换映射，图输入和门控保持不变。

* `legacy` 沿当前切向施加 p+g·u·(s−sᴸ)。内顶点和投影方向切换处在 1 m 内平滑减小 g，离开时可能重新施加历史偏移。
* `smooth` 逐段按弧长计算切向修正。在内角预留端点禁入带与偏移本身的距离，按平台速度上界、修正量及限速提前平滑衰减。不同方向的投影距离差按一半计入余量。无新因子时目标增益只降不升，过弯后等待新因子。非相邻切段或投影歧义时重置输出偏移基准。对实际附加水平向量做死区和变化率限制，清零不受死区阻挡。先前未完成的限速变化可在后续帧继续。`gain` 是目标增益，`applied_m` 是实际偏移在当前切向的投影，检查横向分量须用输出 XY 减输入 XY。

平行走廊和在线配准节点仍使用单根直轴。文件模式支持简单水平折线，分叉自测用邻近的非相邻段模拟切支。无真实支路识别能力，突发切支仍可能在限速衰减期间保留部分旧偏移。平台上界过高或弯道密集时可能过早衰减，需同时检查纵向收益和横向代价。

一条仅写纵向残差的 Pose3 因子仍可能通过节点联合协方差改变横向、高度或姿态，因此选用上述标量状态。绝对里程锚定将额外依赖天线沿线坐标、测距常偏及绝对零点，当前图只使用增量。缓变且彼此自洽的双站错误能通过所有内部一致性门控；自测专门保留这一反例。

## 已审核 UWB3 bag 的可选离线路径

在已 source ROS 和本工作区的终端为独立 CMake 工程增加 `-DTUNNEL_UWB3_BAG=ON`，前缀可设为 `"$HOME/.local/gtsam-unstable-root/usr/local;$HOME/catkin_ws/devel;/opt/ros/noetic"`。将 `tunnel_scalar_graph` 和 `tunnel_read_uwb3_bag` 编译到同一目录。回放命令将 `--events FILE` 替换为 `--uwb3-bag ORIGINAL.bag`。读取器只读原始 `/uwb/backend_ranges`，逐条保留协议、拒绝原因、身份和时钟证据。已存在的共享 FRAME7、SIMULATED 与 UWB3 合同在数值配对之前执行。UWB3 的正式事件键含设备段、设备会话、设备序号和基站。物理时刻取已通过硬件合同的 header，关联范围还需覆盖声明的时间不确定度。另从主机单调时间/Livox 锚点和 bag 记录时延估计到达时间，用于离线有界等待。该估计不能还原在线订阅线程的实际调度。

真实配置只接受 ID1/ID2，而且两站均须填写现场验证过的 RF 阈值。将 `tunnel.evidence` 改为以下字段，路径相对实验配置文件。真实 CSV 或修改标签的 FRAME7 不能作为真实输入。

| 字段 | 内容 |
|---|---|
| `source` | `UWB3_MANAGER_BAG` |
| `bag_sha256`, `poses_sha256` | 原始 Manager bag 和同一时间轴、同一地图下纯 LIO 位姿 CSV 的 SHA256 |
| `reviewer`, `manager_callerid` | 实际证据审核人以及原始连接中已确认的 Manager 发布节点全名 |
| `clock`, `geometry`, `lever_arm`, `los` | 每项为 `{file: 实测记录路径, sha256: 对应文件摘要}`。分别留存 RF 物理历元、时钟/时延验证，地图和里程控制点、基站测量，IMU→TAG 测量，以及逐站 LOS 覆盖、信号阈值与速度上界依据。 |

摘要用于检查输入是否与该次人工审核一致，校准的物理有效性需要独立测量。当前 UWB3 驱动仍报告绝对偏移未知，现有合同也只认可 ID1/ID2；本次仅对 bag 路径验证了拒绝行为。正式三站接力还需要新的真实多站身份合同、独立检核数据和隔离实机验证。

## 双 UWB3 在线坐标初始化

`uwb3_tunnel_experimental.launch` 提供 `alignment_mode:=online_initialize`。省略此参数时读取配置文件指定的模式，现场主配置默认使用 `corridor_parallel`。在线模式需要重力对齐的 LIVO 地图、两站已测直线布局、候选 body 杆臂及人工高度。实验节点仍读取 `/backend/livo_odom_raw` 和 `/uwb/ranges`，位姿在 `/tunnel_1d_experiment/odom` 输出，坐标始终为本次 LIVO 局部系。绝对 RF 时间保持 `TIME_UNVERIFIED`。

`uwb_tunnel_1d` 中的 `tag_height_above_floor_m` 是 TAG 天线离当地地面的高度，`initial_floor_z_m` 是首次可靠停车窗口所在的 UWB 地面标高。两值相加作为首次停车点的 UWB Z 先验。示例 `height_uncertainty_m: 0.02` 仍是待核对的测量假设。完整配准模式保留 LIVO 相对高度变化。可选 `online_alignment.surveyed_side` 仅在已独立测知整个初始化区域位于基站连线同侧时填写 `1` 或 `-1`，并同时填写 `surveyed_side_source`。

建议在有效覆盖内停车至少 5 秒，移动到 2–3 m 以外再停车，在安全宽度内换一处横向位置，并到另一处不同位置停车作为留出验证。初始化自动识别停车位置和激励，车头可沿任意方向。默认静止判定是 TAG 的 LIVO 位置相对窗口首样本不超过 3.5 cm，连续至少 3 s，剔除首 0.35 s 的边缘观测；每站用至少 5 次配对测距的中位数，MAD 上限 0.10 m。每个不同停车位置至少相距 0.45 m，每第 4 个位置永久留出检查，默认 120 s 后丢弃本轮候选并重试。拟合使用 12 个 yaw 初值和横向双侧种子。即使矩阵满秩，解仍须通过镜像、LOS、横向边界、独立残差和运动激励检查。

等待期间输出原始 LIVO。通过后从零修正启用已有四事件标量图，只修正沿线位置。坐标异常时废弃旧变换和图，诊断提供重新初始化原因；相同名称、相同计时且没有明显位姿不连续的上游隐式重置仍需上游提供明确的启动身份。停机后实验目录保留初始化 CSV、变换摘要、逐事件图审计和两条 TUM 流。查看在线状态用 `rostopic echo /tunnel_1d_experiment/diagnostics`。

### 初始化可靠性消融

配置中的 `online_alignment.reliability_stage` 默认 `V0`。从 `V1` 起运行可信站点速率历史检查。上次收到、上次通过速率检查及上次配对分别记录。可信历史超过既有间隔后用三条连续一致的测距重新获取速率基准，距离仍须通过后续门控。

`V2` 将 120 s 等待超时与缓存寿命分开，每次最多保留 8 个合格停车点，每点最长保留 240 s。LIVO 或 UWB 坐标会话重置仍清空缓存。`V3a` 加入几何优先的训练子集。`V3` 在读残差前依据 LIVO TAG 几何分配留出点，保留已有留出身份，并在条件允许时添加空间分散的第二个留出点。

`V4` 额外输出位置/航向灵敏度及训练代价轮廓。示例实验的预设预算为纵向 0.25 m、横向 0.50 m、yaw 3°。局部模型以停车窗计相关误差，非线性轮廓固定单个参数扫描并用训练数据重估其余参数。预算用于研究筛查，灵敏度不是物理误差保证。历史走廊 bag 上通过内部测距检查的候选仍可能有近米级横向误差。独立模型研究和现场验收需要区分。

`alignment_window_policy.csv` 记录窗口收录、过期、超时保留和角色分配，`alignment_spatial_profiles.csv` 记录非线性试探值。查看诊断中的 `alignment_reliability_stage`、`alignment_spatial_screen` 和 `alignment_failure_reason`。纵向平方距离差研究使用独立分析入口，现有选择器仍使用完整 TAG 三维几何。

## 直走廊平行运动快速初始化

`uwb3_tunnel_experimental.launch` 需要显式传入 `enable_experiment:=true`。默认文件为 `config/mid360.yaml`，节点仅取其中的 `uwb_tunnel_1d`，`alignment_mode` 参数可覆盖该块的模式。走廊前端继续加载自己的 MID-360 MVS 配置和标定。普通 `mapping_mid360.launch` 仍只启动常规节点。走廊实验继续标记 `TIME_UNVERIFIED`。

1. 测量两站天线在竖直方向的高度、两站水平间距、TAG 离地高度、起点地面标高和 IMU→TAG 杆臂。两站端点方向按 ID1→ID2，操作前预留至少 5 m 的安全直行距离。
2. 在起始位置静止到诊断显示 `WAIT_MOTION`。默认需要至少 1.5 s 的稳定窗口和六对有效测距。时间候选尚不可用时显示 `WAIT_TIME`。
3. 沿两站**水平连线的平行方向**单向直行约 5 m，前进或倒车均可。车头可朝任意方向。以地面或墙线作为平行方向的现场参照。`CHECK_ALIGNMENT` 只检查实际 TAG 轨迹直线性、轴向位移与测距一致性。它无法仅凭一段直行证明物理轴向正确。
4. 等待 `ALIGNED` 后再正常往返。出现 `ACTIVE` 时已有近期有效因子，`COAST` 时沿原始 LIVO 传播已获得的纵向修正。提示重新静止时按当前停点重新执行初始化动作。查看 `rostopic echo /tunnel_1d_experiment/diagnostics`，包括 `alignment_motion_span_m`、`required_motion_m`、`corridor_axis_l`、`corridor_offset_m`、`corridor_initial_station_m`、`station_valid_attempts`、拒绝原因和累计因子。

平行模式用实际 TAG 位移确定 LIVO 方向，用两站平方距离差判定轴向正负，之后锁定模型 `s_U = u_Lᵀ p_TAG,L + b`。两次异步测距用 LIVO 短时位移搬到同一参考节点。测量噪声、候选时钟、允许横向范围及独立测量的 TAG 高度范围进入误差预算。前后两个独立双站历元构造纵向增量边，扣除端点的投影杆臂变化后传给标量图。锁定前输出原始 LIVO，锁定帧零修正。诊断 `full_3d_alignment=false` 表示只有轴向映射。

主 YAML 根据各站 LOS 区间到天线的最近及最远轴向距离、TAG 高度包络、允许横移和噪声计算每站斜距范围。确认过的硬件量程可选填。锁定后的现场平行模式用测距反解的站点位置检查 LOS、站点边界和近站灵敏度。新增的短时轴向速度检查用最近可信历元、速度上界及测量预算。单站速率、双站三角关系、四事件不重用、掉测后重新驻留和 GTSAM 的增量 NIS/Huber 继续生效。纵向累计差和 LIVO 累积 Z 不会单独触发拒收。双站彼此自洽的缓变错误仍可能通过这些检查；视距需由操作人员确认。

### 本机现场操作

使用 Ubuntu 20.04、ROS Noetic 以及已经编译好的本机 catkin 工作区和 MVS、Livox 驱动。MID-360 专用输入网口使用 `192.168.1.50/24`。串口默认使用 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`，可以用环境变量 `UWB3_PORT` 指定本机对应设备。先退出已占用设备的节点。

从 FAST_LIVO2 包目录运行。更换场地先编辑 [主配置](../../config/mid360.yaml) 的 `uwb_tunnel_1d`。

```bash
cd "$HOME/catkin_ws/src/FAST_LIVO2"
bash tools/tunnel_1d/start_uwb3_experiment.sh corridor_parallel
```

| 配置或输出 | 冻结设置 |
|---|---|
| 场地 | 实测 `baseline_m`、`id1/id2.height_m`、两站 `los`、`half_width_m`、起点 `initial_floor_z_m` 和 `floor_variation_m`。ID1 是水平原点，ID2 在正 X，两站高度和地面高程共用一个基准。 |
| LOS | `full_span` 自动展开为 `[0, baseline_m]`，代表操作者确认该站全程视距。存在遮挡时填写每站的实际连续里程区间，双站需有重叠。 |
| 设备 | 换安装重测 `tag_arm_body_m` 和 `tag_height_above_floor_m`。用实测复核两站 `bias_m`、`range_sigma_m` 及 `height_uncertainty_m`。量程仅有明确硬件依据时填写 `device_range_m`。 |
| 动作与图 | `corridor_parallel` 的默认净位移为 5 m。按走廊可用直行长度核对静止时间、净位移和等待时间。跨平台时配置物理速度上界与两项运动预测余量，配对时间和标量图门限通常沿用默认值。 |
| 采集与轨迹 | 主目录 `~/data/YYYY-MM-DD-HHMMSS/` 保存 bag、实验 CSV、两条 TUM 轨迹；原始前端结果和 PCD 在 `frontend/` 下。使用 Ctrl+C 正常退出并等待写盘。 |
| ROS 输出 | 原始 `/backend/livo_odom_raw`，实验 `/tunnel_1d_experiment/odom`；两个 Path 见 `config/tunnel_1d_experiment/compare.rviz`，固定坐标系为 `odom`。 |
| 可选 UDP | 独立启动 `roslaunch fast_livo udp_report.launch config:=/绝对路径/udp_report.local.yaml`，参见[上报配置](../udp_report/README.md)。UDP、兼容解锁和非回环发送默认关闭。 |

监看或启动 RViz 的另一终端先加载 Noetic 和 `~/catkin_ws/devel/setup.bash`，并设置 `ROS_MASTER_URI=http://127.0.0.1:11324`。使用 `rostopic echo /tunnel_1d_experiment/diagnostics` 或 `rviz -d config/tunnel_1d_experiment/compare.rviz`。原始轨迹也可只订阅 `/backend/livo_odom_raw`；已有 bag 的普通回放入口为 `roslaunch fast_livo uwb3_corridor_livo_only.launch`。

### 步行与车载运动设置

`selection.max_transport_speed_mps` 是含杆臂运动的 TAG 物理速度上界。车载配置在同一 YAML 中填写实测或核定的上界，并复核 `motion.speed_uncertainty_mps` 和 `motion.acceleration_bound_mps2`。诊断分别给出 `platform_tag_speed_max_mps`、`tag_speed_livo_mps` 和 `uwb_radial_speed_lower_mps`。

单站速率、双站三角关系、已配对纵向变化及时间误差传播使用当前短时 TAG 位移估计和近期可信双站相反的径向变化，再加速度与加速度余量，同一结果受平台上界限制。双站径向证据只来自之前筛查通过的不同历元，经超时失效。双站异步搬移仍使用两次采样间的 LIVO TAG 位移，并由平台上界检查该位移的物理可行性。LIVO 跳变检测继续使用按已配置上界随时间间隔变化的独立阈值。严重退化时如果既缺少可信速度历史又无法可靠搬移，节点可能停加约束。

在 15 m/s 的平台配置下，2、5、10、15 m/s 的合成运动均完成初始化和入图。静止时 0.20 s 内增加 1.5 m 的假测距仍被速率门控拒绝。100 ms 异步采样在 15 m/s 时对应约 1.5 m TAG 位移，算法用位移搬移处理；11 ms 候选时钟不确定度对应的单次测距最坏位置余量可达 0.165 m。50 ms 时间关联、120 ms 默认配对和实验时间标记保持原样。绝对 RF 固定偏移尚未纳入有效时钟保证。高速初始化仍须积累足够双站历元，走满 5 m 不一定立即锁定。

### 历史复现与验证

历史固定 yaw、平移和旧门控保存在 [2026-11-29 回放配置](../../config/experiments/uwb3_corridor_20261129.json)。旧 JSON 路径是兼容链接。回放默认使用主 YAML，历史数据显式传入 `--config`。

```bash
python3 -B tools/tunnel_1d/online_alignment_replay.py \
  --config config/experiments/uwb3_corridor_20261129.json \
  --bag /path/to/corridor_0.bag --graph /path/to/tunnel_scalar_graph \
  --out /tmp/uwb3-historical-replay
```

历史固定模式复现 3,704 帧、629 因子。原 22.18 m 数据的 P9 反向 5 m 初始化，三个版本均在 24.30 s、净位移 5.19 m 锁定。归档旧门控、场地包络、场地包络加动态速度门控分别添加 100、108、106 个因子，最长间隔分别为 5.00、2.20、3.40 s。P10 纵向绝对误差原始 LIVO 为 4.09 cm，三版融合分别为 22.59、14.10、8.50 cm，此处只有一个实测检查点。

现有自测只改变 YAML 的 `baseline_m`，对 10、22.18、50、100 m 合成场地均完成初始化并入图。50/100 m 在累计纵向误差超过 1 m 后仍可添加正常约束。合成测试验证软件与配置适配性，实测覆盖、站点视距、真实定位精度及绝对 RF 时间仍待现场核验。

### 长距离纠漂的已知限制

50 和 100 m 是基站间距。两条合成路线实际移动 32 和 45 m，注入漂移由 8.5 s 起随时间增长。对保存日志的逐边核算表明，每个四事件 UWB 因子只跨 0.20 s，典型行程 0.20 m，只看到 1.6 和 1.7 cm 的漂移增量。UWB 边模型标准差约 11.3 cm，LIVO 同跨度约 1.4 和 1.7 cm，边增益中位为 1.45% 和 2.00%。末端修正为 2.75 和 3.96 cm。

UWB 边只覆盖注入漂移时间的 49.8% 和 44.3%。两组候选均入图，最大 NIS 约 0.021 和 0.024，Huber 权重均为 1。超出末时刻 20 s 窗口的早期修正仍计入终值。主要限制是短跨度的小漂移信号、当前相对权重和增量图的覆盖缺口。合成有效测距没有加入随机测距噪声，约 11.3 cm 是送入图的模型标准差。此前 2 m/2 s 研究与绝对纵向里程锚定的适用边界见[交接文档](../../docs/handover/TUNNEL_1D_HANDOFF.md#当前本机冻结入口)。
