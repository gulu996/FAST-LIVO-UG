# 隧道双站纵向位移实验

本入口读取重力对齐地图中的原始 LIO IMU 位姿及合成测距，在独立 GTSAM 标量图中估计沿线位置。适用水平直廊和带已测站点的水平折线。中心线按里程递增方向给出，允许设备停车和倒车。所有位置用米，时间用同一合成时钟的秒。程序没有 ROS 发布器、订阅器或串口接口。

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

图中唯一的 UWB 未知量是标量里程。输出位置为 p+g·u·(s−sᴸ)，高度和四元数直接沿用原记录。直段内 g=1。折线内角前后，g 依据到内顶点的里程距离及最近线段相对其他方向的距离优势，在 1 m 范围内平滑减为零。已有 suidao2 回放表明，离开弯道时增益变化可重新施加历史修正，即使没有新因子也可能产生跳变。分叉处还需相对实际支路检查横向偏移。需同时查看原始标量修正和实际输出修正。折线简单、水平且局部可明确投影；复杂岔道、坡道或跨角双站约束不在该入口的验证范围。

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
