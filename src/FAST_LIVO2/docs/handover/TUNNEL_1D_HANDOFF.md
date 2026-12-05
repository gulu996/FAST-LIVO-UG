# 隧道前后双站纵向 UWB 研究交接

**这是可离线执行的研究版本。** 当前最值得实测的是，目标隧道里的同一前后站对能否持续覆盖至少 2 m 或 2 s，以及车辆过岔口时使用的中心线切向是否与实际支路一致。真实设备定位精度仍待独立验证。

## 当前本机冻结入口

22.18 m 直走廊双 UWB3 使用 `tools/tunnel_1d/uwb3_corridor_experiment.json` 作为本机配置模板。现场显式执行 `bash tools/tunnel_1d/start_uwb3_experiment.sh corridor_parallel`，需要变更标高或站点时提供核过的配置副本作为第二个参数。先按诊断静止，再沿两站连线的平行方向单向走约 5 m。配置路径、回放模式、日志和 RViz 见[当前操作说明](../../tools/tunnel_1d/README.md#本机现场操作)。新模式保持 `TIME_UNVERIFIED`；生产 UWB 默认关闭。室内 UDP 可独立选择原始 LIVO 或实验输出，用固定的虚拟经纬高和变化的相对坐标。[UDP 操作说明](../../tools/udp_report/README.md)

## 从什么版本开始

Git 根目录为 catkin 工作区，本文位于 `src/FAST_LIVO2/docs/handover/`。分支 `feat/tunnel-1d-offline-20261128` 基于已冻结的 `34d04cabf83dd96a2082893377364810f064c2d0`（标签 `gnss-uwb-sim-validated-20261122`）。FRAME7 安全前置提交为 `db9eb3c80e50315d3c5519c31beef023259b3bbf`，离线标量图初版为 `32f1b9321d900eb217ee76a3c54cfcf80fa0f542`。在检出目录运行 `git rev-parse HEAD` 可获该检出的精确版本。

| 入口 | 输入、约束与输出 |
|---|---|
| 生产 `range_3d`（默认模式） | FAST-LIVO2 输出 LiDAR–IMU–Vision 里程计。原 GTSAM 固定滞后 Pose3 后端联合使用 LIVO BetweenFactor、GNSS PositionArmFactor、三维斜距 UwbRangeFactor。UWB 接收链为 `/uwb/ranges → UwbManager → /uwb/backend_ranges → RtkFixedLagBackend`。生产 UWB 因子默认关闭。 |
| Git 内的离线 `tunnel_1d` | 从文件读取纯 LIO 位姿和合成测距，在独立 CPU GTSAM IncrementalFixedLagSmoother 中优化标量里程 s。模式防误用逻辑在生产配置误选 `tunnel_1d` 时关闭 Pose3 UWB 因子。原 GNSS 开关独立生效。研究程序输出文件。 |
| 本机论文实验变体 | 双站历元暂存、弯道输出试验以及 2/5/10 s、2/5/10 m 长基线选择器保存在对应的仓库外实验归档。复现长基线需要归档的选择器、两份上游归档、原始事件和相同的图求解器。Git 中的短基线入口没有可切换为 2 m 长基线的生产参数。 |

[生产软件冻结说明](../GNSS_UWB_FREEZE_20261122.md) · [研究工具与输入合同](../../tools/tunnel_1d/README.md) · [独立合成配置](../../config/experiments/tunnel_1d_synthetic.yaml)

## 一条测距怎样进入研究图

按照 LIO 预测 TAG 位置在已测中心线上选择前方与后方相邻两站。每个历元要求两站的身份、会话、时间、LOS 区域、测距及信号质量和径向方向均合格。用 TAG 杆臂与基站的横向、高度偏移把各站三维斜距反解为带符号的纵向投影。两个历元、四个有效事件给出位移 Δs_UWB，标量因子残差为 `(s_j − s_i) − Δs_UWB`。事件在同一图内最多消费一次。切换、停车、倒车与失站均有自测；前进 A/B→B/C 和反向切换只影响后续候选。已有因子按 20 s lag 正常退出。

输出在程序所选直段上沿切向修正，高度与姿态沿用 LIO。分叉时，程序选定切向可能与真实支路不同，沿选定切向的修正会在真实支路产生横向分量；重新施加历史偏移也可能引起跳变。当前实现仅有相对纵向增量，没有真实绝对里程锚定或已验证的在线自动恢复。

## 实验依据与结论

`suidao2_resized.bag` 提供了真实 LiDAR–IMU 运动，整段纯 LIO 为 354.5 s、3,546 个节点，含折返。该 bag 缺少真实 UWB 和独立轨迹真值。所有下表数据均为从最终输出 XYZ 计算的人工注入纵向漂移恢复误差。四站异步轮询总共 10 Hz，表中单位 m，固定种子 0–19。

| 冻结输入 | LIO-only | 原短基线 | 暂存短基线 | 2 s 长基线 | 2 m 长基线 |
|---|---:|---:|---:|---:|---:|
| 合成 93% 成功率 | 0.6434 | 0.6534 | 0.6322 | 0.5641 | 0.5478 |
| 按其他室内实录的分站概率生成测距 | 0.6434 | 0.6492 | 0.6575 | 0.6399 | 0.6406 |

2 m 在 93% 组中 19/20 胜过 LIO-only，在经验概率组只有 4 胜、13 平、3 负，每程平均 0.35 条因子。后者的首要瓶颈是连续双站覆盖。原输出在弯道可重新施加历史纵向修正，限速恢复试验又可能增大相对实际支路的横向偏移。双站共同错误及隐性时变 NLOS 都有接受反例。2 m/2 s 保留作研究候选。

## 运行一个干净的基础回归

在 Ubuntu 20.04、ROS1 Noetic 中使用与系统 GTSAM 匹配的 gtsam_unstable、NumPy、PyYAML 和 ROS tf。以下命令从 FAST_LIVO2 包目录执行，结果写到独立临时目录。该 CPU 测试无需 ROS master、GPU 或硬件。

```bash
source /opt/ros/noetic/setup.bash
root=$(mktemp -d /tmp/tunnel-handoff-XXXXXXXX)
cmake -S tools/tunnel_1d -B "$root/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HOME/.local/gtsam-unstable-root/usr/local"
cmake --build "$root/build" --target tunnel_scalar_graph -j2
"$root/build/tunnel_scalar_graph" --self-test
python3 -B tools/tunnel_1d/self_test.py --graph "$root/build/tunnel_scalar_graph" --out "$root/suite"
```

原 3D 后端、Manager 和可选 UWB3 bag 工具的构建需要已生成的工作区消息。离线 bag 入口只读原始 Manager 话题，真实 UWB3 时钟、站点、杆臂与 LOS 证据需经过人工核验。该路径的已验证硬件消息范围为拒绝合同回归。完整实机正例和真实隧道精度仍待验收。[详细命令和诊断文件](../../tools/tunnel_1d/README.md)

## 新接手者下一步

1. 优先在目标隧道记录前后两站独立 LOS、有效轮询、双站连续成功时长/里程和缺口。保留无效尝试及原始身份。
2. 为弯道与分叉独立标记真实支路和切向，同时检查无新因子的跳变及相对真实支路的横向误差。
3. 用共同硬件事件确认 FRAME7 的物理测量时间及固定偏移，独立复核 IMU→TAG 安装方向、基站坐标与高度。已见 P3→ID3 米级偏长、站偏跨点不稳；需要独立控制点、保留检查点与可追溯的门控证据。
4. 条件具备后再做真实 2 m/2 s 离线对照及隔离影子融合。保留生产 FRAME7 的 Manager/Backend 双层拒绝、生产 UWB 默认关闭及模拟来源隔离。禁止把接收时刻写成 RF 测量时间、伪造 FUSION_VALID、放宽 NIS/Huber 或使用检查点反调标定。

本机先读 `$HOME/fast_livo_ug_artifacts/TUNNEL_1D_HANDOVER_20261128/START_HERE.md`。同目录 `REPORT_READING_GUIDE.md` 提供按问题阅读的章节，`REPORT_INDEX.csv` 给出真实路径、数据来源、版本与证据等级，`REPRODUCE.md` 给出冻结输入、校验和与命令。最新完整档案为 `$HOME/fast_livo_ug_artifacts/suidao2_long_baseline_20261128_buack92O/REPORT.md`。本机 `$HOME/fast_livo_ug_artifacts/HANDOFF_CURRENT.md` 保存最终提交和远端核验结果。这些大型归档保存在采集工作站。
