# 隧道前后双站纵向 UWB 研究交接

**这是可离线执行的研究版本。** 当前最值得实测的是，目标隧道里的同一前后站对能否持续覆盖至少 2 m 或 2 s，以及车辆过岔口时使用的中心线切向是否与实际支路一致。真实设备定位精度仍待独立验证。

## 当前本机冻结入口

2026-12-07 本机技术审查以 `ae5ae499ee4b3b53e6df49f248fbf70670fc3e78` 为基线。冻结范围包括此后的统一配置、速度适配及本次交接文档，实际冻结提交记录在本机 `HANDOFF_CURRENT.md`。

双 UWB3 走廊现场统一使用 `config/mid360.yaml` 的 `uwb_tunnel_1d`。修改场地时按实测填写布局与 LOS，换安装时复核 TAG 杆臂与高度，车载时配置 TAG 速度上界、速度和加速度余量。从包目录执行 `bash tools/tunnel_1d/start_uwb3_experiment.sh corridor_parallel`，先按诊断静止，再沿两站连线的平行方向单向走约 5 m。历史变换与旧门控通过 `config/experiments/uwb3_corridor_20261129.json` 显式回放。实验保持 `TIME_UNVERIFIED`，生产 UWB 默认关闭。[配置、日志及 RViz](../../tools/tunnel_1d/README.md#本机现场操作) · [独立 UDP 说明](../../tools/udp_report/README.md)

已有证据覆盖 10、22.18、50、100 m 基站间距与 2、5、10、15 m/s 合成运动、异常拒绝和掉测恢复。LIVO/VIO 保护参数经只读审查，历史固定模式仍为 3,704 帧、629 条因子。LIO/VIO 与三维后端代码保持原版本。真实车载与生产 UWB 时钟尚待验证。

50/100 m 的逐边账本解释了小幅修正。0.20 s 的一条边只有约 1.6/1.7 cm 漂移信号，UWB 边模型标准差约 11.3 cm，典型增益约 1.45%/2.00%。未覆盖的时间区间没有相对 UWB 校正，较早的校正仍通过边缘化先验传播。2 m/2 s 可在有连续双站覆盖时作为研究对照。绝对里程锚定可以提供跨缺口的位置参考，需要独立核实 RF 时间、场地几何和共模异常。完整数值、保存输入与待冻结清单位于 `$HOME/fast_livo_ug_artifacts/uwb_tunnel_freeze_review_20261207_A0ryUmHa/`。

## 从什么版本开始

Git 根目录为 catkin 工作区，本文位于 `src/FAST_LIVO2/docs/handover/`。分支 `feat/tunnel-1d-offline-20261128` 基于已冻结的 `34d04cabf83dd96a2082893377364810f064c2d0`（标签 `gnss-uwb-sim-validated-20261122`）。FRAME7 安全前置提交为 `db9eb3c80e50315d3c5519c31beef023259b3bbf`，离线标量图初版为 `32f1b9321d900eb217ee76a3c54cfcf80fa0f542`。在检出目录运行 `git rev-parse HEAD` 可获该检出的精确版本。

| 入口 | 输入、约束与输出 |
|---|---|
| 生产 `range_3d`（默认模式） | FAST-LIVO2 输出 LiDAR–IMU–Vision 里程计。原 GTSAM 固定滞后 Pose3 后端联合使用 LIVO BetweenFactor、GNSS PositionArmFactor、三维斜距 UwbRangeFactor。UWB 接收链为 `/uwb/ranges → UwbManager → /uwb/backend_ranges → RtkFixedLagBackend`。生产 UWB 因子默认关闭。 |
| Git 内的离线 `tunnel_1d` | 从文件读取纯 LIO 位姿和合成测距，在独立 CPU GTSAM IncrementalFixedLagSmoother 中优化标量里程 s。模式防误用逻辑在生产配置误选 `tunnel_1d` 时关闭 Pose3 UWB 因子。原 GNSS 开关独立生效。研究程序输出文件。 |
| 可配置基线 | `feat/p1-tunnel1d-long-baseline` 从统一分支 `8e03ac3` 切出，包含 `1425072`。现场使用 `uwb_tunnel_1d.baseline.mode`，文件回放使用 `tunnel.baseline.mode`。默认 `short_baseline`，可选 `long_baseline_dist`、`long_baseline_time`。生产 Pose3 路径保持独立。 |

[生产软件冻结说明](../GNSS_UWB_FREEZE_20261122.md) · [研究工具与输入合同](../../tools/tunnel_1d/README.md) · [独立合成配置](../../config/experiments/tunnel_1d_synthetic.yaml)

## 一条测距怎样进入研究图

按照 LIO 预测 TAG 位置在已测中心线上选择前方与后方相邻两站。每个历元要求两站的身份、会话、时间、LOS 区域、测距及信号质量和径向方向均合格。用 TAG 杆臂与基站的横向、高度偏移把各站三维斜距反解为带符号的纵向投影。两个历元、四个有效事件给出位移 Δs_UWB，标量因子残差为 `(s_j − s_i) − Δs_UWB`。事件在同一图内最多消费一次。切换、停车、倒车与失站均有自测；前进 A/B→B/C 和反向切换只影响后续候选。已有因子按 20 s lag 正常退出。

旧输出在程序所选直段上沿切向修正，高度与姿态沿用 LIO。分叉时，程序选定切向可能与真实支路不同，沿选定切向的修正会在真实支路产生横向分量；重新施加历史偏移也可能引起跳变。当前实现仅有相对纵向增量，没有真实绝对里程锚定或已验证的在线自动恢复。

## 实验依据与结论

`suidao2_resized.bag` 提供了真实 LiDAR–IMU 运动，整段纯 LIO 为 354.5 s、3,546 个节点，含折返。该 bag 缺少真实 UWB 和独立轨迹真值。所有下表数据均为从最终输出 XYZ 计算的人工注入纵向漂移恢复误差。四站异步轮询总共 10 Hz，表中单位 m，固定种子 0–19。

| 冻结输入 | LIO-only | 原短基线 | 暂存短基线 | 2 s 长基线 | 2 m 长基线 |
|---|---:|---:|---:|---:|---:|
| 合成 93% 成功率 | 0.6434 | 0.6534 | 0.6322 | 0.5641 | 0.5478 |
| 按其他室内实录的分站概率生成测距 | 0.6434 | 0.6492 | 0.6575 | 0.6399 | 0.6406 |

2 m 在 93% 组中 19/20 胜过 LIO-only，在经验概率组只有 4 胜、13 平、3 负，每程平均 0.35 条因子。后者的首要瓶颈是连续双站覆盖。原输出在弯道可重新施加历史纵向修正，限速恢复试验又可能增大相对实际支路的横向偏移。双站共同错误及隐性时变 NLOS 都有接受反例。2 m/2 s 保留作研究候选。

## 长基线与弯道回归

2026-12-13 复测。采用默认 `fallback: coast`、`output: auto`，长边自动使用平滑输出。使用归档的 93% 组输入及独立的 90° 弯道往返夹具。纵向误差为最终 XY 减参考 XY 后投影到参考切向。附加偏移为输出 XY 减原始 LIO XY，横向跳变取其相邻差在当前参考法向的绝对最大值。此处弯道评分与原 `self_test.py` 的最近投影里程评分分开报告。因子数和 RMSE 按种子取均值，横向量取全体帧峰值，胜场要求严格低于同输入 LIO-only。

| 输入 | 模式 | 纵向 RMSE (m) | 入图因子 | 胜场 | 最大横向跳变 (mm) | 最大横向偏移 (mm) |
|---|---|---:|---:|---:|---:|---:|
| suidao2 | LIO-only | 0.6434 | 0 | — | 0 | 0 |
| suidao2 | 短边 | 0.6534 | 210.55 | 11/20 | 64.49 | 512.38 |
| suidao2 | 2 m | 0.5742 | 37.20 | 19/20 | 2.65 | 17.46 |
| suidao2 | 2 s | 0.5856 | 53.00 | 18/20 | 2.81 | 18.40 |
| 弯道 | LIO-only | 0.5463 | 0 | — | 0 | 0 |
| 弯道 | 短边 | 0.5042 | 503 | 1/1 | 4.38 | 23.94 |
| 弯道 | 2 m | 0.4582 | 19 | 1/1 | <0.001 | <0.001 |
| 弯道 | 2 s | 0.4279 | 47 | 1/1 | <0.001 | <0.001 |

同图使用 `output: legacy` 复现 suidao2 的 2 m / 2 s 纵向 RMSE 0.5478 / 0.5641 m，最大横向跳变 85.12 / 80.23 mm。两组长边端点、四事件身份、位移和标准差均与原归档脚本重建的结果一致。平滑映射牺牲部分纵向修正，减轻了过弯横向跳变。2 m 无新边时最大附加水平单步由 179.62 降至 25.75 mm。默认短边历史固定变换仍为 3,704 帧、629 因子。折线分支歧义时仅保护输出，真实路口辨识和低覆盖场地效果待测。[配置与完整复测命令](../../tools/tunnel_1d/README.md#选择因子跨度)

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

本机先读 `$HOME/fast_livo_ug_artifacts/HANDOFF_CURRENT.md`。历史索引在 `$HOME/fast_livo_ug_artifacts/TUNNEL_1D_HANDOVER_20261128/`。其中 `REPORT_INDEX.csv` 给出数据来源、版本和证据等级，`REPRODUCE.md` 给出冻结输入、校验和与命令。历史长基线档案为 `$HOME/fast_livo_ug_artifacts/suidao2_long_baseline_20261128_buack92O/REPORT.md`。
