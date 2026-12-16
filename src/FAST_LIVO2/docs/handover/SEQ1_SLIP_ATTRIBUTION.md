# Stadtgarten seq1 东向滑移归因与回归

> **后续版本说明（自 `f2a4d0c` 起）**：本报告保留 `a52276a` 原始实验记录。经 NTU-VIRAL `nya_01` 真实端到端验证，自提交 `f2a4d0c` 起，`/backend/livo_odom_raw/diagnostics` 中的 `visual_innovation_rejected` 仅保留作诊断上报，3D UWB 后端不再将其单独作为强制恢复标称权重的条件（仅 `is_degenerate`、`map_frozen`、`lio_hold_active` 触发 LIO 退化提权）。

2026-12-13，基线 `8e03ac32c1ac70fe524bdd8a6334a8e9c285cc0c`，工作树 `/home/gulu/catkin_ws_slip`。本机归档目录为 `/home/gulu/data/seq1_slip_8e03ac3`。原始包来自 `/media/gulu/一只沙糖桔/Dataset/ros1`。

## 先归因

先在基线上只加事件日志与纯 LIO 回放支持，保存 `diagnostic.patch` 和 `diagnostic.sha256`。两遍独立回放均使用 `rosbag play -r 1.0 --wait-for-subscribers`，同一处理区间，LiDAR/IMU 各收到 15,795/320,460 条。LIVO 另收齐 32,058 张图像。两次均为 15,786 帧 LIO 提交，拒帧和溢出均为 0。LIVO 的 `raw.tum` 与 `integration_p0_p1_20261213/stadtgarten_seq1_goafvv77` 逐字节一致，SHA-256 为 `b3ab50417f188dc68a2c244f5b931f532e6a2e1eed7638ea98fef2d827487844`。

| 模式 | 36 点 RMSE (m) | 前 17 点 (m) | 前 3 点拟合、余点 RMSE (m) | TS011→012 东向误差增量 (m) | TS013→014 | TS014→015 |
|---|---:|---:|---:|---:|---:|---:|
| 纯 LIO 对照 | 0.7540 | 0.2453 | 1.7008 | +0.888 | +0.058 | −0.038 |
| 原 LIVO | 22.3907 | 0.3736 | 35.8118 | +13.537 | +29.587 | +6.081 |
| 修复 LIVO | 0.7288 | 0.2942 | 1.8484 | −0.059 | +0.083 | −0.045 |

全点和前 17 点分别做刚体 SE(3) 拟合。步长误差使用前 17 点固定对齐后的相邻误差向量之差。由 `tools/replay_seq1_1x.py` 按 IMU 到测量基座杆臂 [−0.073, −0.023, −0.172] m 旋转补偿，最近样本匹配，要求覆盖全部检查点。真值只用于回放结束后的评分和分量投影。

### 逐帧证据

以原始 Raw 首帧为时间原点。780–950 s 内每组 LIVO 有 1,676 条扫描和 3,400 条图像事件，纯 LIO 有 1,676 条扫描。按事件先后计算 IMU 预测减上一提交状态，再算更新减预测。回滚图像的临时 IMU 区间保留在日志中且不计入总和。三轴速度闭合误差最大 1.21×10⁻¹⁵ m/s。以下是原 LIVO 的东向有符号和，传播含上一事件留下的速度。区间取左开右闭，离散事件位移和与最近检查点杆臂补偿后的步长口径不同。

| 区间 | 传播 / ICP / 视觉 Δp (m) | IMU / ICP / 视觉 Δv (m/s) | 视觉提交/尝试 | 对应数中位 | 点面绝对残差 P95 中位 (m) | 轴比最小值 | 弱轴与东向夹角余弦绝对值中位 |
|---|---|---|---:|---:|---:|---:|---:|
| TS011→012 | +0.162 / +0.741 / +0.554 | −6.467 / +2.580 / +3.933 | 166/905 | 1360 | 0.0847 | 0.0643 | 0.9873 |
| TS013→014 | +21.134 / +2.134 / −0.023 | −6.754 / +8.867 / −0.208 | 48/733 | 1115 | 0.1038 | 0.0993 | 0.9941 |
| TS014→015 | +4.466 / +1.196 / +0.173 | −10.587 / +7.044 / +1.673 | 84/619 | 1213 | 0.0790 | 0.1657 | 0.9882 |

819.041–819.441 s 的五次视觉提交分别用了 64、67、59、57、61 块，平均 NCC 为 0.072、0.029、−0.015、0.020、0.133。深度中位数从 1.96 m 下降到 1.40 m，曝光补偿后匹配时的图块 MSE 均值为 397–510，归一化 NIS 为 0.398–0.526。单次偏航修正同向增加 1.01°–1.43°，原有逐次迭代限幅与整帧 2° 上限都允许提交。随后约 0.51 s 的五次扫描给东向速度增加 0.945 m/s，同期 IMU 增量仅 +0.0002 m/s，视觉无提交。

| 时间 (s) | 原 LIVO 视觉提交 | 法向东向二阶矩中位 | ICP 累计东向 Δv，纯 LIO / 原 LIVO / 修复 (m/s) | 东向峰值速度绝对值，原 / 修复 (m/s) | 传播东移，原 / 修复 (m) |
|---|---:|---:|---|---|---|
| 820–825 | 0/100 | 0.0311 | +0.474 / +2.531 / +0.546 | 3.035 / 0.407 | +11.349 / −0.105 |
| 900–905 | 0/100 | 0.0855 | +0.068 / +2.154 / +0.111 | 4.528 / 0.350 | +17.845 / −0.069 |

证据支持视觉修正经共享状态和扫描历史影响后续 ICP，弱轴上的速度误差又被传播放大。纯 LIO 对照排除了同一输入下独立 LIO 必然滑移的解释。两段无视觉提交期仍强烈加速，视觉直接位移无法单独解释约 49 m 的累计偏移。没有逐对应物体标签，无法认定树叶、曝光或某一帧是唯一触发因素。修改后同五张图像的候选更新均被护栏回滚。全程历史也随之变化，不能将全部改善归功于单独五帧。

## 修复和诊断

- 复用 `vio/visual_update_guard_en`。在金字塔 EKF 完成后、路标更新和写图前，对每个检索通过的图块比较 IMU/LIO 先验与候选相机投影。只有先验 NCC 低于已有 `vio/ncc_threshold`（默认 0.4）且投影移动超过该搜索层的半图块半径，或低相关且投影失效，才记一票。超过半数冲突时以 `unsupported_visual_innovation` 走原回滚，恢复状态、协方差与帧位姿，并由 IMU 事务撤销临时传播和扫描历史。退化专用弱轴限幅路径保留原逻辑。
- 这里用 NCC 做整帧支持度检查，即使逐图块筛选 `ncc_en` 关闭也生效。没有新增参数。小幅更新、高相关多数和不同搜索尺度均有自测。LIO 的比值阈值、地图冻结规则、UWB NIS、Huber 及 FRAME7 契约保持原样。
- `/backend/livo_odom_raw/diagnostics` 的 `visual_innovation_rejected` 汇总两次扫描之间的冲突，在下一条扫描诊断上告警后清零。后端沿用已有因果查询和 0.5 s 超时，仅自适应加权模式消费。四份 `raw.bag` 的 37,570 条诊断逐帧核对，3,624 次该原因回滚均无状态增量并与上报吻合。
- 启用 `pcd_save/save_log_en` 时，`motion_events.csv` 记录各事件 IMU 和更新的三轴增量、提交后速度、法向散布矩阵 Σnnᵀ 上三角与垂直/水平分桶、光度 MSE 均值与 P90、深度 P10/P50/P90。无可用图块时写 0 和 NaN。按扫描号连接 `lio_degeneracy.csv` 和 `lio_frame_transaction.csv`，以图像相对时间连接 `visual_funnel.csv` 和 `visual_adaptive_covariance_relaxed.csv`。图块数是检索通过数，实际参与优化的标量像素数看 `measurement_dof`。

## 串行回归

构建 `fastlivo_mapping`、`rtk_fixed_lag_backend_node` 和测试时使用 `catkin_make -j1 -l1`。构建、测试、后端回放和各 ROS 包回放依次执行。四条修复版均为 `img_en=1`，采用 `config/rtk_slam_dataset/ours.yaml` 并显式开启与归档相同的 `lio_degeneracy/enable_state_intervention`。实测各序列退化、方向冲突、干预和冻结计数均为 0。除运行标识和输出路径，ROS 参数与对应对照相同。seq1 基线为本次复跑，其余基线来自 `/home/gulu/data/slip_1x_j4bg73zl/results.json` 的 on 组。

| RTK-SLAM | 匹配 | 全点 3D RMSE 原→修复 (m) | 前 3 点拟合余点 RMSE 原→修复 (m) | LIO 提交 | LIO 拒帧 / 溢出 | VIO 提交 / 尝试 | 新护栏回滚 |
|---|---:|---|---|---:|---|---|---:|
| stadtgarten_seq1 | 36/36 | 22.3907 → 0.7288 | 35.8118 → 1.8484 | 15786 | 0 / 0 | 9219 / 32039 | 1700 |
| stadtgarten_seq2 | 19/19 | 0.2784 → 0.2931 | 1.0761 → 1.3222 | 8633 | 0 / 0 | 5995 / 17514 | 984 |
| construction_seq1 | 16/16 | 0.2149 → 0.2140 | 0.8139 → 0.8578 | 7280 | 0 / 0 | 5581 / 14814 | 516 |
| construction_seq2 | 16/16 | 0.0789 → 0.0798 | 0.1961 → 0.1999 | 5871 | 0 / 0 | 4752 / 11975 | 424 |

所有同步区间内输入数量与包索引一致。stadtgarten_seq2 按原评测器在 IMU 结束处截到 875.990759 s，收齐 8,636 条雷达、175,191 条 IMU、17,519 张图像，覆盖 19 点。该序列全点增加 1.48 cm，TS012→013 水平误差从 0.1482 增至 0.1584 m。三条守护序列的留出结果均有上升，尤其是 stadtgarten_seq2。没有按单条序列再调门限。

12/12 通过，详情在 `tests/results.log` 和各同名日志。以下各项均带 `_self_test` 后缀。

- `imu_transaction`、`backend_odometry_commit`、`lio_plane_map`、`lio_update_transaction`、`vio_update_transaction`、`livo_scan_transaction`
- `lio_degeneracy`、`lio_motion_consistency`、`gnss_fusion_policy`、`rtk_fixed_lag_backend`、`uwb_manager`、`gnss_adapter`

NTU-VIRAL 使用原 `integration_p0_p1_20261213/run_ntu.sh` 的隔离副本，只替换工作树和输出目录。共同样本 3D RMSE 依序为 eee_01 0.174270、nya_01 0.084796、spms_01 0.249425、tnp_01 0.090995 m，均值 0.149872 m，全样本均值 0.147393 m，与原归档一致。缓存只有历史 Raw 与测距，验证无新诊断时的后端兼容性。新标志的接收、恢复由自测覆盖，带实时视觉标志的 NTU 端到端精度尚未测量。

## 本机复核

归档中 `lio`、`livo` 和 `fixed` 分别保存纯 LIO、原 LIVO、修复 LIVO。各自的 `stadtgarten_seq1/frames.csv` 和 `intervals.csv` 保存分解，`audit.csv` 保存检查点误差。离线脚本的时间窗只用于分析。以下命令在已构建的独立树上串行重测修复版，使用新的输出目录。

```bash
set -e
R=/home/gulu/data/seq1_slip_8e03ac3
export B=/media/gulu/一只沙糖桔/Dataset/ros1
tag=verify_$(date +%s)
bash "$R/run.sh" "$tag/stadtgarten_seq1" "$tag/stadtgarten_seq2" "$tag/construction_seq1" "$tag/construction_seq2"
source /opt/ros/noetic/setup.bash
/usr/bin/python3 -B "$R/seq1_budget.py" "$R/$tag/stadtgarten_seq1"
/usr/bin/python3 -B "$R/check_flags.py" "$R/$tag/"*
```
