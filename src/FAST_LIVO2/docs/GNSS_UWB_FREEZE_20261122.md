# GNSS + UWB software freeze — 2026-11-22

This is a **simulation and ROS integration validated software baseline**, not a
real-UWB accuracy release or a certified automatic recovery system. The Git
repository is the catkin workspace root; this package is `src/FAST_LIVO2`.
The freeze starts from local `9190aa4f4f7257006b268052b6dee2d98b8164ee`;
it does not merge or replace remote `main`.

## Included behavior

- The existing FAST-LIVO2 raw odometry handoff supplies LIVO Between factors.
  GNSS PositionArmFactor and UwbRangeFactor share the existing GTSAM
  IncrementalFixedLagSmoother. Backend estimates do not overwrite frontend state/P.
- UWB3 parsing preserves CRC, identity/session/sequence, valid and failed attempts,
  device times and exact received bytes. TIM5 relative clock fitting does **not**
  establish the unknown absolute clock offset or certify FUSION_VALID.
- `/uwb/ranges -> UwbManager -> /uwb/backend_ranges -> RtkFixedLagBackend` uses
  existing validity/time checks, explicit accounting, sorted pending queues,
  duplicate protection, bounded waiting and per-anchor committed time ordering.
- Manager `/uwb/manager_status`, backend status/measurement logs and ROS
  `/diagnostics` separate ingress, factor acceptance, optimizer health and
  unconfirmed absolute credibility. Map-to-odom publishes same-stamp revisions;
  TF still retains its existing monotonic publication contract.
- Production UWB factors default **off**. SIMULATED admission defaults **false**
  in both Manager and backend. Experiment flags must be explicit; synthetic
  timestamps are never proof of real TIM5 synchronization.
- No Stage5 GNSS-only shadow controller, automatic anchor isolation, graph-copy
  recovery or output smoothing is promoted into this version. No factor math,
  NIS/Huber gates, noise, lever arms or real calibration is retuned for the freeze.

GNSS/adapter/time bridge/frontend dependencies already in the base commit are
part of the version, even where they do not appear in the new commit diff.
UWB3 Python modules, generated-message source schemas, tests and transport node
must be checked out together; rebuild messages before running Python tests.

## Validation evidence and limits

| Local stage | Completed scope |
|---|---|
| 1 | 78 offline UWB/LIVO Fixed-Lag experiments |
| 2 | 196 offline experiments, 16 ROS replays and 16 consistency checks |
| 3 | Production ingress/time-order fixes, asynchronous replay and causal output experiments |
| 4 | 41 ROS GNSS/UWB joint replays with independent simulated measurement noise |
| 5 | 63 ROS replays / 252 trajectories; bias/NLOS ablation and unsafe recovery counterexamples |
| Quality closeout | 8 fixed-order before/after pairs with identical states, online/final trajectories and range CSV; 3 asynchronous ROS replays with conserved messages and zero duplicate factors |

The controlled reference uses construction_seq2 LIVO geometry with injected
known drift. GNSS and UWB simulated errors use independent streams. This proves
software behavior under those assumptions, not independent real-world accuracy.
Unbiased UWB can reduce GNSS-outage drift; biased UWB can contaminate the active
graph and its marginalized prior so that returning normal GNSS is rejected.
Stopping new UWB factors does not necessarily remove historical contamination.
A coherent GNSS offset defeats the experimental GNSS-only candidate recovery:
there is **no generally validated safe automatic graph replacement**.

The preserved local reports are:

- `reports/uwb_simulation_20261122`
- `reports/uwb_ros_stage2_20261122`
- `reports/uwb_production_stage3_20261122`
- `reports/gnss_uwb_joint_stage4_20261122`
- `reports/gnss_uwb_conflict_stage5_20261122`
- `reports/localization_quality_freeze_20261122/REPORT.md`

These result directories, raw data, bags, TUM collections, compiled executables
and logs are deliberately **not included** in this commit. The table records
maintainer-local evidence; a fresh clone can reproduce the builds and small
self-tests below, not the full historical matrices without their external data
and harnesses. Existing unrelated local frontend/PCD, camera, competition-export,
site configuration and calibration work is excluded and left untouched.

## Quality interface

When the optimizing backend is enabled, its existing status timer publishes
`diagnostic_msgs/DiagnosticArray` on `/diagnostics`. Status names include the node
and backend status topic, with `/optimizer`, `/observations`, `/absolute_position`
suffixes. Fully disabled / UWB-ingress-only mode does not publish this interface.

- `NO_DETECTED_OBSERVATION_CONFLICT` means no detected conflict, not verified accuracy.
- `GNSS_UNAVAILABLE` covers unusable quality or stale measurement-time status.
- Fresh accepted anchor count and instantaneous ray geometry report insufficient
  or degenerate UWB support. Two ranges alone do not establish full 3D observability.
- Persistent position/NIS gate rejection reports a source-unknown GNSS/state
  conflict; historical UWB participation is evidence, not attribution of blame.
- `GNSS_RECEPTION_RESUMED_ABSOLUTE_UNCONFIRMED` does not clear prior conflict.
- `relocalization_requested=1` requests external confirmation only. There is no
  reset/control endpoint. `absolute_accuracy_verified=0` remains explicit.

Diagnostic-only freshness is GNSS 1s / accepted UWB 0.5s. Conflict requires at
least three consecutive gate rejections spanning at least 1s, with inter-event
spacing at most 1s. These rules **never gate measurements**. Conflict evidence
latches for the process lifetime; there is no trusted external-clear contract.
Multiple problems can coexist: consume the key/value evidence, not only the
single summary message. Status, factor decision and accepted timestamps are
measurement times; the sensor watermark and host raw arrival age are separate.
A paused ROS clock pauses the timer; consumers must detect stale diagnostic
messages themselves. Latched output is not an ongoing health guarantee.

`QUALITY_GRAPH_EPOCH` and `LOCALIZATION_QUALITY_TRANSITION` use existing logging;
record `/diagnostics` if file logging is disabled. Graph epoch changes are not
triggered by this observer. Fixed status, small NIS and a GNSS-only estimate are
not independent evidence of absolute correctness.

The existing, separately configured `gnss_reacquisition_en` defaults false. Some
historical dataset repair YAMLs enable it: it can bypass the absolute residual
check after consistency checks while retaining the NIS gate. It does not replace
the graph or establish trust. Record actual launch/YAML parameters; do not treat
historical experiment profiles as production defaults.

A known asynchronous boundary remains: the same biased range had NIS
9.035861406 (rejected) vs 8.962955688 (accepted) against the unchanged UWB gate 9.
A 6.6mm prefit change led to a large revision. Fixed-order quality regression
preserves the original result; unrelated callback orders are not bit-deterministic.

## Build and small software checks

Use Ubuntu 20.04 / ROS Noetic and a fresh terminal. Follow the repository's
[`docs/BUILD_AND_CAPTURE.md`](../../../docs/BUILD_AND_CAPTURE.md) for installed
Eigen/PCL/OpenCV/Boost, old non-templated Sophus and GTSAM 4.2 **with unstable**.
No SDK binaries are supplied. Do not mix GTSAM headers and libraries from
incompatible installations. Set `GTSAM_DIR` / `GTSAM_UNSTABLE_ROOT` when needed.

For the software-only fusion subset, from the workspace root:

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_WHITELIST_PACKAGES='fast_livo;gnss_comm;gnss_serial_driver;sensor_time_bridge;sensor_time_msgs;uwb_serial_driver;vikit_common;vikit_ros' \
  --make-args fastlivo_mapping uwb_transport_node rtk_fixed_lag_backend_node \
  rtk_fixed_lag_backend_self_test uwb_manager_self_test gnss_adapter_self_test \
  gnss_fusion_policy_self_test gnss_fault_injector_self_test
bash src/FAST_LIVO2/tools/fusion_freeze_self_test.sh "$PWD"
```

Backend self-test includes localization-quality evidence checks and factor
Jacobians. Python tests use synthetic packets/mocks/PTYs, not physical UWB.
The real-log acceptance test is explicitly skipped unless `UWB3_LOG_DIR` is set;
a skip is not hardware acceptance. The generic `uwb3_validation.launch` is an
opt-in capture tool, not a fusion deployment; its transport/backend defaults are
off. Do not run it as a software-only test or alongside another serial owner.

This subset avoids camera/Livox SDK build targets and the independently owned
FAST-Calib checkout. The inherited repository has a `src/FAST-Calib` gitlink
without a `.gitmodules` mapping: recursive submodule initialization is not a
supported reproduction step here. That unrelated repository is not copied,
modified or needed by the fusion subset. Existing license/release caveats in
`THIRD_PARTY_LICENSES.md` and `docs/RELEASE_READINESS.md` remain applicable; this
freeze does not certify licensing or change any component license.

## Before real-UWB fusion acceptance

Independently verify event timestamps, absolute offset, drift/wrap/restart and
latency; survey anchor coordinates/world alignment and both lever arms; calibrate
per-anchor bias and evaluate NLOS. Validate real rates, queue behavior and the
50ms association assumption under full sensor load. Use independent checkpoints
or reference data. Define an authorized, auditable external-confirmation and
coordinate-jump protocol before deploying any graph recovery. Output smoothing
must never be mistaken for recovered estimator accuracy.
