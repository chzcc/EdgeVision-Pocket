# D3（整机单进程 `pocket_app` + P5-C 录像开关 A/B + X5 20/20 三门禁）评审

> **2026-12-28 · RDK X5 V1.0 实机（经 `codex-lb` 协作 · 全程零 `/dev/ttyS1` 访问、零真实云台运动、未重启板卡）**

## 1. 架构收敛（`1bbcb66`）

- 将 `ModeManager`、`ByteTracker`、`SubjectSelector`、`FramingAnchor`、`SharpnessEvaluator`、`CameraModel`、`VisualServo`、`Gate`、`SnapshotController` 收敛为跨平台 `PocketOrchestrator`（静态库 `pocket_app_core`，CTest #20 `test_pocket_orchestrator`），并通过 `events.jsonl` 记录每帧完整决策链路（`session_id`、`frame_id`、`mono_ns`、`epoch`、`mode`、`subject_state`、`servo_status`、`gate_rates`、`recording_active`、`shot_status`、`shot_file`、`reason`）。
- 板端 `pocket_app` 单进程串联 `X5Camera (640×360 + 1920×1080)`、`LatestSlot`、`BpuYoloDetector`、`PocketOrchestrator`、`VpuRecorder` 与真实 Linux **`timerfd + epoll + openpty()` 100 Hz PTY 控制环**（模拟 XF-A5 对端线程，绝不打开 `/dev/ttyS1`）。

## 2. 3 轮 `--demo` 与 P5-C 录像开关 A/B（3+3×60 s）实测

证据目录：[x5-board-media.log](../../../outputs/edgevision-pocket/D3/20261228T041711374Z/x5-board-media.log)（注：每轮 `verify_board.py` 审计 `traceability.json`、`lifecycle.csv`、`ffmpeg` 与 `ffprobe` 后立即清理大型媒体文件）

| 轮次 | `passed` | 控制收发 / 应答率 | 发送频率 (Hz) | `>20 ms` / 漏 tick | P95 / Max (ms) | 视觉 FPS | `ffmpeg` 解码错误 |
| :--- | :---: | :---: | ---: | :---: | :---: | ---: | :---: |
| `demo-1` | `true` | `265/265` (`100%`) | `99.92` | `0 / 0` | `10.043 / 10.076` | `20.361` | `0` |
| `demo-2` | `true` | `261/261` (`100%`) | `99.77` | `0 / 0` | `10.045 / 10.077` | `20.643` | `0` |
| `demo-3` | `true` | `264/264` (`100%`) | `99.71` | `0 / 0` | `10.051 / 10.079` | `20.396` | `0` |
| `ab-off-1` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.035 / 11.290` | `30.017` | — |
| `ab-on-1` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.032 / 10.199` | `30.017` | `0` |
| `ab-off-2` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.031 / 11.973` | `30.017` | — |
| `ab-on-2` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.034 / 11.042` | `30.017` | `0` |
| `ab-off-3` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.028 / 10.372` | `30.017` | — |
| `ab-on-3` | `true` | `6,000/6,000` (`100%`) | `100.00` | `0 / 0` | `10.035 / 10.128` | `30.017` | `0` |

- **结论**：开启 1080p VPU H.264 硬编码录像后，100 Hz 控制环 **36,000/36,000** 全有效、`>20 ms` 与漏 tick 均为 **`0`**、P95 稳定在 **`10.032–10.035 ms`**、视觉保持 **`30.017 FPS`**、3 轮录像全部 **`0` 解码错误**，相比 OFF 组无退化。

## 3. `L4-high` 只读审计、加固与复验

- **`L4-high` 审计结论**：**`NO_BLOCKER`**（发现 2 个 `[MAJOR]` 与 1 个 `[MINOR]`）。
- **已落地加固（`1bbcb66`）**：
  1. `[MAJOR]` `src/app/pocket_orchestrator.{hpp,cpp}`：将 `pending_selection_` 与 `selection_ns_` 纳入 `gate_mutex_` 并在 `revoke_gate_locked()` 中清空，杜绝漏 tick 或撤销后旧选择跨 epoch 重新武装；
  2. `[MAJOR]` `src/app/pocket_app.cpp`：新增 `unmatched_streak`，连续 20 次无配对帧主动报错退出以唤醒 `latest.take(pair)`，防止双流持续错帧时无法响应停机；
  3. `CMakeLists.txt`：对 `POCKET_SANITIZER STREQUAL "thread"` 下的 `pocket_orchestrator` 设置 `TIMEOUT 60`（预防 X5 Debug `-O0` TSan 瞬时竞争超时）；
  4. `[MINOR]` 记录备忘：当前 `tick()` 在 `gate_mutex_` 持锁下调用非阻塞 `transmit` 回调（PTY 路径不重入，后续接入真实外部回调时保持非阻塞契约）。
- **加固后冒烟**：X5 `pocket_app --demo`（[audit-fix-smoke](../../../outputs/edgevision-pocket/D3/20261228T041711374Z/audit-fix-smoke/demo/summary.json)）→ **`exit_rc=0`、`264/264`（`100%`）、`over_20_ms=0`、`P95=10.046 ms`、`encoded=41`、`shots=1`、`crossing_hold=true`、`expired_hold=true`、`restart_observing=true`、`leases=155/155`、`steady_fd 78→78`**。

## 4. Docker 与 X5 原生三门禁 **20/20**

- **Docker（`POCKET_ENABLE_X5_SDK=OFF`）**：`host none` 与 `host address` 均 **20/20 通过**（`build-asan 5.17 s`）。
- **X5 原生三门禁（[preflight/20261228T045638Z-x5-20of20](../../../outputs/edgevision-pocket/preflight/20261228T045638Z-x5-20of20/summary.json)）**：

| 构建配置 | 退出码 | CTest 结果 | 耗时 / 关键说明 |
| :--- | ---: | :--- | :--- |
| `x5 none`（Release） | `0` | **20/20** | `Total=5.81 s`，`pocket_orchestrator=0.05 s` |
| `x5 address`（ASan/LSan） | `0` | **20/20** | `Total=164.68 s`，`pocket_orchestrator=5.88 s`，0 ASan/LSan 报错 |
| `x5 thread`（Full TSan） | `0` | **20/20** | `Total=11.34 s`，`pocket_orchestrator=1.82 s`，**0 数据竞争** |

## 5. 局限与安全清理

- **待完成实物项**：`A3` 偏航点动（需用户开启外部同步录像后执行 ~20 s 实动）、`B2` 实物棋盘格标定、真实云台角速度与手持增稳评测（P6-A/P6-C）及 30 分钟真机/2 小时模拟长稳（P7-C）。
- **清理核查**：全程零 `/dev/ttyS1` 访问、零云台运动；X5 残留进程 `NONE`，残留 `/tmp/evp-*` / `/tmp/pocket-*` / `/home/sunrise/evp-*` `NONE`，`cam-service.service: active`，`/dev/ttyS1: free`；`~/.ssh/authorized_keys` 恢复基线 `1` 行、SHA-256 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`；本地临时私钥已删除。
