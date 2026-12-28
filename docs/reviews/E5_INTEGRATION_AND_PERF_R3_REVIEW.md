# E5　整机模块集成与第三轮全栈性能优化评审单

**2026-12-28　RDK X5 V1.0 原生 Release CTest **`26 / 26` 通过**（`17.15 sec`）；同会话 `4f24293` vs E5 Cortex-A55 实机 A/B：`HorizonEstimator` **`10.48 → 7.21 ms`**（**`−31.2%`**）、`SharpnessEvaluator`（NEON）**`1.32 → 1.17 ms`**（**`−11.7%`**）、`EisStabilizer` 位移估计 **`0.139 ms`** + `x_map` 裁切 **`0.944 ms`**；`pocket_app --demo --speed standard --horizon --eis` 实机 **`exit_rc=0`**（控制 **`248/248`、`99.81 Hz`、`>20 ms=0`**、`FrameLease 145/145`、`FD 78→78`）。**

---

## 1. X5 Cortex-A55 同会话 Before（`4f24293`）vs After（E5）A/B 对照

原始数据：[before_bench/summary.json](../../../outputs/edgevision-pocket/E5/before_bench/summary.json) · [after_bench/summary.json](../../../outputs/edgevision-pocket/E5/after_bench/summary.json) · [demo_e5/summary.json](../../../outputs/edgevision-pocket/E5/demo_e5/summary.json) · [ctest_e5.log](../../../outputs/edgevision-pocket/E5/ctest_e5.log)。

| 模块 / 指标（`640×360` Y 平面） | 优化前（`4f24293`） | **优化后（E5）** | 变化 | 精度 / 契约核验 |
|---|---:|---:|---|---|
| **`p6_horizon`（`HorizonEstimator`）** | `10,475.6 us`（`10.48 ms`） | **`7,206.08 us`（`7.21 ms`）** | **`−31.2%`** | `4/4` valid，`max_error_deg = 0.0504°`（零退化） |
| **`p7_focus`（NEON `SharpnessEvaluator`）** | `1,324.71 us`（`1.32 ms`） | **`1,169.38 us`（`1.17 ms`）** | **`−11.7%`** | `30/0/0/30`，`balanced_accuracy = 1.0` |
| **`p8_eis` 位移估计（`steady_clock`）** | `133.78 us`（粗粒度 `clock()`） | **`138.90 us`（`0.139 ms`）** | 精确计时口径 | `rms_reduction = 89.5%`，`0` 黑边，忽略主体 |
| **`p8_eis` `x_map` 裁切缩放（新增）** | — | **`944.50 us`（`0.94 ms`）** | 消除 ~23 万次除法 | `retain = 0.85/0.85`，`0` 黑边 |
| `p4_step` / `p4_ab` | `20/20` / `97.54%` | `20/20` / `97.54%` | 零退化 | `0` 碰限 / `0` 错选 / `0` 复活 |
| `p8_af` / `p8_gesture` | `20/20` / `20+20` | `20/20` / `20+20` | 零退化 | `BlockedNoActuator`、`0` 误触 |

---

## 2. 整机 `pocket_app --demo --speed standard --horizon --eis` X5 实机冒烟

| 指标 | 实测值 | 说明 |
|---|---|---|
| `exit_rc` / `crossing_hold` / `expired_hold` / `restart_observing` | **`0` / `true` / `true` / `true`** | 完整演示闭环通过 |
| 控制线程（100 Hz PTY） | **`248/248`（100%）**，`99.81 Hz`，`>20 ms = 0`，`missed = 0` | P50 `10.00 ms` / P95 `10.04 ms` / Max `10.12 ms` |
| `bpu_ms` / `postprocess_ms` / `orchestrator_ms` P50 | **`10.17 ms` / `2.32 ms` / `0.153 ms`** | `orchestrator` max `302 ms` 含演示主动 `210 ms` 停顿与抓拍 |
| `eis_ms` P50 / P95 | **`2.27 ms` / `2.33 ms`**（`retain = 0.85`） | 严格与云台解耦（`feeds_back_to_gimbal == false`） |
| **`horizon_ms` P50 / P95（并发负载）** | **`14.24 ms` / `15.49 ms`** | **`vision_fps = 21.73 FPS`**（`superseded = 17`）— 见下方工程结论 |
| 录像 / 抓拍 / 资源 | `encoded = 41`、`dropped = 0`、`shots = 1`、`FrameLease 145/145`、`FD 78→78` | `cpu = 72.08%`，`peak_rss = 37,584 KiB` |

> **实测工程结论（如实记录）**：`--horizon`（并发下 `14.24 ms`）与 `--eis`（`2.27 ms`）**全部同步**跑在单视觉线程时，会挤压 30 FPS 帧预算（`21.73 FPS`、`superseded=17`），但 100 Hz 控制线程完全不受影响（`248/248`、`>20 ms = 0`）。后续生产默认保持 `--horizon` / `--eis` 按需开启（或将地平线估计降频至 5–10 Hz / 移至旁路线程）。此外本轮演示场景为暗/低对比室内，故 `horizon_valid_frames=0`（正确触发弱纹理 fail-closed）。

---

## 3. 改动、`L4-high` 审计与环境说明

- **核心改动**：
  1. `src/quality/sharpness.cpp`：ARM64 NEON 8 像素精确整数向量化（与标量 100% 逐位一致）。
  2. `src/stabilization/horizon_estimator.{hpp,cpp}`：可复用零分配 `HorizonEstimator`、无分支滑窗、平方梯度预滤。
  3. `src/eis/eis_stabilizer.{hpp,cpp}`：预计算 `x_map`、`crop_and_resize_nv12`（UV 成对保护 + `uintptr_t` 重叠拒绝）、`steady_clock` + `avg_crop_us`。
  4. `src/tracking/byte_tracker.{hpp,cpp}`：稳态零堆分配 `Workspace`（`vector<uint8_t>` 替代 `vector<bool>`）。
  5. `src/app/pocket_app.cpp`、`src/app/vision_bench.cpp`、`CMakeLists.txt`：`FramePool` + 连续 `memcpy` 快路径，以及 `--calibration`、`--speed`、`--horizon`、`--eis` 整机集成。
- **`L4-high` 审计**：**`0 BLOCKER / 0 MAJOR / 1 MINOR`**，唯一 MINOR（`byte_tracker.cpp:287` C++17 结构化绑定 lambda 隐式捕获）已修复为显式 `ws_->assignment`。
- **GCC `std::optional` 误报说明**：X5 GCC `11.2.0` 与 Docker GCC `12.2.0` 在 `-O3` 下均对既存 `gate.hpp` 和 `gesture_record.cpp` 触发 `-Werror=maybe-uninitialized`（GCC PR104982）；本轮对比构建统一追加 `-Wno-maybe-uninitialized`，后续可独立清理 `std::optional` 成员布局。
- **X5 验证与清理**：Release 全量原生 CTest **`26 / 26` 通过**（`17.15 sec`）；`SSH_LINES:1`、`SSH_SHA:4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`、`CAM_SERVICE:active`、`TTYS1:FREE`、`TMP_AVAIL_MIB:6937`。

[返回路线图](../ROADMAP.md) · [E5 工单](../workorders/E5_FULL_INTEGRATION_AND_PERF_R3.md) · [排障索引](../debug/INDEX.md)
