# E6　地平线行主序 NEON 实时化、严格零警告编译与 Live Studio v3 同步评审单

**2026-12-28　Docker GCC `12.2.0` 与 RDK X5 GCC `11.2.0` 移除 `-Wno-maybe-uninitialized` 后实现全项目 C++ 严格 `-O3 -Wall -Wextra -Werror` 零警告零错误编译；X5 原生 Release CTest **`26 / 26` 通过**（`17.11 sec`）；`HorizonEstimator` 升级行主序 ARM64 NEON 垂直滑窗后，X5 `1.2 GHz` 单算子耗时由 E5 `7.21 ms` 降至 **`4.83 ms`**（**`−33.0%`**，较 `4f24293` `10.48 ms` 降 **`−53.9%`**），`pocket_app --demo --horizon --eis` 同口径 `horizon_ms` P50 由 `14.24 ms` 降至 **`9.52 ms`**（**`−33.1%`**）、`eis_ms` P50 由 `2.27 ms` 降至 **`1.66 ms`**（**`−27.1%`**）；Live Studio v3 看板已同步至 E3–E6 实测数据（Python `unittest` `89` 项通过）。**

---

## 1. 严格零抑制编译与多端测试证明

原始日志：[ctest_e6.log](../../../outputs/edgevision-pocket/E6/ctest_e6.log) · [cmake_build.log](../../../outputs/edgevision-pocket/E6/cmake_build.log) · [cmake_build_r2.log](../../../outputs/edgevision-pocket/E6/cmake_build_r2.log)。

| 验证项 | 环境 | 结果 | 备注 |
|---|---|---|---|
| 严格 Release 编译（无 `-Wno-maybe-uninitialized`） | Docker GCC `12.2.0`（x86_64） | **0 警告 / 0 错误** | 清理 `gate.hpp` 与 `gesture_record.{hpp,cpp}` 私有 `std::optional`（GCC PR104982） |
| 严格 Release 编译（无 `-Wno-maybe-uninitialized`） | RDK X5 GCC `11.2.0`（aarch64） | **项目 C++ 0 警告 / 0 错误** | 仅第三方 `/app/multimedia_samples/vp_sensors/vp_sensors.c` 存在 13 条既有 C `-Wunused-result`（`fread`）警告 |
| X5 原生全量 CTest | RDK X5 Release | **`26 / 26` 通过**（`17.11 sec`） | 含 `p7b_bench_smoke` 与新增 `L4-high` 双边界回归测试 |
| Docker Debug ASan/LSan | Docker GCC `12.2.0` | **`9 / 9` 通过**（`1.23 sec`） | `horizon_and_focus`、`p8_extensions`、`gate`、`calibration_and_p4`、`composition_quality`、`pocket_orchestrator`、`yolo_postprocess`、`tracker_identity`、`track_eval`，零泄漏/零越界 |
| Docker Release CTest | Docker GCC `12.2.0` | `25 / 26`（已知 WSL2 抖动） | `#10 p7b_bench_smoke` 连续负载偶发失败；独立复跑 `pocket_p7b_bench --mode faults --trials 2` 为 **`12/12`、`post_revoke_nonzero=0`** |
| Host Python 单元测试 | Windows Python `3.11` | **`89` 项通过**（`11` skipped） | 含 Studio v3 27 项矩阵、7 张卡片与 6 项工程追问断言 |

---

## 2. RDK X5 `pocket_p_bench --all` 跨版本 A/B 对照

原始数据：[E5 after_bench](../../../outputs/edgevision-pocket/E5/after_bench/summary.json) · [E6 bench_cold](../../../outputs/edgevision-pocket/E6/bench_cold/summary.json) · [E6 bench_warm](../../../outputs/edgevision-pocket/E6/bench_warm/summary.json) · 频率日志：`freq_cold_{before,after}.txt`、`freq_warm_{before,after}.txt`（`governor = schedutil`）。

| 模块 / 指标（`640×360` Y 平面） | `4f24293` | E5 | **E6 cold（`1.5→1.2 GHz`）** | **E6 warm（`1.2→1.2 GHz`）** | E6 warm 变化 | 精度 / 契约 |
|---|---:|---:|---:|---:|---|---|
| **`p6_horizon`（`HorizonEstimator`）** | `10,475.6 us` | `7,206.08 us` | **`4,843.16 us`** | **`4,829.38 us`** | **较 E5 `−33.0%` / 较基线 `−53.9%`** | `4/4` valid，`max_error_deg = 0.0503894°` |
| **`p7_focus`（NEON `SharpnessEvaluator`）** | `1,324.71 us` | `1,169.38 us` | `1,169.74 us` | `1,169.74 us` | 持平（零退化） | `30/0/0/30`，`balanced_accuracy = 1.0` |
| **`p8_eis` 位移估计（`steady_clock`）** | — | `138.90 us` | `139.296 us` | `138.612 us` | 持平（`−0.2%`） | `rms_reduction = 89.495%`，`0` 黑边，忽略主体 |
| **`p8_eis` 裁切缩放（栈上 `x_map`）** | — | `944.50 us` | `1,256.99 us` | `1,257.58 us` | `+313.08 us`（如实记录） | `retain = 0.85/0.85`，`0` 黑边，稳态零堆分配 |
| `p4_step` / `p4_ab` / `p8_af` / `p8_gesture` | 通过 | 通过 | 通过 | 通过 | 零退化 | `passed = true` |

> 宿主机（x86_64 Docker Release，非 NEON 标量路径）`p6_horizon` 亦由 `714.0 us` 降至 **`281.41 us`**（**`−60.6%`**，`max_error_deg = 0.0503894°`）。`p8_eis.avg_crop_us` 在 X5 单独基准中较 E5 增加 `313 us`（可能与 GCC 11.2.0 栈上 `std::array<int, 2048>` vs 堆指针向量化代码生成或 E5 未采样频率有关），但在下方整机 `pocket_app --demo` 同口径测试中 `eis_ms` P50 反而由 `2.27 ms` 降至 **`1.66 ms`**。

---

## 3. 整机 `pocket_app --demo --speed standard --horizon --eis` X5 对照

原始数据：[E5 demo_e5](../../../outputs/edgevision-pocket/E5/demo_e5/summary.json) · [E6 demo_stride1](../../../outputs/edgevision-pocket/E6/demo_stride1/summary.json) · [E6 demo_stride3](../../../outputs/edgevision-pocket/E6/demo_stride3/summary.json)。

| 指标 | E5（`stride=1`） | **E6 `demo_stride1`（同口径）** | **E6 `demo_stride3`（默认）** |
|---|---:|---:|---:|
| `exit_rc` / `crossing_hold` / `expired_hold` / `restart_observing` | `0 / true / true / true` | **`0 / true / true / true`** | **`0 / true / true / true`** |
| 窗口时长 / 视觉帧数 / `vision_fps` | `— / — / 21.73` | `2.6231 s / 54 / 20.5863` | `2.54725 s / 54 / 21.1994` |
| CPU 频率（前 → 后，`schedutil`） | 未采样 | `1200 → 600 MHz` | `1200 → 600 MHz` |
| `horizon_stride` / 评估帧数 | `1` / 全帧 | `1 / 54` | **`3 / 18`** |
| **`horizon_ms` P50 / P95** | `14.24 / 15.49 ms` | **`9.5208 / 18.6768 ms`（P50 `−33.1%`）** | `18.7053 / 22.5792 ms` |
| **`eis_ms` P50 / P95** | `2.27 / 2.33 ms` | **`1.6551 / 3.2304 ms`（P50 `−27.1%`）** | `3.2284 / 3.3457 ms` |
| `bpu_ms` / `postprocess_ms` P50 | `10.17 / 2.32 ms` | `10.5504 / 4.2926 ms` | `13.7265 / 4.3572 ms` |
| `orchestrator_ms` P50 / Max | `0.153 / 302 ms` | `0.2466 / 418.921 ms` | `0.2502 / 359.295 ms` |
| 100 Hz PTY 控制（应答 / `>20 ms` / `missed`） | `248/248 / 0 / 0` | **`262/262 / 0 / 0`**（P95 `10.0414 ms`） | **`254/254 / 0 / 0`**（P95 `10.0424 ms`） |
| 录像 / 抓拍 / `superseded` | `41 / 1 / 17` | `41 / 1 / 21` | `41 / 1 / 19` |
| `FrameLease` / `FD` / `peak_rss` / `cpu` | `145/145 / 78→78 / 37,584 KiB / 72.08%` | `153/153 / 78→78 / 37,576 KiB / 67.10%` | `149/149 / 78→78 / 37,584 KiB / 70.34%` |

> **诚实说明 `--demo` 为何仍约为 `21 FPS`**：`pocket_app --demo` 由脚本 `step == 49` 结束，总窗口仅 **`2.55–2.62 s`（`54` 帧）**，其中包含演示逻辑主动调用的 `std::this_thread::sleep_for(210ms)` 与 VPU 启停/抓拍落盘（`orchestrator_ms` Max 达 **`359–419 ms`**，占整段窗口的 `14%–16%`），理论帧率上限本就约 `24 FPS` 而非 `30 FPS`。同时，在短窗口与 `stride=3` 降低 CPU 连续负载后，`schedutil` 将 CPU 从 `1200 MHz` 降至 **`600 MHz`**，使 `demo_stride3` 单次 `horizon_ms` P50（`18.71 ms`）与 `eis_ms` P50（`3.23 ms`）相对 `1200 MHz` 瞬态放大约一倍。但 100 Hz 控制线程全程隔离不受影响（`100%` 应答、`>20 ms = 0`、`missed_ticks = 0`）。本轮暗/低对比室内画面下 `horizon_valid_frames = 0`（正常触发弱纹理 fail-closed）。

---

## 4. `L4-high` 审计闭环、Studio v3 同步与板端清理

- **Codex `L3-high` 实施 + `L4-high` 只读审计**：**`0 BLOCKER / 1 MAJOR / 1 MINOR`**，全部 7 个其他检查域均为 `NO_FINDINGS`。
  - `MAJOR-01`：`horizon_estimator.cpp` 中 `float` Sobel 使临界弱纹理 `48×10` 用例的 `grad_sq` 由 `144` 漂移至 `144.000183`（`valid` 误翻 `true`）→ 恢复 `double gx/gy/grad_sq`（保留 `std::sqrt(grad_sq)` 替代 `std::hypot`）。
  - `MINOR-01`：`blur_vertical` 中 `3.0f * src[x] + second[x] + third[x]` 存在 ARM64 FMA 舍入差异 → 改为顺序累加 `((first + first) + first) + second[x] + third[x]`。
  - 两条边界反例均已固化为回归测试（[test_horizon_and_focus.cpp](../../tests/stabilization/test_horizon_and_focus.cpp)）并在 Docker 与 X5 原生通过。
- **Live Studio v3 同步**：更新 `web/index.html`、`web/milestones_data.py` 与 `tests/test_studio_server.py`——补齐 `P3`、`P4`、`P6`、`P7-A`、`P8-A/B/C` 诚实状态口径，新增 `E3/E4` 与 `E5/E6` 两张卡片（共 7 张）及 2 道工程追问（共 6 道），追加 `P8-A` 定焦镜头硬件阻塞边界，保留全部 27 项验收 ID 与安全断言。
- **工作流检查说明**：`scripts/pocket_workflow.py check` 中 `acceptance_ids: 27`、仓库内已跟踪文档 **0 错误**；未跟踪的 `docs/site/node_modules/`（另一站点构建会话的 npm 依赖，本轮严禁修改）产生 24 条外部包 README/LICENSE 断链。
- **RDK X5 清理核验**：`SSH_LINES:1`、`SSH_SHA:4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`、`CAM_SERVICE:active`、`TTYS1:FREE`、`TMP_AVAIL_MIB:6929`；本地临时 SSH 密钥与 tar 包已清除。

[返回路线图](../ROADMAP.md) · [E6 工单](../workorders/E6_REALTIME_HORIZON_HYGIENE_STUDIO.md) · [排障索引](../debug/INDEX.md)
