# 工单 D4 — P7-B 实机帧龄 A/B 对照、60 轮故障矩阵与 Studio 一键启动脚本

> 所属阶段：**Stage D — 增稳与可靠性（P7-B 验收闭环）** + **Stage E 易用性补强**  
> 执行档位：`L3-high` 实现 → `L4-high` 只读安全审计  
> 目标：（1）在 Linux / RDK X5 上补齐符合 [P7 工单](../tasks/P7_QUALITY.md) 原始口径的 **2×2×3 轮（60 s）帧龄 A/B 对照**、**6 类×10 次（60 轮）真实 `openpty()` 故障矩阵** 以及 **3×60 s 实机硬件 ISP + BPU + `LatestSlot` + 100 Hz PTY 控制首次写出 P95 测量（目标 `≤120 ms`）**；（2）新增 Windows 一键启动脚本 `scripts/launch_studio.ps1`（支持 `mock` 与 `x5` SSH 隧道，零硬编码凭据）。

---

## 1. 目标 1：`src/app/p7b_bench.cpp`（`pocket_p7b_bench`）

严格遵循 **C++17 `-Wall -Wextra -Werror`**，**禁止打开 `/dev/ttyS1`**（全部控制与故障注入均在 Linux `openpty()` 上运行，物理云台保持静止安全）。必须先核对现有头文件与实现：`src/common/bounded_queue.hpp`、`src/common/latest_slot.hpp`、`src/control/gate.hpp`、`src/gimbal/codec.hpp`、`src/tracking/byte_tracker.hpp`、`src/tracking/subject_selector.hpp`、`src/app/pocket_app.cpp`、`src/media/x5_camera.hpp`、`src/inference/bpu_yolo.hpp`。

### 模式 A：`--mode ab --duration S --rounds R --out DIR`（规范跑法 `S=60, R=3`，共 `12` 轮）
- **队列策略（2 档）**：
  - `fifo4`：复用 `BoundedQueue` 容量 4 满丢旧（记录被丢弃旧帧计数）；
  - `latest`：复用 `LatestSlot` 单槽覆盖最新帧（记录被覆盖旧帧计数）。
- **推理负载（2 档）**：
  - `normal`：固定 30 Hz 单调输入节奏（`33.333 ms`），单在途推理耗时 `18 ms`；
  - `stall60`：同样 30 Hz 输入节奏，每 3 帧或周期性注入 `+60 ms` 额外阻塞（模拟 BPU/调度抖动，保持两策略完全相同的阻塞序列以便公平 A/B 对照！）。
- **控制环与测量口径**：
  - 独立 100 Hz `timerfd`/单调时钟控制线程经真实 `openpty()` 发送 XF(A5) 40 字节请求并核验回包 CRC；
  - 严格使用同一单调时钟（`CLOCK_MONOTONIC` / `steady_clock`）记录**帧到达时刻 → 首次控制 TX 写完时刻**的端到端帧龄（ms）：
    - `p50_ms`, `p95_ms`, `p99_ms`, `max_ms`
    - `frames_produced`, `frames_processed`, `overwritten_or_dropped`
    - `stale_over_150ms`（严格统计 `> 150 ms` 的处理帧或超期丢弃比例）, `stale_rate`
    - `tx_frames`, `tx_over_20ms`
  - **诚实统计要求**：不得静默丢弃慢帧而不计入 `overwritten_or_dropped` 或 `stale_over_150ms`；每轮统计均需满足 `produced == processed + overwritten_or_dropped + in_flight_remaining`（可核对守恒！）。
- 输出：`<out>/latency.csv`（每轮一行）、`<out>/ab_summary.json`（含分组均值/最差值及 12 轮明细）。

### 模式 B：`--mode faults --trials N --out DIR`（规范跑法 `N=10`，共 `60` 轮）
- 在真实 100 Hz `openpty()` XF(A5) 控制闭环上，依次注入 6 类公共故障，每类 `N` 轮：
  1. `frame_stale`：观测帧超龄（`> 150 ms`）；
  2. `uart_timeout`：PTY 从端暂停应答直至超时；
  3. `crc_error`：PTY 从端返回篡改 CRC 的回包；
  4. `soft_limit`：PTY 从端回报编码器 `mtr_yaw` 达到软限位（`±25°`）；
  5. `subject_lost`：跟踪目标消失/取消；
  6. `estop_cancel`：人工急停撤销授权。
- **字节级断言**：每轮从故障触发点起独立审计 PTY 从端实际收到的所有 XF(A5) 请求帧，断言 **`post_revoke_nonzero == 0`**（允许至多 1 帧在触发前已提交内核的在途帧，之后所有新增帧必须为 `{0, 0}` / `90 90 00`），并验证恢复后回到 `OBSERVE`（不自动恢复运动）。
- 输出：`<out>/fault.csv`（每轮一行，含 `fault_type`, `trial`, `passed`, `revoke_latency_ms`, `post_revoke_nonzero`, `recovered_state`）、`<out>/fault_summary.json`。

### 模式 C：`--mode live --duration S --rounds R --out DIR`（仅 `POCKET_HAS_X5_SDK=1` 启用；规范跑法 `S=60, R=3`，共 `3` 轮）
- 每轮独立创建 `X5Camera`（**每轮唯一 `lifecycle-round-<i>.csv`，轮间等待 `≥ 1.0 s` 冷却**，A1 逆序拆解，`640×360` 检测 + `1280×720` 预览），复用 `BpuYoloDetector`（默认模型路径与 `record_bench.cpp` / `studio_bridge.cpp` 一致，支持 `--model` 覆盖）+ `ByteTracker` + `LatestSlot` + 100 Hz `openpty()` XF(A5) 控制环（**严禁打开 `/dev/ttyS1`**）。
- 测量真实硬件 **`lease.received_ns()` → `LatestSlot` → BPU → `ByteTracker` → 首次控制 TX 写完** 端到端帧龄（ms）：
  - `p50_ms`, `p95_ms`, `p99_ms`, `max_ms`（目标 **`P95 ≤ 120 ms`**）
  - `capture_frames`, `capture_fps`, `bpu_frames`, `bpu_fps`, `bpu_p50_ms`, `bpu_p95_ms`
  - `overwritten_frames`, `stale_over_150ms`, `stale_rate`
  - `tx_frames`, `tx_over_20ms`, `borrowed`, `returned`, `outstanding`, `duplicate_returns`, `fd_start`, `fd_end`, `exit_rc`
- 输出：`<out>/live_latency.csv`、`<out>/live_summary.json` 及每轮 `lifecycle-round-<i>.csv`。

---

## 2. 目标 2：`CMakeLists.txt`
- 在 Linux（`UNIX` / `CMAKE_SYSTEM_NAME STREQUAL "Linux"`）下新增可执行目标 **`pocket_p7b_bench`**，链接 `pocket_core`、`pocket_tracking`、`pocket_app_core`、`util`；当 `POCKET_ENABLE_X5_SDK` 为 `ON` 时定义 `POCKET_HAS_X5_SDK=1` 并链接 `src/media/x5_camera.cpp`、`src/inference/bpu_yolo.cpp`、`pocket_yolo_postprocess`、`pocket_x5_sensors` 与 X5 SDK 库。
- 在 `BUILD_TESTING` 且 Linux 下新增快速冒烟 CTest：`p7b_bench_smoke`（执行 `--mode ab --duration 2 --rounds 1` 与 `--mode faults --trials 2`，验证退出码 `0` 且 `post_revoke_nonzero == 0`）。

---

## 3. 目标 3：`scripts/launch_studio.ps1`
- 兼容 **Windows PowerShell 5.1+**（禁止 `&&`/`||`、禁止 UTF-8 BOM 问题）。
- 参数：`-Mode`（`mock` | `x5`，默认 `mock`）、`-Port`（默认 `8080`）、`-X5Host`（默认 `192.168.1.130`）、`-X5User`（默认 `sunrise`）、`-X5RepoDir`（默认 `~/EdgeVision-Pocket`）、`-NoBrowser`（可选开关）。
- **`mock` 模式**：启动 `python -B web/server.py --mode mock --standby --port <Port>`，等待片刻后打开 `http://localhost:<Port>/`（除非 `-NoBrowser`），退出时清理子进程。
- **`x5` 模式**：**严禁硬编码密码或私钥**；使用系统默认 SSH 认证/Agent 通过 `-L <Port>:127.0.0.1:<Port>` 在远端启动 `python3 -u web/server.py --mode x5 --standby --port <Port> --bridge ./build/pocket_studio_bridge --record-dir ./records`，打开浏览器 `http://localhost:<Port>/`，按 `Ctrl+C` 时在 `finally` 中安全关闭远端进程与本地 SSH 隧道。

---

## 4. 文件范围与红线

### 仅允许修改 / 新增
1. `src/app/p7b_bench.cpp`
2. `CMakeLists.txt`
3. `scripts/launch_studio.ps1`

### 严禁修改 / 严禁操作
- 禁止修改 `AGENTS.md`、`docs/*`、`configs/*`、`web/*`、`tests/*`、`src/media/*`、`src/inference/*`、`src/gimbal/*`、`src/control/*`。
- 禁止硬编码任何密码、私钥或 API Key；禁止在工单内 SSH 或访问物理硬件。
- 完成后简要汇报修改文件清单与关键设计（≤ 250 字）；若 Windows sandbox 阻断 shell 测试命令，直接返回汇报，由主会话执行审计、X5 编译与完整测试。
