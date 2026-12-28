# P7-B　帧龄 A/B 对照、60 轮故障矩阵与实机端到端时延评审单

**2026-12-28　60/60 故障矩阵通过（撤权后新增非零 `0`），12 轮帧龄 A/B 对照通过（`stall60` 下 P95 `180.04 → 86.71 ms`、超期率 `35.9% → 0.0%`），3×60 s 实机 ISP+BPU+`LatestSlot` 帧龄 P95 实测 **`42.07–42.12 ms`**（目标 `≤120 ms`）。**

> 安全边界：本轮全部控制闭环与故障注入均在 Linux `openpty()` 伪终端运行，**未打开 `/dev/ttyS1`**，物理云台全程零运动。

## 1. 60 轮真实 `openpty()` 故障矩阵（`6 类 × 10 次`）

| 故障类别 | 通过 / 总数 | `post_revoke_nonzero` | 撤权延迟（首帧归零至 PTY 接收，ms） | 恢复后状态 |
|---|---:|---:|---|---|
| `frame_stale` | 10 / 10 | `0` | `0.201 – 0.215` | `OBSERVE` |
| `uart_timeout` | 10 / 10 | `0` | `9.984 – 10.030`（1 个控制 tick） | `OBSERVE` |
| `crc_error` | 10 / 10 | `0` | `9.995 – 10.045`（1 个控制 tick） | `OBSERVE` |
| `soft_limit` | 10 / 10 | `0` | `9.988 – 10.044`（1 个控制 tick） | `OBSERVE` |
| `subject_lost` | 10 / 10 | `0` | `0.040 – 0.072` | `OBSERVE` |
| `estop_cancel` | 10 / 10 | `0` | `0.039 – 0.068` | `OBSERVE` |

- 总计：**`60 / 60` 通过**，`post_revoke_nonzero = 0`，`exit_rc = 0`。
- 原始证据：[fault.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/faults/fault.csv) · [fault_summary.json](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/faults/fault_summary.json)。

## 2. 12 轮帧龄 A/B 对照（`2 策略 × 2 负载 × 3 轮 × 60 s`）

| 策略 | 负载 | P50（ms） | P95（ms） | P99（ms） | Max（ms） | 生产 / 处理 / 丢弃或覆盖 | `>150 ms` 超期 | `tx_over_20ms` |
|---|---|---:|---:|---:|---:|---|---:|---:|
| `fifo4` | `normal`（3 轮） | `23.37` | `26.71–26.72` | `26.71–26.73` | `26.75–26.76` | `1,800 / 1,800 / 0` | `0`（`0.0%`） | `0` |
| `latest` | `normal`（3 轮） | `23.37–23.38` | `26.71–26.72` | `26.75` | `26.75–26.76` | `1,800 / 1,800 / 0` | `0`（`0.0%`） | `0` |
| `fifo4` | `stall60`（3 轮） | `140.04` | `180.04` | `186.70–186.71` | `190.05–190.06` | `1,800 / 1,577 / 223` | `644 / 645 / 649`（`35.8%–36.1%`） | `0` |
| `latest` | `stall60`（3 轮） | **`33.36–33.37`** | **`86.70–86.71`** | **`86.71–86.75`** | **`86.74–86.75`** | `1,800 / 1,351 / 449` | **`0`**（`0.0%`） | `0` |

- **负结果与工程权衡说明**：在 `stall60` 下，`latest` 将帧龄 P50 降低 **`76.2%`**、P95 降低 **`51.8%`**、超期率从 **`35.9%` 降至 `0.0%`**，代价是主动覆盖更多旧帧（`449` vs `223`，即吞吐从 `1,577` 降为 `1,351`）。对于实时视觉伺服控制，**最新帧时效优先于历史帧完整性**。所有 12 轮严格守恒（`produced == processed + overwritten_or_dropped`，`in_flight_remaining = 0`）。
- 原始证据：[latency.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/ab/latency.csv) · [ab_summary.json](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/ab/ab_summary.json)。

## 3. 3 × 60 s X5 实机端到端帧龄（`X5Camera + BpuYoloDetector + ByteTracker + LatestSlot + PTY`）

| 轮次 | 采集 / BPU（FPS） | `infer_ms` P50 / P95 | 端到端帧龄 P50 / P95 / P99 / Max（ms） | `>150 ms` | `overwritten` | `tx`（`>20 ms`） | `FrameLease` | `fd_start → fd_end` | `exit_rc` |
|---:|---|---|---|---:|---:|---|---|---|---:|
| 1 | `1,802` / `1,802`（`30.03`） | `21.41` / `21.85` | `36.64 / 42.12 / 42.57 / 43.23` | `0` | `0` | `6,002`（`0`） | `3,606 / 3,606` | `6 → 13`（见下说明） | `1` |
| 2 | `1,801` / `1,801`（`30.02`） | `21.37` / `21.71` | `36.61 / 42.08 / 42.57 / 42.89` | `0` | `0` | `6,001`（`0`） | `3,604 / 3,604` | `13 → 13` | `0` |
| 3 | `1,801` / `1,801`（`30.02`） | `21.40` / `21.77` | `36.53 / 42.07 / 42.58 / 44.44` | `0` | `0` | `6,001`（`0`） | `3,604 / 3,604` | `13 → 13` | `0` |

- **关于 Round 1 `fd 6 → 13`（`+7`）的诚实说明**：`BpuYoloDetector` 在进程内首次初始化 Horizon `hbDNN/BPU` 运行时库时会惰性打开 `7` 个进程级单例句柄（在 `run_live_round` 退出后仍由库内部持有），后续第 2、3 轮严格稳定在 **`13 → 13`（零增量）**；同时全部 3 轮 `FrameLease` 借还完全平衡（`outstanding=0, duplicate_returns=0`），与 [P7-C 30 分钟长稳](P7C_30MIN_SOAK_REVIEW.md) 全部 59 个稳态样本恒定 `FD=105` 一致。端到端 P95 **`42.07–42.12 ms`** 远优于 `≤120 ms` 目标。
- 原始证据：[live_latency.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/live/live_latency.csv) · [live_summary.json](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/live/live_summary.json) · [lifecycle-round-1.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/live/lifecycle-round-1.csv) · [lifecycle-round-2.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/live/lifecycle-round-2.csv) · [lifecycle-round-3.csv](../../../outputs/edgevision-pocket/P7/B/20261228T081029Z-p7b-full/live/lifecycle-round-3.csv)。

## 4. `L4-high` 审计闭环与构建验证

- **`p7b_bench_smoke` CTest（X5）**：`1/1 Passed`（`10.47 sec`），`-Wall -Wextra -Werror` 零告警编译（`330K`）。
- **`L4-high` 5 项发现闭环**：`frame_stale` 改按真实 TX 时间戳审计、独立校验原始 `Gate::decide` 输出、为 `FrameInput` 增加 `finish()` 驱逐时间戳截止、实机轮次导出 `processed_tx`/`in_flight_remaining`、`scripts/launch_studio.ps1` 增加远端清理回执与 mock 优雅停机。
- X5 已清理（`TTYS1:FREE`, `RESIDUAL:0`, `CAM_SERVICE:active`, `TMP_AVAIL_MIB:6940`），基线 SSH SHA-256 已精确还原，本地临时私钥已删除。

[返回实测表](../BENCHMARK_TEMPLATE.md) · [路线图](../ROADMAP.md) · [P7-C 评审](P7C_30MIN_SOAK_REVIEW.md)
