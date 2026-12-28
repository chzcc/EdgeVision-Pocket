# P7-C　偏航回正与 30 分钟全栈实机长稳评审单

**2026-12-28　偏航回正通过，30 分钟（1,800 秒）全栈实机长稳通过。** 本轮在 `RDK X5 V1.0`（`20fd872`，Release 构建 `pocket_record_bench`）上先后完成：（1）A3 偏航点动后的平滑回正（`90 90 00`，无需翻转 `go_zero`）；（2）`pocket_record_bench --record 1800 --with-bpu` 与真 `/dev/ttyS1` 100 Hz 零速保持（`179,999` 帧、`nonzero_cmds=0`）并发 30 分钟全栈长稳及 `ffmpeg` 全量解码校验。

## 1. 偏航回正结果（P1-C 收尾）

| 阶段 | 控制字节（hex） | 样本数 / 有效 | CRC / 短读 / 硬件错误 | `mtr_yaw` 起 → 止（°） | 末 1 秒 `max|mtr_yaw|` / 跨度（°） | 结论 |
|---|---|---|---|---|---|---|
| `phase_a_preread` | `90 90 90` | 200 / 200 | 0 / 0 / 0 | `+8.37` → `+8.39` | `8.41` / `0.06` | 确认基线（`fw=0x26`, `inv=1`, `mode=4`） |
| `phase_b_follow_00` | `90 90 00` | 600 / 600 | 0 / 0 / 0 | `+8.38` → `+0.18` | `0.25` / `0.08`（均值 `+0.207`） | **已收敛**（门槛 `≤1.5°` / `≤0.30°`） |

- 未触发 `90 90 08` 单次 `go_zero` 回退；末帧 `mtr_pitch=-0.67°`、`cam_roll=+0.07°`、`cam_pitch=+0.02°`、`cam_yaw=+74.19°`。
- 原始证据：[recenter.json](../../../outputs/edgevision-pocket/P1/C/20261228T052024Z-yaw-recenter/recenter.json) · [recenter.csv](../../../outputs/edgevision-pocket/P1/C/20261228T052024Z-yaw-recenter/recenter.csv)。

## 2. 30 分钟全栈实机长稳结果（`20261228T052138Z`）

### 2.1 真串口 `/dev/ttyS1` 100 Hz 零速保持

| 指标 | 实测值 | 证据 |
|---|---|---|
| 时长 / 控制字节 / 非零命令 | `1,799.998 s` / `90 90 00` / `0` | [uart_soak.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/uart_soak.json) |
| 发送 / 有效应答 / 比例 | `179,999` / `179,999` / **`1.000000`** | [uart_soak.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/uart_soak.json) |
| CRC / 短读 / 帧头 / 硬件错误 / 异常状态 | `0` / `0` / `0` / `0` / `0` | `fw=0x26`, `modes=[4]`, `inv=[1]` |
| 发送间隔 P50 / P95 / P99 / Max（ms） | `9.9929` / `10.1593` / `10.2610` / `20.0087` | [uart.log](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/uart.log) |
| `>20 ms` 间隔次数 | `1`（仅第 1 分钟启动瞬间超出 `0.0087 ms`，第 2–30 分钟全部为 `0`） | `per_minute`（30/30 桶） |
| `mtr_yaw` 起 / 止 / 范围（跨度） | `+0.16°` / `+0.22°` / `+0.09°..+0.34°`（**`0.25°`**） | [uart_soak.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/uart_soak.json) |
| `cam_roll` / `cam_pitch` 跨度 | `0.05°`（`-0.01°..+0.04°`）/ `0.20°`（`-0.15°..+0.05°`） | [uart_soak.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/uart_soak.json) |

> 注：`cam_yaw` 在 30 分钟静置内发生 `-179.99°..+179.99°` 环绕（IMU 绝对偏航角漂移），而编码器相对偏航 `mtr_yaw` 始终稳锁在 `0.25°` 跨度内，与 [P0 回位复测](P0_YAW_RETURN.md) 现象一致。

### 2.2 硬件 ISP + BPU YOLO11n + ByteTracker + VPU 1080p 录像

| 指标 | 实测值 | 证据 |
|---|---|---|
| 退出码 / 录制时长 | `exit_rc=0` / `1,800.00274 s` | [run.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/media/run.json) |
| 采集帧 / 等效帧率 / 间隔 P95 | `54,064` / **`30.0355 FPS`** / `33.6908 ms` | [run.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/media/run.json) |
| BPU 推理帧 / 对齐 / 错配 / 跟踪输出 | `54,063` / `54,063` / `0` / `7,508` | [run.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/media/run.json) |
| `FrameLease` 借还 / 泄漏 / 重复归还 | `108,127` / `108,127` / `0` / `0`（`max_held=1`） | 启动初期 `flow_start` 出现 1 次瞬态 `get_detection rc=-43` |
| VPU 1080p 编码帧 / 码流大小 / 速率 | `53,959`（`29.9772 FPS`）/ `1,866,453,976 B`（约 `8.30 Mbps`） | [ffprobe.json](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/ffprobe.json) |
| 背压丢帧 / 忙丢 / 停录丢 / PTS 拒绝 | `75`（`0.1387%`，`dropped_full=75`）/ `0` / `0` / `0` | `queue_max_depth=4`, `low_space=false`, `worker_error=false` |
| `ffmpeg` 全量解码 / `decode.log` | `FFMPEG_RC=0` / `0` 字节（零解码错误） | [decode.log](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/decode.log) |
| `ffprobe` 流与包核验 | `h264`, `1920×1080`, `nb_read_packets=53959` | 与 `run.json` `encoded_frames=53959` 及 `segment-1.pts.csv`（`53,960` 行含表头）1:1 一致 |
| 句柄与逆序拆解 | `fd_start=105`, `fd_end=105`；A1 逆序 unbind/detach `exit_rc=0` | [lifecycle.csv](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/media/lifecycle.csv) |

> 说明：单线程 `ffprobe -count_frames` 在 A55 上运行约 16 分钟仍未结束，在 `ffmpeg -v error -nostdin -threads 4` 已完成全量解码且 `decode.log=0` 字节后，改用非解码 `ffprobe -count_packets` 快速核验（`nb_read_packets=53959`）并终止单线程 `ffprobe -count_frames`，随后按安全约定立即删除 X5 上的 `segment-1.h264`。

### 2.3 30 秒系统遥测曲线（60 个样本，`0 → 1,775 s`）

| 指标 | 起 / 最小 / 最大 / 末 | 结论 |
|---|---|---|
| SoC 最高温（`thermal_zone0/1`） | `57.26°C` / `57.26°C` / `82.52°C` / `82.52°C` | 约 15 分钟后进入 `81.5–82.5°C` 热平衡，无过热保护 |
| `pocket_record_bench` RSS（`t≥30s`） | `29,432` / `29,432` / `32,952` / `32,924 KiB` | 稳态无增长 |
| `pocket_record_bench` FD（`t≥30s`） | `105` / `105` / `105` / `105` | 全部 59 个稳态样本恒定 `105` |
| `uart_soak.py` RSS（`t≥30s`） | `12,296` / — / `19,968` / `19,968 KiB` | Python 记录 180k 间隔分位数组 |
| `load1`（`t≥30s`） | — / `0.95` / `1.85` / `1.14` | 负载平稳 |
| `/tmp` 可用空间 | `6,966` / `5,210` / — / `5,210 MiB`（删 `.h264` 后恢复 `6,971 MiB`） | 未触发 500 MiB 保护阈值（`DISK_GUARD_TRIGGERED=0`） |

原始遥测：[telemetry.csv](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/telemetry.csv) · [media.log](../../../outputs/edgevision-pocket/P7/C/20261228T052138Z-30min-soak/media.log)。

## 3. 诚实边界与延期项（按用户确认范围）

- **P4-A 实物棋盘格内参标定**：当前无棋盘格，物理标定未做（延期）；离线 Brown-Conrady 求解器已通过（`RMS 1.64e-7 px`），实物标定不得伪造。
- **P7-C 模拟 2 小时压测**：用户确认 30 分钟实机长稳足够，本次未跑 2 小时模拟压测（延期）。
- **A3 外部同步录像**：无外部独立录像设备，维持 `external_video: UNVERIFIED`（见 [A3 评审](A3_YAW_AND_COEX_REVIEW.md)）。
- **主机 Docker TSan（`P0-C-002`）**：已知高地址 ASLR 环境阻塞，已由 X5 原生全量 TSan `20/20` 覆盖（见 [D3 评审](D3_UNIFIED_APP_REVIEW.md)）。

[返回实测表](../BENCHMARK_TEMPLATE.md) · [路线图](../ROADMAP.md) · [A3 评审](A3_YAW_AND_COEX_REVIEW.md)
