# A3（P1-C 偏航 10/10 点动）与真串口 1080p 硬编共存评审

> **2026-12-28 · RDK X5 V1.0 实机台架（用户确认无外部录像，`external_video: UNVERIFIED`）**

## 1. 协议修正与零速上电前探针

- **控制字节修正（`1d657c4`）**：`scripts/p1c/axis_probe.py` 在 `--mode yaw` 下将字节 10 设为 `0x90 | yaw_control`（锁定 + 角速度模式，保留 `go_zero` 位 3 不翻转），确保 `±3.0°/s` 真正生效且不误触发回中；`static` / `pitch` 保持 `0x00`/`0x08` 兼容。
- **第 1 次 1 s 零速探针（[20261228T050934Z-a3-preprobe](../../../outputs/edgevision-pocket/P1/C/20261228T050934Z-a3-preprobe/preprobe.json)）**：发送 `90 90 00` 共 `100` 帧（零运动指令），`100/100` 有效应答；期间 `cam_roll -1.29°→-0.16°`、`cam_pitch -0.82°→-0.17°`、`mtr_pitch span 0.67°` 触发 `<= 0.50°` 门禁停机（判断为上电后自动找平）。
- **第 2 次 2 s 静置确认（[20261228T051028Z-a3-preprobe-settled](../../../outputs/edgevision-pocket/P1/C/20261228T051028Z-a3-preprobe-settled/preprobe.json)）**：发送 `90 90 00` 共 `200` 帧，`200/200` 有效应答，`cam_roll +0.02°~+0.04°`、`cam_pitch 0.00°~+0.01°`、编码器三轴波动均 `≤ 0.07°`（`gate_ok: true`）。

## 2. A3 实机偏航 10/10 点动与画面光流对齐

证据目录：[20261228T051049Z-a3-yaw](../../../outputs/edgevision-pocket/P1/C/20261228T051049Z-a3-yaw/alignment.json)

- **串口审计（[serial-audit.json](../../../outputs/edgevision-pocket/P1/C/20261228T051049Z-a3-yaw/serial-audit.json)）**：`1,401` 对完整收发（`tx_crc_bad=0`、`rx_crc_bad=0`），**`roll_nonzero=0`、`pitch_nonzero=0`、`yaw_nonzero=400`、`yaw_ctrl_not_0x90=0`、`final_tx_yaw_cmd=0`**（`ok: true`）。
- **对齐摘要（[alignment.json](../../../outputs/edgevision-pocket/P1/C/20261228T051049Z-a3-yaw/alignment.json) · [scene-summary.json](../../../outputs/edgevision-pocket/P1/C/20261228T051049Z-a3-yaw/scene-summary.json)）**：`190` 帧采集（预热 `11` 帧），可用画面 **`179/179`（`100%`）**；**`OBSERVED: 10, UNKNOWN: 0, INCONSISTENT: 0`**，`clock: CLOCK_MONOTONIC`，**`external_video: UNVERIFIED`**。
- **方向表（[axis-map.csv](../../../outputs/edgevision-pocket/P1/C/20261228T051049Z-a3-yaw/axis-map.csv)，`scene_probe` 未旋转原始 ISP 画面）**：

| 偏航指令 | 轮次 | `cam_yaw` 变化 | `mtr_yaw` 变化 | 画面 `dx` (px) | 画面 `dy` (px) | `image_sign` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`+3.0°/s`** (`× 400 ms`) | 1–5 | `+1.09° ~ +1.34°` | **`+0.79° ~ +1.05°`** | **`+3.87 ~ +4.71`** | `-0.04 ~ +0.22` | **`+1`** |
| **`-3.0°/s`** (`× 400 ms`) | 1–5 | `-1.01° ~ -1.09°` | **`-0.79° ~ -0.86°`** | **`-2.40 ~ -2.95`** | `-0.10 ~ +0.04` | **`-1`** |

- **实测偏置观察**：5 个正负周期存在明显正负非对称（约 `+1.03°` vs `-0.79°` / `+3.98 px` vs `-2.80 px`），首尾 `dx` 净累积 `+8.96 px`（与用户手册第 17 页速率模式漂移提示一致），再次证明偏航需由视觉外环闭环且软限位仅读 `mtr_yaw`。

## 3. 60 s 真 `/dev/ttyS1` 100 Hz 保持 + 并发 1080p VPU H.264 + BPU YOLO11n 共存

证据目录：[20261228T051144Z-real-uart-coex](../../../outputs/edgevision-pocket/P5/C/20261228T051144Z-real-uart-coex/uart_coex.json)

| 子系统 | 关键实测指标 |
| :--- | :--- |
| **真 `/dev/ttyS1`（`90 90 90`，零运动）** | `59.997 s`，**`6,000/6,000`（`100%`）**，`crc_bad=0`，`short_or_late=0`，`nonzero_cmds=0`；间隔 P50/P95/P99/Max **`10.000 / 10.056 / 10.094 / 15.726 ms`**，**`>20 ms = 0`** |
| **角度漂移对比** | **`cam_yaw` 跨度 `8.16°`**（`160.16°~168.32°`） vs **`mtr_yaw` 跨度 `0.23°`**（`+8.09°~+8.32°`），`cam_roll` `0.06°`，`cam_pitch` `0.13°` |
| **并发 `1920×1080` VPU 硬编 + BPU YOLO11n** | `1,801` 编码帧（`60.003 s`，**`30.015 FPS`**，`65.0 MB`），**`dropped_frames=0`**，`queue_max_depth=1`，**`FFMPEG_RC=0`**；`capture_p95=33.68 ms`，`bpu_frames=1,830`，`tracker_outputs=348`，`FrameLease 3,661/3,661`，稳态 FD **`105→105`**，`exit_rc=0` |

## 4. 安全边界与清理核查

- `configs/hardware/hardware.yaml` 继续保持 **`motion_authorized: false`** 与 **`start_state: observe`**（仅补充实测方向观察注释，不自动授权闭环运动）。
- 由于用户确认无外部同步录像，A3 偏航的 `external_video` 严格标记为 **`UNVERIFIED`**；物理方向与停稳已由机载 `IMX415` 光流与 `XF-A5` 编码器交叉验证 `10/10`。
- X5 残留进程 `NONE`、残留 `/tmp/evp-*` / `/tmp/pocket-*` / `/home/sunrise/evp-*` `NONE`、`cam-service.service: active`、`/dev/ttyS1: free`；`~/.ssh/authorized_keys` 恢复基线 `1` 行、SHA-256 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`；本地临时私钥已删除。
