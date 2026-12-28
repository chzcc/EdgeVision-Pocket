# 工单 E1 — EdgeVision Pocket Studio（实时控制台与阶段成果展示 Web 应用）

> 所属阶段：**Stage E — 成果展示与交互控制台**  
> 执行档位：`L3-high` 实现 → `L4-high` 只读安全审计  
> 目标：交付一个零第三方前端/Python 强制依赖的本地 Web 应用 **EdgeVision Pocket Studio**，同时支持 **RDK X5 实机模式**（硬件 ISP + BPU YOLO11n + VPU 1080p + 真串口 `/dev/ttyS1` 100 Hz 安全控制）与 **离线 Mock 演示模式**（Windows/Linux 无硬件开箱即用）。

---

## 1. 功能规格

### Tab 1：`实时控制台 / Live Console`
1. **实时画面与 HUD 叠加**：
   - 支持 `GET /api/stream.mjpg`（当 X5 bridge 或可选 `cv2`/`PIL` 可用时输出 `multipart/x-mixed-replace` JPEG 流）。
   - 纯 Python Mock 模式下（无需安装 OpenCV/Pillow），前端用 HTML5 Canvas 平滑渲染模拟画面（并保留 `/api/snapshot` 端点：有编码器时输出 JPEG，无外部库时输出有效 SVG/BMP 或明确标识，X5 实机模式下必须返回合法 `FF D8 ... FF D9` JPEG）。
   - 画面支持 **180° 正立翻转开关**（X5 默认 ON，Mock 默认 OFF）。
   - HUD 叠加层显示：YOLO11n 人体框、`track_id`、置信度、已锁定主角高亮框、`FramingAnchor` 眼线构图参考线、清晰度指标（Y 平面清晰度分数）。
   - **点选主角 / 取消跟踪**：点击画面中的人体框向后端发送 `POST /api/subject/select`；提供 `取消跟踪` 按钮调用 `POST /api/subject/cancel`。
2. **安全云台控制面板**：
   - 实时读取并展示编码器相对角 **`mtr_yaw`** 与 **`mtr_pitch`**，配可视化软限位标尺（`±25°` yaw、`±15°` pitch，**严禁用会漂移的 `cam_yaw` 做软限位**）。
   - 展示姿态角 `cam_roll`、`cam_pitch`（`cam_yaw` 仅作只读信息并标注“IMU 绝对偏航存在漂移，不用于闭环”）。
   - 展示 100 Hz 串口遥测：`valid_ratio`、`p95_ms`、`ctrl_hex`、`mode`、`hw_err`、`nonzero_cmds`、`state`（`OBSERVE` / `ARMED` / `RECENTERING` / `ESTOP`）。
   - **严格安全联锁**：
     - 启动/重连/急停后默认 **`OBSERVE`**，发送 `90 90 00`（零角速度，`nonzero_cmds == 0`）。
     - **两步台架解锁（Arm Bench Control）**：必须先 `POST /api/gimbal/arm` `{ "confirm": true }` 才能进入 `ARMED`（可选择先发 `token` 或确认标志，防止误触）；在 `OBSERVE` / `ESTOP` 下任何 `POST /api/gimbal/jog` 必须返回 **HTTP `403`**。
     - **按住即动死人开关 D-Pad（Dead-man）**：`↑/↓ pitch ±`、`←/→ yaw ±`，可选速度 `2 / 4 / 6 °/s`（服务端硬上限 `<= 8.0 °/s`）；前端按住时每 `150 ms` 心跳发送 `POST /api/gimbal/jog`，松开立即发送 `{ "yaw_dps": 0, "pitch_dps": 0 }`；服务端死人开关超时 **`<= 400 ms`** 自动归零。
     - **一键回中（Recenter `0°`）**：`POST /api/gimbal/recenter`，在不超过 `6 s` 内平滑发送 `90 90 00` 回到 `|mtr_yaw| <= 1.5°`（不主动翻转 `go_zero` 位）。
     - **醒目红色急停撤权（E-STOP）** + `Space` / `Esc` 快捷键：调用 `POST /api/gimbal/estop`，**绕过平滑立即速度归零**、撤权回到 `OBSERVE` 并取消当前主角选择；**禁止发送关闭电机的 `cmd=3`**。
3. **录像与抓拍**：
   - `POST /api/record/start`、`POST /api/record/stop`（1080p VPU H.264 录像控制）。
   - `GET /api/snapshot`（实时抓拍预览/下载）。
4. **顶部/底部实时遥测条**：
   - 模式徽章（`X5 LIVE` / `OFFLINE MOCK`）、`capture_fps`、`bpu_ms`、`FrameLease` 借还、`FD`、`RSS`、`SoC 温度`、`磁盘剩余 MiB`。

### Tab 2：`阶段成果看板 / Stage Showcase`
- 展示 `EdgeVision-Pocket` **Stage A → Stage D + P7-C** 已验证里程碑卡片（全部数字必须严格源自 `docs/BENCHMARK_TEMPLATE.md` 与 `docs/reviews/*.md`，不得编造）：
  - **C1**：30 图parity `64/64`（`min_iou=0.999997`）、后处理 P50 `17.65 → 9.98 ms`（-43.4%）、60s `29.97 FPS`、`FrameLease 3600/3600`、`FD 73→73`。
  - **C3**：10/10 启停、600s 1080p `30.018 FPS`、18,011 帧零解码错误、时长误差 `0.061%`、抓拍 `18/20`。
  - **D3**：3/3 `--demo`、A/B `6×60s` 共 `36,000/36,000` 控制 `>20ms=0`、X5 原生三门禁（Release/ASan/TSan）`20/20`。
  - **A3**：偏航 10/10（`179/179` 帧、`1,401` 对零 CRC 错误，`external_video: UNVERIFIED`）、真串口 60s 共存 `6,000/6,000`（`>20ms=0`）。
  - **P7-C**：偏航回正 `+8.38° → +0.18°`（`90 90 00`）；30 分钟全栈实机长稳：UART `179,999/179,999`（`100%`，`>20ms=1`）、`mtr_yaw` 跨度 `0.25°`、采集 `54,064` 帧（`30.0355 FPS`）、BPU `54,063` 帧、VPU `53,959` 帧 `ffmpeg` 零解码错误、`FrameLease 108,127/108,127`、`FD 105→105`、`RSS 32,924 KiB`、最高温 `82.52°C`。
- 内联 SVG/Canvas 图表：30 分钟长稳 **SoC 温度曲线**（57.26°C → 82.52°C 平稳）与 **RSS / FD 稳态曲线**。
- **RK3588 → RDK X5 架构演进对照表**（复用迁移 / 方法论延续 / Pocket 新增）。
- **诚实边界与延期项徽章**：`P4-A 实物棋盘格标定`（延期，离线 Brown-Conrady `RMS 1.64e-7 px`）、`P7-C 模拟 2h 压测`（延期）、`A3 外部同步录像`（`UNVERIFIED`）、`P0-C-002 主机 Docker TSan`（已知环境阻塞，已由 X5 原生 TSan `20/20` 覆盖）。
- 禁止在 `web/` 或 `milestones_data.py` 中出现任何本机绝对路径、IP、密码、私钥或未脱敏数据。

---

## 2. 接口契约

- `GET /` → `web/index.html`；静态资源 `/styles.css`, `/app.js`
- `GET /api/status` → `{ mode, uptime_s, recording, armed, gimbal_state, bridge_connected }`
- `GET /api/telemetry` → 最新遥测快照（包含 `camera`, `bpu`, `tracks`, `subject_id`, `framing`, `sharpness`, `system`, `gimbal`, `record`）
- `GET /api/stream.mjpg` → MJPEG 实时流（不可用时返回 `503` JSON，前端自动回退 Canvas 渲染）
- `GET /api/snapshot` → X5 模式返回合法 JPEG（`image/jpeg`）；Mock 模式若无图像编码器返回合法 `image/svg+xml` 或有效 JPEG
- `GET /api/milestones` → `web/milestones_data.py` 导出的脱敏阶段数据
- `POST /api/gimbal/arm` → `{ "confirm": true }` 才能解锁至 `ARMED`；`confirm` 不为 `true` 返回 `400`
- `POST /api/gimbal/disarm` → 立即撤权回 `OBSERVE`
- `POST /api/gimbal/jog` → `{ "yaw_dps": float, "pitch_dps": float }`；未 `ARMED` 返回 **`403`**；超出 `[-8.0, 8.0]` 钳位或拒绝；软限位方向锁死；400 ms 死人开关自动归零
- `POST /api/gimbal/recenter` → 启动有界 `<= 6 s` 的 `90 90 00` 平滑回中
- `POST /api/gimbal/estop` → 立即速度归零、撤权回 `OBSERVE`、取消主角选择
- `POST /api/subject/select` → `{ "track_id": int }` 或 `{ "x": float, "y": float }`（归一化 `0..1`）
- `POST /api/subject/cancel` → 取消主角选择
- `POST /api/record/start` / `POST /api/record/stop` → 控制录像会话

---

## 3. 文件范围与红线

### 允许创建 / 修改的文件（仅限以下清单）
1. `web/index.html`
2. `web/styles.css`
3. `web/app.js`
4. `web/server.py`
5. `web/gimbal_controller.py`
6. `web/milestones_data.py`
7. `src/app/studio_bridge.cpp`
8. `CMakeLists.txt`（仅在 `POCKET_ENABLE_X5_SDK` 下新增 `pocket_studio_bridge` 目标，遵循 C++17 `-Wall -Wextra -Werror`）
9. `tests/test_studio_server.py`

### 严禁修改 / 严禁操作
- **禁止修改** `AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`。
- **禁止新增**任何 `pip` 或 `npm` 依赖；禁止外链 CDN。
- **禁止**在本工单内发起 SSH 或访问物理硬件。
- XF(A5) V1.0.4 字节布局铁律：
  - 请求帧 40 字节：`a9 5b 00 00` + `roll(ctrl, <h)` + `pitch(ctrl, <h)` + `yaw(ctrl, <h)` + `25 zero bytes` + `CRC16(crc_hqx(body, 0), big-endian)`。
  - `roll` 轴恒定 `0x90` + `0`（永不主动运动）。
  - 运动时使用 `0x90`（lock + angular velocity，`go_zero=0`），单位 `0.1 deg/s`；静止/回中 `OBSERVE` 使用 `90 90 00`（roll/pitch lock `0`, yaw follow `0°`, `go_zero=0`）；**禁止主动翻转 `go_zero` 位**，**禁止发送 `cmd=3`（关电机）**。
  - 软限位仅读编码器相对角 `mtr_yaw`（`struct.unpack("<9h", reply[6:24])[8] / 100.0`）与 `mtr_pitch`（`[6] / 100.0`）；**严禁用 `cam_yaw`（`[5]`）做软限位或闭环判断**。
  - 真实串口打开前必须校验 `fuser /dev/ttyS1`（退出码 `1` 空闲）、`/proc/cmdline` 无 `console=ttyS1`、`systemctl is-active --quiet serial-getty@ttyS1`（退出码 `3` inactive）。
- `src/app/studio_bridge.cpp` 必须复用现有 `X5Camera`、`BpuYoloDetector`、`ByteTracker`、`SubjectSelector`、`FramingAnchor`、`Sharpness`、`VpuRecorder`（先核对真实头文件签名），确保 RAII 逆序释放与 `FrameLease` 借还平衡；支持 `--runtime-dir`、`--record-dir`、`--no-bpu` 等参数；通过 `<runtime-dir>/live.nv12.tmp` → `rename` 原子更新最新 `640×360` NV12 帧（供 Python 端按需转 JPEG），stdout 每 ~100 ms 输出一行 JSONL 遥测，stdin 接收行 JSON 命令（`record_start` / `record_stop` / `select` / `cancel` / `quit`）。

---

## 4. 验收要求
1. `python -B -m unittest discover -s tests -p 'test_*.py' -v` 全部通过（含新增 `tests/test_studio_server.py`，至少覆盖：`/`、`status`、`telemetry`、`milestones`、`OBSERVE` 拒绝 `jog` 返回 `403`、`arm` 确认与 `disarm`、`400 ms` 死人开关自动归零、速度钳位、`roll==0` 恒定、`mtr_yaw`/`mtr_pitch` 软限位拦截且忽略漂移 `cam_yaw`、XF-A5 40 字节 CRC16 校验、`estop` 瞬时撤权并取消主角、`recenter` 有界回中、`select`/`cancel`、`record start/stop`、`snapshot`）。
2. `python -B scripts/pocket_workflow.py check` 保持 `acceptance_ids: 27`, `errors: []`。
3. 汇报修改文件清单、新增测试数与关键设计决策（<= 300 字）。
