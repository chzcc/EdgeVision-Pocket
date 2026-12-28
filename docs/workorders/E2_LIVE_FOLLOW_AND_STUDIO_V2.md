# 工单 E2 — EdgeVision Pocket Studio v2（一键启停实时画面、视觉伺服跟拍闭环与展示体验升级）

> 所属阶段：**Stage E — 成果展示与交互控制台 v2**  
> 执行档位：`L3-high` 实现 → `L4-high` 只读安全审计  
> 目标：在 E1（`e74ceae`）基础上一次性打通三项核心能力：（1）**待机↔实时一键启停**（`--standby` 开机即开网页，板子上电后点按钮立刻开启/停止实时画面与云台）；（2）**`VisualServo` 视觉伺服跟拍闭环**（`OBSERVE / MANUAL / FOLLOW` 三态安全互锁，支持 Dry-Run 预演与受控实机跟拍）；（3）**控制台与成果看板细节打磨**（Sparkline 实时曲线、抓拍胶片条、录像列表、快捷键提示、P0–P8 全 27 项筛选矩阵与面试追问手风琴）。

---

## 1. 功能规格

### 1.1 一键待机↔实时硬件生命周期（`STANDBY` ↔ `LIVE`）
- `web/server.py` 新增 **`--standby`** 参数（同时支持 `--mode x5 --standby` 和 `--mode mock --standby`；不加 `--standby` 时默认启动即 `LIVE`，保证现有命令行与 22 项既有单测 100% 兼容）。
- **`STANDBY` 状态**：
  - 不拉起 `pocket_studio_bridge`，不打开 `/dev/ttyS1`；
  - `GET /api/status` 与 `GET /api/telemetry` 返回 `live_state: "STANDBY"`、`standby_supported: true`、`bridge_connected: false`；
  - 网站与“阶段成果”页完全可用；取景框中央显示清爽待机卡片与主按钮 **`开启实时画面`**；顶栏常驻 **`开启实时画面 / 停止实时画面`** 按钮。
  - 在 `STANDBY` 下 `POST /api/gimbal/arm`、`jog`、`recenter`、`follow` 均必须返回 **HTTP `403`**（`/api/record/start` 返回 `409`）。
- **`POST /api/live/start`**：
  - 使用生命周期互斥锁串行化；若已 `LIVE` 返回当前状态（幂等 `200`）；
  - `x5` 模式按顺序打开 `SerialPort` → 启动 `Bridge`，**任一步失败必须回滚关闭已打开资源（严禁泄漏 `/dev/ttyS1` 或孤儿 bridge 进程）**；
  - 进入 `LIVE` 后默认严格处于 **`OBSERVE`**（`90 90 00`，`nonzero_cmds=0`）。
- **`POST /api/live/stop`**：
  - 使用生命周期互斥锁串行化；立即撤权归零（`OBSERVE` / `{0, 0}`）并取消主角选择 → 若在录像先优雅停录 → 停止 `Bridge`（保证 `FrameLease` 借还平衡与逆序拆解）→ 关闭 `SerialPort`（释放 `/dev/ttyS1`）→ 切回 `STANDBY`。

### 1.2 `VisualServo` 视觉伺服跟拍闭环（`OBSERVE / MANUAL / FOLLOW`）
- **`CMakeLists.txt`**：在 `pocket_studio_bridge` 的 `target_link_libraries` 中新增 **`pocket_servo`**（先核对 `src/calibration/camera_model.hpp` 与 `src/control/visual_servo.hpp` 真实签名）。
- **`src/app/studio_bridge.cpp`**：
  - 初始化标称 `IMX415-FL2.8` `CameraModel`（`calibration_id = "nominal_imx415_fl28_640x360"`，输出字段明确标注 `"nominal": true`，**不得伪装为实物棋盘格标定**）与 `VisualServo`（`max_rate_ddeg_s = 60`，即上限 `±6.0 °/s`）。
  - 每帧存在有效锁定主角与 `anchor_px` 时，调用 `VisualServo::compute(model, anchor_px, {320.0, 126.0}, frame_pts_ns, now_ns, 0.0, 1.0f)`（未锁定时调用 `reset()`），在 JSONL 遥测中输出：
    ```json
    "servo": {
      "status": "active|in_deadzone|idle|hold_stale|hold_uncalibrated|hold_calib_mismatch|hold_invalid_input",
      "calibration_id": "nominal_imx415_fl28_640x360",
      "nominal": true,
      "yaw_err_deg": 0.0,
      "pitch_err_deg": 0.0,
      "planned_yaw_dps": 0.0,
      "planned_pitch_dps": 0.0
    }
    ```
  - Mock 模式（`web/server.py`）同步计算等价的 `servo` Dry-Run 遥测，保证离线演示也能实时看到构图误差向量、规划角速度与 `FOLLOW` 闭环追踪模拟！
- **`web/gimbal_controller.py` & `web/server.py`**：
  - 新增 **`POST /api/gimbal/follow`** 请求体 `{ "enable": bool, "epoch": int, "sequence": int }`：
    - `enable == false`：立即将角速度归零并退出 `FOLLOW`（回 `ARMED` 或 `OBSERVE`，建议安全回 `OBSERVE`）；
    - `enable == true` 进入/续命 `FOLLOW` 必须全部满足：`live_state == "LIVE"`、处于 `ARMED` 或 `FOLLOW`（须先经两步确认解锁台架）、存在唯一锁定 `subject_id != null`、图像帧新鲜（`age <= 150 ms`）、串口反馈新鲜有效（`< 30 ms`, `mode=4`, `hw_err=0`）、`epoch == self.epoch`、`sequence > self.last_sequence`、未超过 `400 ms` 死人开关 deadline（先查过期再续命，`_run()` 在 deadline 主动唤醒）。
    - 在 `FOLLOW` 中，控制器仅消费服务端最新新鲜的 `(planned_yaw_dps, planned_pitch_dps)`（绝不相信前端传入的速度值！），硬钳位 `[-6.0, +6.0] °/s`，`roll` 恒为 `0x90`/`0`，软限位**仅读编码器相对角 `mtr_yaw`（`±25°`）与 `mtr_pitch`（`±15°`），严禁使用漂移的 `cam_yaw`**；非零速度发 `0x90`（`go_zero=0`），零速/死区发 `90 90 00`。
    - **任一异常瞬时归零并撤权回 `OBSERVE`**：丢失主角、取消跟踪、观测陈旧（`> 150 ms`）、心跳超时（`400 ms`）、软限位触发、反馈异常、`disarm`、`live/stop`、`E-STOP`。
  - 新增 **`GET /api/recordings`**：返回 `record_dir` 下最近录像 `.h264` 文件清单 `[{ "name": str, "bytes": int, "mtime_s": float }]`（仅 basename，严禁暴露本机绝对路径；`STANDBY` 或目录不存在时安全返回 `[]`）。

### 1.3 Studio 网站与阶段成果看板细节打磨
1. **顶栏与待机引导**：顶栏增加 **`开启实时画面 / 停止实时画面`** 主操作按钮；`STANDBY` 时取景框居中展示清晰引导卡片（“板子与云台已上电？点击开启实时画面”）与一键按钮。
2. **HUD 增强**：在预览 Canvas 叠加 `(0.5, 0.35)` 眼线构图十字准星、锁定主角锚点、构图误差矢量箭头，以及精简的角误差/规划速度徽章（区分 `DRY-RUN` 与 `FOLLOW`）。
3. **三态控制区**：云台卡片清晰显示 `OBSERVE` / `ARMED` / `FOLLOW` / `RECENTERING`；增加 **`视觉跟拍 FOLLOW`** 开关按钮（仅在 `ARMED` 且已锁定主角时可点，启用后每 `150 ms` 自动发 `follow` 心跳，切标签页/失焦/断连自动退出归零）。
4. **实时迷你曲线（Sparklines）**：双 Canvas 60 点滚动曲线——`FPS / BPU ms` 与 `mtr_yaw / mtr_pitch` 角度。
5. **抓拍胶片条（Snapshot Filmstrip）**：取景框下方保留最近最多 6 张抓拍缩略图（带时间、清晰度，点击放大预览与下载）。
6. **录像计时与最近录像列表**：录像时显示 `REC 00:00` 计时；提供轻量“最近录像”列表调用 `GET /api/recordings`。
7. **快捷键提示条**：`Esc/Space` 急停、`F` 180° 翻转、`S` 抓拍、`R` 回中（仅 `ARMED`）、`方向键` 按住点动（仅 `ARMED`）。
8. **阶段成果看板升级（`web/milestones_data.py` + `app.js`）**：
   - 新增完整 **P0–P8（27 项）可筛选验收矩阵**（筛选器：`全部` / `实机通过` / `离线通过` / `延期或未验`），严格对齐 `docs/BENCHMARK_TEMPLATE.md`，禁止编造数字；
   - 新增 **工程取舍与面试追问手风琴（4 题）**：覆盖 `P2-B-002` ISP 复启无帧、`C1` 向量化后处理 `-43.4%`、XF(A5) 绝对偏航漂移与编码器软限位、`C3/P7-C` 背压隔离与 30m 长稳。
   - 继续保持**零外链 CDN、零第三方强制依赖**、桌面与移动端自适应。

---

## 2. 文件范围与红线

### 仅允许修改 / 新增
1. `web/index.html`
2. `web/styles.css`
3. `web/app.js`
4. `web/server.py`
5. `web/gimbal_controller.py`
6. `web/milestones_data.py`
7. `src/app/studio_bridge.cpp`
8. `CMakeLists.txt`（仅给 `pocket_studio_bridge` 链接 `pocket_servo`）
9. `tests/test_studio_server.py`

### 严禁修改 / 严禁操作
- 禁止修改 `AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`。
- 禁止新增 pip/npm 依赖或外链 CDN；禁止在本工单内 SSH 或访问 X5 硬件。
- 严格保留 E1 全部安全红线：XF(A5) 40 字节 big-endian CRC16、`roll` 恒 `0x90`/`0`、不主动翻转 `go_zero`、禁用 `cmd=3` 关电机、软限位仅读 `mtr_yaw`/`mtr_pitch`、`epoch`+递增 `sequence` 必填、`400 ms` 死人开关过期前拦截与 deadline 唤醒、开串口前/后 `fuser` 归属核验、`Sec-Fetch-Site` 与 JSON 错误收敛、`recording_gen_` 互斥隔离、`std::atomic<bool>` 信号标志。

---

## 3. 验收要求
1. 保留 E1 全部 22 项 Studio 测试并通过，同时新增测试覆盖：
   - `--standby` 启动（`live_state == "STANDBY"`，拒绝 `arm`/`jog`/`follow`/`recenter` 返回 `403`）；
   - `POST /api/live/start` → `LIVE`（幂等 + 启动失败回滚不泄漏）与 `POST /api/live/stop` → `STANDBY`（释放资源、撤权归零）；
   - `FOLLOW` 模式：未解锁/无主角/帧过期/错 `epoch` 或旧 `sequence` 均拒绝；合法进入后按服务端规划速度驱动、上限 `±6 °/s`、`400 ms` 心跳超时自动归零；取消主角/软限位/`E-STOP`/`live/stop` 瞬时归零撤权；
   - `GET /api/recordings` 仅返回 `.h264` basename（防路径泄漏）；
   - `GET /api/milestones` 包含完整 27 项 P0–P8 矩阵与 4 条面试追问。
2. 运行 `python -B -m unittest discover -s tests -p 'test_*.py' -v` 与 `python -B scripts/pocket_workflow.py check` 均零错误通过。
3. 汇报 ≤ 300 字：修改文件清单、新增测试数、关键安全设计说明。
