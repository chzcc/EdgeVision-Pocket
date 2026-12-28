# 工单 D3：整机单进程编排 `pocket_app` 与 P5-C 录像开关 A/B 实测

> 状态：✅ 已完成（见 [D3 评审](../reviews/D3_UNIFIED_APP_REVIEW.md)：3/3 `--demo`、A/B 3+3×60 s `36,000/36,000` 零超 20 ms、`30.017 FPS`、Docker 与 X5 三门禁均 **20/20**）　·　阶段：Stage C/D 整机集成　·　对应清单：[P5-C 整机演示与回归](../tasks/P5_RECORDING.md#part-c整机演示与回归)　·　前置：[C1 评审](../reviews/C1_CPP_MEDIA_BPU_REVIEW.md) · [C3 评审](../reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md)

## 1. 目标

将此前分别验证的 7 个模块收敛为统一单进程应用 `pocket_app`：

```text
X5Camera (hw ISP 640×360 + 1920×1080)
  ├─→ LatestSlot → BpuYoloDetector → YoloPostProcess → ByteTracker
  │                                                      ↓
  │   ModeManager + SubjectSelector + FramingAnchor + SharpnessEvaluator
  │   + CameraModel + VisualServo + Gate (100 Hz timerfd+epoll PTY mock)
  │                         ↓
  │                   events.jsonl (每帧决策全链路追溯)
  └─→ BoundedRecordQueue → VpuRecorder (1080p H.264) / SnapshotController
```

**全程零 `/dev/ttyS1` 访问、零真实云台运动**：控制环使用真实 Linux `timerfd + epoll + openpty()` + 进程内模拟 XF-A5 对端线程验证 100 Hz 周期与录像负载隔离。

## 2. 涉及文件与边界

- **跨平台必编（CTest #20，`POCKET_ENABLE_X5_SDK=OFF` 必须编译并通过）**：
  - `src/app/pocket_orchestrator.hpp`
  - `src/app/pocket_orchestrator.cpp`（静态库 `pocket_app_core`）
  - `tests/app/test_pocket_orchestrator.cpp`（注册为 **CTest #20** `pocket_orchestrator`）
- **受 `option(POCKET_ENABLE_X5_SDK ... OFF)` 门控（仅 X5 上开启）**：
  - `src/app/pocket_app.cpp`（构建可执行文件 `pocket_app`）
- **构建与测试入口**：
  - `CMakeLists.txt`
  - `scripts/test_native.sh`（将 `src/app/pocket_orchestrator.{hpp,cpp}` 与 `tests/app/test_pocket_orchestrator.cpp` 加入 `sha256sum`）
- **原始证据输出**：`../outputs/edgevision-pocket/D3/<UTC-run-id>/`
- **禁止修改**：`AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`、`EdgeVision-RK/**`、`先飞云台/**`。
- **硬件安全红线**：
  - **严禁打开 `/dev/ttyS1` 或发送任何真实云台运动指令**；
  - 严禁 `reboot`、修改 `/boot`、永久修改 `cam-service.service` 或修改 `~/.ssh/authorized_keys`；
  - 严禁复制/打印/提交 SSH 私钥、`CODEX_LB_API_KEY`、板卡密码或大型二进制视频/原始图片；X5 大型 `.h264`/`.mp4`/`.ppm` 校验完成后立即删除。

## 3. 核心设计契约

### 3.1 `PocketOrchestrator`（`src/app/pocket_orchestrator.{hpp,cpp}`）

1. 整合 `ModeManager`、`ByteTracker`、`SubjectSelector`、`FramingAnchor`、`SharpnessEvaluator`、`CameraModel`、`VisualServo`、`Gate`、`SnapshotController` 为单一确定性状态编排器（外部串行调用或内部互斥保护，无数据竞争）。
2. **强制安全不变量**：
   - 每次构造或 `reset_session()` 必须回到 `observing` 且 `motion_authorized = false`（重启后 0 误恢复运动）；
   - 调用 `gate.submit(...)` 前必须先执行 `gate.feedback(...)` / `gate.decide(...)`；
   - 当 `ModeManager::allow_visual_outer_loop()` 为 `false`、`SubjectSelector::state() != Locked`、`FramingAnchor` 无效/过期、或 `VisualServo` 返回任意 `Hold*` 状态时，**必须立即调用 `gate.cancel()`**（严禁把 `{0,0}` 经加速度平滑提交）；
   - 外环 `roll` 输出恒为 `0`；软限位仅读 `JointAngles`（`pitch_cdeg`、`yaw_cdeg`）。
3. **每帧全链路追溯记录（`OrchestratorEvent` → `events.jsonl`）**：包含 `session_id`、`frame_id`、`mono_ns`、`epoch`、`mode`、`subject_state`、`subject_id`、`anchor_source`、`sharpness_label`、`servo_status`、`gate_rates`（pitch/yaw）、`recording_active`、`shot_status`、`shot_file`、`reason`，确保任意录像帧与抓拍文件可 1 对 1 回溯到控制决策。

### 3.2 `tests/app/test_pocket_orchestrator.cpp`（CTest #20）

- 连续跑 **3 轮完整脚本化演示周期**：启动观察态（0 运动）→ 切 `SubjectTrack` 并固件确认 → 点选锁定 → 主动跟随（非零输出且 `roll==0`）→ 两人交叉歧义保持 → 推理超时过期保持 → 取消 → 重选 → 录像启停 → 停稳抓拍（`frame_id` 精确匹配）→ 重启回观察态（0 未授权恢复）。
- 断言全部 `events.jsonl` 时间戳单调不回退、抓拍与录像 `frame_id` 100% 可追溯。

### 3.3 `pocket_app`（`src/app/pocket_app.cpp`，X5 SDK 门控）

- 单进程串联 `X5Camera (640×360 + 1920×1080)` + `LatestSlot` + `BpuYoloDetector` + `PocketOrchestrator` + `VpuRecorder` + **真实 100 Hz Linux `timerfd + epoll` PTY 控制环**（`openpty()` + 进程内模拟 XF-A5 对端线程 + `pocket::gimbal` `codec.hpp` + `Gate`，**绝不打开 `/dev/ttyS1`**）。
- CLI 模式：
  - `--demo --out <dir>`：执行 1 轮完整板端演示周期（含观察态启动、PTY 武装与跟随、1080p 录像启停、停稳抓拍、歧义/卡顿/取消注入、干净停机），产出 `config.json`、`events.jsonl`、`control_stats.json`、`lifecycle.csv`、`summary.json`。
  - `--ab-seconds <60> --record <on|off> --out <dir>`：运行 60 s 单进程实况视觉（`X5Camera` + `BpuYoloDetector` + `PocketOrchestrator` + `SharpnessEvaluator`）+ 100 Hz PTY 控制环（录像开或关），产出 `summary.json`（含控制环间隔 P50/P95/P99/max ms、`> 20 ms` 次数、有效应答比例、视觉 FPS、BPU/postprocess/orchestrator P50/P95 ms、编码/丢帧数、CPU%、RSS、`FrameLease` 计数、稳态 FD 起止、`lifecycle.csv exit_rc=0`）。

## 4. X5 必测验证矩阵

1. **构建与单测**：自有 C++17 保持 `-Wall -Wextra -Werror`（0 告警/错误）；X5 `test_pocket_orchestrator` 通过。
2. **3 轮连续 `--demo` 实测（轮间 ≥ 1 s 冷却）**：`3/3` 退出码 `0`、每轮以 `observing` 启动、产出 `traceability.json` 证明全部抓拍与录像帧可追溯至 `events.jsonl` `frame_id` + 控制决策、`FrameLease` 借还平衡、`lifecycle.csv exit_rc=0`。
3. **P5-C 录像开/关 A/B 对照（`3 × 60 s OFF` + `3 × 60 s ON`，轮间 ≥ 1 s 冷却，汇总 `ab_summary.json`）**：
   - 100 Hz PTY 控制环每轮发送 `≥ 50` 帧/秒（目标 ~100 Hz）、有效应答比例 `99.9%–100%`、汇总每轮控制 P95/max 间隔与 `> 20 ms` 次数（对比 ON vs OFF 不退化）；
   - 6 轮视觉 FPS 均 `≥ 25`；3 轮 ON 的 1080p 录像均经 `ffmpeg -v error` 校验 `0` 解码错误；`FrameLease` 借还平衡、稳态 FD `0` 泄漏。
4. **清理**：删除 X5 上全部 `.h264`/`.mp4`/`.ppm` 与临时构建目录，确认无残留进程且 `cam-service.service: active`。

## 5. 验收门槛

- 离线 Docker（`POCKET_ENABLE_X5_SDK=OFF`）：`host none` 与 `host address` 均 **20/20 通过**。
- X5 原生三门禁（`none` / `address` / `thread`）：**全部 20/20 通过**。
- X5 `--demo` **3/3** 可追溯、`A/B 3+3 × 60 s` 控制环与录像零退化、全程零 `/dev/ttyS1` 访问。
