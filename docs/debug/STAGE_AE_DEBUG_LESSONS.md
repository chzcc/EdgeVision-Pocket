# Stage A–E 重要调试与性能优化记录

> 遵循 [DEBUG.md](../DEBUG.md) 格式：`[SPEC]` 事实与接口、`[BUG]` 有证据的缺陷、`[NOTE]` 工程取舍与负结果。所有数值均可追溯到对应评审单与原始 `outputs/` 日志。

---

## A3-UART-001　XF(A5) 偏航控制字节误用角度模式（`0x00/0x08`）导致点动无响应

- **状态**：已关闭（`1d657c4` + [A3 评审](../reviews/A3_YAW_AND_COEX_REVIEW.md)）
- **`[BUG]` 现象**：偏航点动探针下发 `±3 °/s × 400 ms` 后，编码器 `mtr_yaw` 未产生预期角速度响应。
- **定位证据**：对比 `scripts/p1c/axis_probe.py` 原始构帧，字节 10（`yaw_ctrl`）保留为 `0x00`/`0x08`（跟随/角度控制模式），未置位锁定角速度位 `0x90`。
- **修复**：在 `yaw` 模式下使用 `wire_yaw_control = 0x90 | yaw_control`（保持 `go_zero` bit 3 不变），俯仰/滚转保持锁定零速 `0x90`。
- **复测**：X5 实机偏航 **10/10 `OBSERVED`**（`179/179` 帧、`1,401` 对零 CRC 错误，`+3°/s → mtr_yaw +0.79°..+1.05° / dx +3.87..+4.71 px`，反向相反）。
- **仍有风险**：无外部独立录像（`external_video: UNVERIFIED`）。

---

## E1-UART-001　`SerialPort.read()` `8 ms` 读超时短于 XF(A5) 实际往返导致 `valid_ratio=0.107`

- **状态**：已关闭（`e74ceae` + [E1 评审](../reviews/E1_POCKET_STUDIO_REVIEW.md)）
- **`[BUG]` 现象**：E1 Studio 首轮 X5 实机只读冒烟出现 `valid_ratio = 0.107` 与 `unexpected UART bytes before hold`，`epoch` 连续递增至 `810`。
- **定位证据**：115200 8N1 下发送 40 B（`3.47 ms`）+ 接收 26 B（`2.26 ms`）+ 云台处理（`2–4 ms`）总往返约 `8–10 ms`；`web/gimbal_controller.py` 中 `read()` 硬编码 `0.008 s` 超时，导致约 89% 回包迟到后残留在 RX 缓冲中，在下一 10 ms tick 被误判为异常杂字节。
- **修复**：将 `SerialPort.read()` 超时放宽至 **`0.025 s`**（仍严格 `< FEEDBACK_NS=30 ms`，与 `scripts/p1c/axis_probe.py` 一致）；在 E2 中进一步为活动运动增加 `read_budget_s` 动态钳制在死人开关剩余 deadline 内，防止阻塞读越过 `400 ms`。
- **复测**：X5 复测 **`valid_ratio = 0.9989`**、`ready = true`、`epoch = 0` 零断连（[smoke.json](../../../outputs/edgevision-pocket/E1/20261228T064854Z-studio-smoke/smoke.json)）。

---

## E2-LIFE-001　Studio `STANDBY ↔ LIVE` 重复启停触发 `lifecycle.csv` 独占冲突

- **状态**：已关闭（`d48bc90` + [E2 评审](../reviews/E2_LIVE_FOLLOW_AND_STUDIO_V2_REVIEW.md)）
- **`[BUG]` 现象**：Codex `L4-high` 审计发现 `web/server.py` 在重复 `POST /api/live/start` 时复用同一 `--runtime-dir`，而 `src/media/x5_camera.cpp` 以独占模式 `"wx"` 创建 `lifecycle.csv`，导致二次启动必然失败；同时缺少 `P2-A-004` 所需的 1 s 复启冷却。
- **修复**：每次 `start_live()` 分配独立子目录 `session-<N>`（`mkdir(exist_ok=False)`）并替换 `--runtime-dir`，同时在 `stop_live()` 与下次 `start_live()` 之间强制 `≥ 1.0 s` 冷却。
- **复测**：X5 实机 5 阶段冒烟 `STANDBY → LIVE #1 → STOP #1 → RE-START #2 → STOP #2` 全通过（`LIVE #1` `30.37 FPS`，`RE-START #2` `30.87 FPS`，`clean_shutdown=true`，[smoke_e2.json](../../../outputs/edgevision-pocket/E2/20261228T073708Z-studio-v2-smoke/smoke_e2.json)）。

---

## P7-B-FD-001　`hbDNN/BPU` 首次初始化惰性打开 7 个进程级单例句柄

- **状态**：已定位并记录边界（`f216f8b` + [P7-B 评审](../reviews/P7B_LATENCY_FAULT_REVIEW.md)）
- **`[NOTE]` 现象**：`pocket_p7b_bench --mode live --rounds 3` 中 Round 1 记录 `fd_start=6 → fd_end=13`（`+7`）触发单轮 `exit_rc=1`，Round 2 与 Round 3 均严格稳定在 `13 → 13`（`exit_rc=0`）。
- **定位证据**：3 轮 `FrameLease` 借还完全平衡（R1 `3,606/3,606`，R2/R3 `3,604/3,604`，`outstanding=0`）；且 [P7-C 30 分钟长稳](../reviews/P7C_30MIN_SOAK_REVIEW.md) 全部 59 个稳态样本恒定 `FD=105`。说明这 7 个句柄是 Horizon `hbDNN` 运行时库在进程内首次初始化时持有的单例 FD，而非每轮/每帧泄漏。
- **工程口径**：长稳及重复轮次句柄基线应在首次 BPU 模型初始化完成后采集，避免误报。

---

## P7-PERF-001　Cortex-A55 CPU 与内存热点定位及 E3 A/B 实测

- **状态**：已关闭（[E3 评审](../reviews/E3_PERF_MEM_REVIEW.md)）
- **`[NOTE]` 现象与根因**（基于 X5 `/proc/<pid>/task/*/stat` 30 s 实测）：
  1. `pocket_studio_bridge` 总 CPU `75.27%` 中**主线程独占 `62.78%`（83.4%）**：主因是 `SharpnessEvaluator` 逐像素 Welford `double` 除法（30 Hz）、每帧重建 `libjpeg` 压缩器、冗余写出 `live.nv12`（~3.5 MB/s）与 5 ms 轮询。
  2. `pocket_record_bench` 总 CPU `106.94%` 中采集+拷贝线程占 `17.25%`、`stime=5.24s`：主因是每帧 `new/delete` `1920×1080` NV12（~93.3 MB/s 堆分配抖动）。
- **修复**：`SharpnessEvaluator` 改为 128 位精确整数中心矩方差（零抵消误差）+ `studio_bridge` 降频至 10 Hz（`subject_lost` 时强制同步刷新）；新增 `FramePool`（`weak_ptr<State>` 安全回收）接入 `studio_bridge` 与 `record_bench`；持久化 `JpegPublisher`（2 像素共享 chroma 打包）；默认停写 `live.nv12`（保留 `--write-nv12`）；`yolo_postprocess` 增加连续 `memcpy` 快路径与 `candidates.reserve(64)`。
- **X5 同口径 30 s A/B 复测**：
  - `pocket_studio_bridge`：**主线程 `62.78% → 39.25%`（`−37.5%`）**，总 CPU `75.27% → 65.60%`（`−12.8%`），`utime 20.89 → 17.35 s`（`−16.9%`），`VmRSS 18,580 → 18,236 KiB`，末温 `71.23 → 69.67°C`，停写 `live.nv12` 且 JPEG 校验通过（`30,743 B`）；
  - `pocket_record_bench`：**采集+拷贝线程 `17.25% → 14.28%`（`−17.2%`）**，总 CPU `106.94% → 104.43%`，**`VmRSS / VmHWM 29,444 → 27,604 KiB`（`−1,840 KiB` / `−6.2%`）**，末温 `74.36 → 73.43°C`；
  - 负结果/权衡记录：`studio_bridge` 主线程释放后，DNN 6 线程 CPU 从 `~9.72%` 升至 `~20.12%`、`bpu_ms_p50` 由 `10.24` 变为 `21.42 ms`（吞吐/调度窗口变化），仍稳定维持 `30.18 FPS` 且总 CPU 与温度双降。
- 原始证据：[profile_before.json](../../../outputs/edgevision-pocket/E3/baseline/profile_before.json) · [profile_after.json](../../../outputs/edgevision-pocket/E3/after/profile_after.json)。

---

## E4-NEON-001　ARM64 NEON 内联函数拼写错误与 `schedutil` 降频导致实况/满速 `postprocess_ms` 差异

- **状态**：已关闭（[E4 评审](../reviews/E4_VIDEO_EVAL_AND_NEON_REVIEW.md)）
- **`[BUG]` 编译错误**：`src/inference/yolo_postprocess.cpp:77` 初版误写 `vgtq_f32`，ARM64 `<arm_neon.h>` 正确名称为 `vcgtq_f32`（已在 X5 GCC 11.2.0 修正并全量通过 `23/23`）。
- **`[NOTE]` DVFS 观测**：E4 实测 `video_eval`（满速管道，`1.5 GHz`）下 `postprocess_ms` P50 降至 **`1.873–2.036 ms`**、`infer_ms` `9.270–9.327 ms`；而 30 FPS 节拍的 `vision_bench` 为 `8.678 ms` / `21.367 ms`。通过采样 `/sys/devices/system/cpu/cpu0/cpufreq/` 确认板载默认 `governor=schedutil`（`300 MHz – 1.5 GHz`），稳态 30 FPS 下 CPU 自动从 `1.5 GHz` 降至 **`300 MHz`**（13/20 样本），从而同步大幅降低整机功耗与温度（`studio_bridge` 末温降至 `66.50°C`、`record_bench` 降至 `68.60°C`）。
- **工程口径**：对比算子绝对耗时须同时记录 `scaling_cur_freq` 与 `governor`，避免将省电降频误判为算法退化。

---

## E4-PROF-001　`record_bench` 采样窗口踩到进程退出导致 CPU 记为 `0.0%`

- **状态**：已修复并复测（[E4 评审](../reviews/E4_VIDEO_EVAL_AND_NEON_REVIEW.md)）
- **`[BUG]` 现象**：首轮 `e4_profile.py` 在 `sleep(5)` 后采样 `30 s`（共 `35 s`），`pocket_record_bench --record 30` 已在 `t1` 前退出，分支回退 `u1,s1 = u0,s0` 导致 `cpu_pct_total` 误报 `0.0%`。
- **修复**：改为 `4..24 s` 稳态采样窗口（独立脚本 `e4_rb_profile.py`）并断言采样结束时进程仍存活，复测获得真实稳态数据：`98.45%` 总 CPU（推理 `28.07%`、采集拷贝 `13.94%`）、`VmRSS/VmHWM 27,076 KiB`、`68.60°C`，合并入 [profile_e4.json](../../../outputs/edgevision-pocket/E4/profile_e4.json)。

---

## E5-PERF-001　`HorizonEstimator` 并发帧预算实测与 GCC 11/12 `std::optional` `-O3` 误报

- **状态**：已记录边界（[E5 评审](../reviews/E5_INTEGRATION_AND_PERF_R3_REVIEW.md)）
- **`[NOTE]` 帧预算取舍**：E5 在 X5 单机同会话将 `HorizonEstimator` 从 `10.48 ms` 降至 `7.21 ms`（`−31.2%`），但与 BPU（`10.17 ms`）、后处理（`2.32 ms`）和 EIS（`2.27 ms`）**全同步**跑在 `pocket_app` 单视觉线程时，并发 `horizon_ms` 达 `14.24 ms`，使 `vision_fps` 降至 `21.73 FPS`（`superseded=17`）；100 Hz 控制线程完全隔离未受影响（`248/248`、`>20 ms = 0`）。生产默认应保持 `--horizon` 按需开启或降频至 5–10 Hz / 旁路线程。
- **`[NOTE]` GCC 11/12 误报**：X5 GCC `11.2.0` 与 Docker GCC `12.2.0` 在 `-O3` 下均对既存 `gate.hpp` 和 `gesture_record.cpp` 触发 `-Werror=maybe-uninitialized`（GCC PR104982）。当前以 `-Wno-maybe-uninitialized` 绕过（ASan Debug 全严格零抑制通过），后续可替换为显式 `bool + value` 成员消除对编译选项的依赖。

---

## E6-CACHE-001　`HorizonEstimator` 列主序滑窗 L1D 抖动、`cam-service` 前置与短窗 `schedutil` 降频

- **状态**：已关闭并记录边界（[E6 评审](../reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md)）
- **`[NOTE]` Cache 优化实测**：原 `blur_line(..., h2, w2)` 在垂直滤波时按行跨度（`w2 = 320` floats = `1,280 B`）跨列读写，严重浪费 Cortex-A55 L1D Cache 行。改为行主序 `blur_vertical`（连续维护 `col_sum_` 并用 ARM64 NEON 每次更新 4 列）+ NEON 2×2 下采样后，X5 `1.2 GHz` 单算子耗时由 E5 `7.21 ms` 降至 **`4.83 ms`**（**`−33.0%`**，较 `4f24293` `10.48 ms` 降 **`−53.9%`**）；宿主机 x86_64 标量亦由 `714.0 us` 降至 **`281.41 us`**（**`−60.6%`**）。`--demo` 同口径 `horizon_ms` P50 由 `14.24 ms` 降至 **`9.52 ms`**（`−33.1%`），`eis_ms` P50 由 `2.27 ms` 降至 **`1.66 ms`**（`−27.1%`）。
- **`[NOTE]` `L4-high` 浮点边界**：初版 `float` Sobel 使 `48×10` 临界用例 `grad_sq` 由 `144` 漂移至 `144.000183` 误翻 `valid=true`；垂直初始化 `3.0f * src[x] + second[x]` 亦存在潜在 FMA 舍入差异。已恢复 `double gx/gy/grad_sq` 与顺序累加 `((first + first) + first) + second[x] + third[x]`，并固化两项回归断言。
- **`[BUG]` X5 验证脚本误停 `cam-service`**：首轮脚本手动 `systemctl stop cam-service.service`，导致 `pocket_app` 初始化阶段报错 `X5 isp_attr rc=-10`。在 RDK X5 上运行 `hbn_api` 管线时必须保持 `cam-service.service` 处于 `active` 状态；保留其运行后 `demo_stride3` 与 `demo_stride1` 均 `exit_rc=0` 正常出帧。
- **`[NOTE]` 短窗 `schedutil` 降频**：`demo_stride3`（仅评估 18/54 帧）因负载更间歇，CPU 在 `2.55 s` 窗内由 `1200 MHz` 降至 `600 MHz`，使单次 `horizon_ms` P50 升至 `18.71 ms`；且 `2.55 s` 演示窗包含脚本主动停顿 `210 ms` 与 VPU/抓拍（max `359–419 ms`），故 `--demo` `vision_fps` 维持 `21.2 FPS`（100 Hz 控制全程 `100%` 应答、`>20 ms=0`）。

---

## E6-GCC-001　清理 `std::optional` 私有成员消除 GCC 11/12 PR104982 `-Werror=maybe-uninitialized`

- **状态**：已关闭（[E6 评审](../reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md)）
- **`[NOTE]` 根因与修复**：GCC `11.2.0`（X5）与 `12.2.0`（Docker）在 `-O3 -Wall -Wextra -Werror` 下对 `src/control/gate.hpp`（`last_joints_`、`last_output_ns_`、`intent_`）及 `src/interaction/gesture_record.{hpp,cpp}`（`candidate_`、`confirm_since_`、`last_update_ns_`、`last_toggle_ns_`）中的私有 `std::optional<T>` 触发误报。替换为显式 `bool has_..._{false}; T ..._{};` 成员对并保留全部公共签名与状态机语义。
- **验证**：彻底移除 `-Wno-maybe-uninitialized` 后，Docker GCC `12.2.0` Release 零警告零错误，RDK X5 GCC `11.2.0` Release 项目 C++ 源码零警告零错误（仅第三方 `vp_sensors.c` 有 13 条既有 `-Wunused-result`），X5 原生 CTest **`26/26` 通过**（`17.11 sec`）。

---

## B1-ARM-001　`100 ms` 遥测节流 + flush 前 JPEG 编码叠加导致 `frame_pts_ns` 越过 `150 ms` 误撤权

- **状态**：已修复并实机验证（等待现场重新点动/FOLLOW 验收）
- **`[BUG]` 现象**：Live Studio X5 实机联调中，`capture_fps = 29.82 FPS`、`valid_ratio = 99.995%`、`camera.fresh = true`，但用户点击「解锁台架」后云台立刻回落至 `OBSERVE`（`epoch` 累增至 `18`、`nonzero_cmds = 0`），提示 `feedback or bridge lost`。
- **定位证据**：`web/server.py` 在每 10 ms UART 控制 tick 中检查 `0 <= now - frame_pts_ns <= FRAME_FRESH_NS (150 ms)`；而 `src/app/studio_bridge.cpp` 原将遥测 JSON 节流为 `100 ms`，且在 flush JSON **之前**执行 `jpeg_.publish()`（~10–15 ms）。叠加采集→BPU 推理耗时后，`bridge.latest["camera"]["frame_pts_ns"]` 年龄在下一条遥测到达前常达到 `155–210 ms`，触发 `bridge.ready()` 周期性闪烁为 `False` 并在 `GimbalController._command()` 中立即撤权。次生体验问题：`web/app.js` 在确认解锁弹窗打开期间若 `#arm` 因短暂失效被禁用，点击确认后会静默返回无提示。
- **修复**：
  1. `src/app/studio_bridge.cpp`：将 30 Hz 遥测 JSON 推送与 10 Hz JPEG 发布解耦（`jpeg_publish_ns = 100 ms`、`telemetry_heartbeat_ns = 50 ms`，主循环在 `processed_frame || subject_lost || now >= due` 时立即输出遥测）；仅首次发布（`published_ == 0`）保持 JSON 前写 `live.jpg`，稳态帧在 flush JSON **之后**执行 `jpeg_.publish()`。
  2. `web/gimbal_controller.py` / `web/server.py` / `web/app.js`：不放宽任何安全阈值（`FRAME_FRESH_NS = 150 ms`、`FEEDBACK_NS = 30 ms` 不变），拆分精确撤权原因（`bridge frame stale` / `UART feedback stale` / `unsafe UART feedback` / `shutdown`），在 X5 遥测中暴露 `camera.frame_age_ms`，并在确认弹窗期间状态变更时弹出中文提示。
  3. `scripts/launch_studio.ps1`：将 SSH keepalive 由 `5 s × 2` 放宽至 `15 s × 4` 以抗住板载 Wi-Fi 瞬时抖动。
  4. `tests/test_studio_server.py`：新增精确撤权原因与 30 Hz `frame_age_ms`/150 ms 边界回归测试（全量 **`100 tests OK, skipped=11`**）。
- **复测**：X5 严格 Release 零警告编译 `pocket_studio_bridge` 与 `pocket_p7a_capture` 后，连续 30 次 100 ms 间隔只读采样（`OBSERVE`，未解锁）：**`fresh = 30/30`、`ready = 30/30`**，`frame_age_ms` **`min = 14.1 / p50 = 36.9 / max = 82.0 ms`**（稳态 `capture_fps = 29.79 FPS`、`bpu_ms = 9.57 ms`、`valid_ratio = 0.99925`、`p95_ms = 10.24 ms`、`FrameLease 248/248`、`FD = 73`、`RSS = 17,344 KiB`、`temp = 66.3°C`）。

---

## F5-UART-001　死区零速帧发送 `90 90 00` 触发先飞 C-20T 回零原点，造成“到位 → 回原点 → 抖动”死循环

- **状态**：代码已修复并通过离线回归与 `L4-high` 双轮审计（等待 RDK X5 与云台重新上电实机验收）
- **`[BUG]` 现象**：Live Studio `FOLLOW` 模式下，云台跟踪到位后会突然回摆向 `0°` 原点，随后再次追向人像并重复抖动；同时 Wi-Fi 心跳与瞬时交叉易触发中断断触。
- **根因**：`web/gimbal_controller.py` 中 `request_frame(0.0, 0.0)` 在速度归零时把第 10 字节 `yaw_ctrl` 置为 `0x00`（`90 90 00`）。对先飞 C-20T（XF(A5) V1.0.4），`90 90 00` 是航向随动/回零模式，会把 `mtr_yaw` 拉回 `0°`；而 **`90 90 90`（`yaw_ctrl=0x90, yaw=0`）** 才是零速锁定当前航向角。叠加窄死区（`0.8°/1.8°`）与边界阶跃、`150 ms` 前端心跳单次超时撤权、以及瞬时交叉无 Re-ID 缓冲，导致持续抖动与断触。
- **修复**：
  1. `web/gimbal_controller.py`：引入 `lock_yaw` 参数，`ARMED` / `FOLLOW` / `PRESET` 零速保持统一发 **`90 90 90`**；`OBSERVE` / `RECENTERING` / `disarm` / `estop` / `quiesce` / 异常兜底严格发 **`90 90 00`**。`SerialPort.write()` 在遇到异常字节时拒绝写出 `90 90 90`，并在 `select.select()` 后、`os.write()` 前复核授权、观测绑定、反馈新鲜度（`< 30 ms`）与时钟单调性。
  2. `src/control/visual_servo.{hpp,cpp}` / `src/app/studio_bridge.cpp`：启用外死区零阶跃平滑过渡 `smooth_deadzone`，放宽 Studio 死区至 `2.2° / 4.2°`、`kp = 1.6 / 1.5`。
  3. `src/tracking/{subject_selector,appearance_reid}.{hpp,cpp}` / `web/app.js`：`loss_grace_ns = 4 s`、`crossing_grace_ns = 0.5 s`（`ambiguity_iou_thresh = 0.35f` 低于 NMS `0.45`，恢复强制 Re-ID）、单人 Re-ID `0.60`、`FOLLOW_DEAD_MAN_NS = 800 ms`、`FOLLOW_BRIDGE_HOLD_NS = 300 ms`、前端 `100 ms` 心跳 + 乱序遥测屏障 + 取消主角同步停 `PRESET`。
- **离线验证**：`python -B -m unittest discover -s tests -p "test_*.py" -v` → **`Ran 141 tests in 6.181s — OK (skipped=11)`**（含 6,000-tick `FOLLOW` 持续保位仿真与 `select.select()` 延迟/回退测试）；`node --check web/app.js` → `exit=0`。

[返回排障索引](INDEX.md) · [记录规则](../DEBUG.md)
