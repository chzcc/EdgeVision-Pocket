# 工单 D（离线）：拍摄模式管理、6 类故障矩阵、队列时延对照与 0-Token 工具集

> 状态：✅ 离线完成（D-PY 提交 `2bc196d`；D-CPP 提交 `6b14afe`，Docker Release & ASan/LSan 17/17，60/60 故障注入、30/30 模式切换、FIFO-4 P95 226.7 ms vs `LatestSlot` 126.7 ms；待 X5 上电运行 `onboard_preflight.sh`）　·　推荐档位：子任务 D-CPP 用 `L3-med`，子任务 D-PY 用 `L1-med`　·　对应清单：[P6 手持增稳](../tasks/P6_STABILIZATION.md) · [P7 质量与发布](../tasks/P7_QUALITY.md)

## 1. 目标

把 Stage D（原 P6/P7）中所有离线可完备验证的组件一次备齐：
1. **D-CPP**：`ModeManager`（三模式 6 向安全切换）+ **6 类故障注入 × 10 轮**全链路矩阵 + **FIFO-4 vs `LatestSlot` 帧龄 A/B 对照**；
2. **D-PY**：纯 Python 标准库（**无 NumPy 依赖**）的增稳残差 RMS 评测器、构图合格率评测器、以及 X5 上电一键只读与三门禁预检脚本。

## 2. 子任务 D-CPP（`L3-med`）

- **允许新建/修改**：
  - `src/modes/shoot_mode.hpp`
  - `src/modes/shoot_mode.cpp`
  - `tests/fault/test_fault_and_latency.cpp`
  - `CMakeLists.txt`（新增静态库 `pocket_modes` 与跨平台 CTest `fault_and_latency`）
  - `scripts/test_native.sh`（将新增文件加入 `sha256sum` 校验列表）
- **禁止修改**：`AGENTS.md`、`docs/**`、`configs/**`、`src/control/**`、`src/gimbal/**`、`src/tracking/**`、`src/calibration/**`、`src/composition/**`、`src/quality/**`。

### 核心设计
1. **`pocket::modes::ModeManager`**（`src/modes/shoot_mode.{hpp,cpp}`）：
   - `enum class ShootMode { Lock, PanFollow, SubjectTrack };`
   - `enum class SpeedProfile { Slow, Standard, Fast };`
   - `enum class FirmwareModeAck { Unknown, Lock, PanFollow, SubjectTrack };`
   - `request_mode(ShootMode target)`：立即递增 `mode_epoch_`、置 `pending_confirm_ = true`、清空已确认态（切换期间 **`allow_visual_outer_loop()` 恒为 `false`**，防止旧速度复用）；
   - `confirm_firmware_mode(std::uint64_t mode_epoch, FirmwareModeAck ack)`：仅当 `mode_epoch == mode_epoch_` 且 `ack` 匹配目标模式时置 `pending_confirm_ = false`；旧确认或错误模式确认直接拒绝并保持禁控；
   - `allow_visual_outer_loop() const`：仅 `!pending_confirm_ && active_mode_ == ShootMode::SubjectTrack` 为 `true`；`roll` 轴控制恒由固件增稳负责（`outer_loop_controls_roll() == false`）；
   - `set_speed_profile(SpeedProfile profile)`：返回具名保守参数（限速/加速度上限），`Slow < Standard < Fast`。
2. **`tests/fault/test_fault_and_latency.cpp`**：
   - **6 类故障 × 10 轮 = 60 轮**（全部显式计数并打印摘要）：
     1. 300ms 推理卡顿 + 重复帧（观测过期撤销、重复帧不续命、迟到不重启）；
     2. 双人交叉 / 遮挡（不误切人、丢失撤权需重选）；
     3. 取消 A → 选 B → A 迟到（复用 `track_id` 且帧龄仅 40ms，仍返回 `StaleEpoch`）；
     4. CRC 错 / 短写 / 断连重连（复用 `pocket::xf::Session` + `PendingWrite` + `Gate`，坏包不续命、故障锁存、重连无旧授权）；
     5. 慢盘 / 预览阻塞隔离（慢消费 `BoundedQueue(2, DropOldest)` 不阻塞独立 100Hz 模拟控制循环）；
     6. 保护回报 / 退出重启回 `Observing`（绝不恢复旧授权）。
     全部断言：禁止运动态新增非零输出 `0` 次、未经授权自动复活 `0` 次。
   - **三模式 6 向切换测试**：`Lock ↔ PanFollow ↔ SubjectTrack` 共 6 个方向 × 5 次 = 30 次，验证切换瞬间禁控、旧确认无效、仅确认后 `SubjectTrack` 放行外环。
   - **FIFO-4 vs `LatestSlot` 帧龄 A/B 对照**：固定 30Hz 输入节奏 + 60ms 额外阻塞高负载，对比 `BoundedQueue(4, DropOldest)` 与 `LatestSlot`，按最近秩 `ceil(p*N)` 输出 P50/P95/P99、覆盖丢弃数与超期率，断言 `LatestSlot` 的 P95 显著低于 FIFO-4；整套测试运行 `< 1.5 s`（满足 `ctest --timeout 12`）。

## 3. 子任务 D-PY（`L1-med`）

- **允许新建**：
  - `scripts/offline/eval_stabilization.py`
  - `scripts/offline/eval_composition.py`
  - `scripts/offline/onboard_preflight.sh`
  - `tests/test_offline_tools.py`
- **禁止修改**：现有任何其他文件。
- **要求**：纯 Python 3.10+ 标准库（零第三方依赖），输出结构化 JSON 与退出码：
  1. `eval_stabilization.py`：读取含 `t_s,base_deg,cam_deg`（或指定列名）的 CSV，去静态偏置、一阶低通/高通拆频段，计算残余角 RMS 比（`rms_cam / rms_base`）、绝对倾角 P95（`ceil(p*N)`）与慢漂；空/坏数据或 `rms_base <= min_input_rms` 时 fail-closed 返回非零退出码。
  2. `eval_composition.py`：按 `VALIDATION.md` 口径（5 Hz 抽样、水平 `±10%` 画宽 / 垂直 `±8%` 画高、排除标记 `occluded=1` 的计划遮挡区间、漏检/出框/错人均判失败）计算构图合格率与 `latency_ms` 的 `ceil(p*N)` P50/P95/P99。
  3. `onboard_preflight.sh`：X5 上电后运行，仅做只读环境检查（`cam-service.service` 状态、IMX415 枚举、`/dev/ttyS1` 占用检查）并串行调用 `bash scripts/test_native.sh x5 none|address|thread <fresh-dir>` 落盘摘要；绝不写入 `/dev/ttyS1` 或启动主动运动。
  4. `tests/test_offline_tools.py`：覆盖正弦抖动已知 RMS 比（如 0.30）、`ceil(p*N)` 分位数边界、构图判分（含计划遮挡与错人失败）、坏输入 fail-closed。
