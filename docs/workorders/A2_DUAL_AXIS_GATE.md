# 工单 A2：双轴运动门控 `Gate`、软限位与 PTY 写前复核

> 状态：✅ 离线完成（Docker Release & ASan/LSan 13/13，L4-high 安全终审 3 项已修补闭环，提交 `bd5ad6d`；待 X5 上电补跑板端 TSan/ASan）　·　推荐档位：`L3-high` 实现 + `L4-high` 只读安全终审　·　对应清单：[P1 UART 与状态机](../tasks/P1_UART.md)

## 1. 背景与目标

- 现状：`src/control/gate.hpp` 仅支持单轴 `pitch`，无软限位、无轴授权掩码、无速度/加速度限幅；`src/gimbal/uart_worker.cpp` 仅向 `intent.value[1]` 写 `pitch`。
- 另有 `P1-B-004`：X5 ASan 伪终端测试有 4 个用例退出超时（12/13），需要增加退出里程碑时间戳以便 X5 上电后区分消毒器退出开销与循环阻塞。
- **目标**：在不解锁实机非零控制的前提下，把 `Gate` 与 `uart_worker.cpp` 离线升级为强类型 **yaw + pitch 双轴安全门控**（roll 外环恒 0），补齐 PTY 回归并保持 `Release + ASan/LSan` 全绿。

## 2. 严格文件边界

- **允许修改**：
  - `src/control/gate.hpp`
  - `src/gimbal/uart_worker.cpp`
  - `tests/pty/test_gate.cpp`
  - `tests/pty/test_worker.py`
  - `CMakeLists.txt`（仅必要时）
  - `scripts/test_native.sh`（仅必要时）
- **禁止修改**：`AGENTS.md`、`docs/**`、`configs/hardware/hardware.yaml`（严禁将 `motion_authorized` 改为 `true`）、`src/gimbal/codec.*`、`src/gimbal/session.hpp`。

## 3. 核心接口与硬安全不变量

在 `namespace pocket::control` 中定义具名强类型结构（禁止裸数组下标进入控制器）：

```cpp
struct AxisRates {
    std::int16_t pitch{};  // 0.1 deg/s (Tx::value[1])
    std::int16_t yaw{};    // 0.1 deg/s (Tx::value[2]); roll (Tx::value[0]) is always 0
};

struct AxisMask {
    bool pitch{false};
    bool yaw{false};
};

struct JointAngles {
    std::int16_t pitch_cdeg{};  // 0.01 deg (Rx::data[6])
    std::int16_t yaw_cdeg{};    // 0.01 deg (Rx::data[8]); NEVER use att yaw Rx::data[5]
};

struct AxisLimits {
    std::int16_t max_rate_ddeg_s{30};      // 3.0 deg/s default conservative cap
    std::int16_t max_accel_ddeg_s2{200};   // 20.0 deg/s^2 slew cap when armed
    std::int16_t min_joint_cdeg{-2000};    // -20.00 deg
    std::int16_t max_joint_cdeg{2000};     // +20.00 deg
    bool soft_limit_enabled{false};
};

struct GateConfig {
    AxisMask allowed{};
    AxisLimits pitch{};
    AxisLimits yaw{};
    std::uint64_t feedback_timeout_ns{30'000'000};
};
```

`Gate` 必须满足以下不变量（可提供默认构造 `explicit Gate(GateConfig config = {})`；若需默认测试 `allowed` 可全 `false`，调用方显式配置允许轴）：
1. **状态机**：保留 `offline / observing / armed / fault`。`connect()` 回到 `observing` 且需收到首包健康反馈后才能 `arm(epoch, now_ns)`。`disconnect()` 或不健康反馈立即 `fault()`（锁存，不可被 `cancel()` 覆盖，需重新 `connect()`）。
2. **反馈超时先于续命**：`feedback(now_ns, healthy, std::optional<JointAngles> joints = std::nullopt)` 必须先执行 `advance(now_ns)` 检查上一包至今是否已 `>= feedback_timeout_ns`，防止迟到包掩盖超时；仅在有效健康包时更新 `last_feedback_ns_` 与 `last_joints_`。
3. **轴授权与速度限幅**：`submit(epoch, AxisRates requested, source_ns, expires_ns)`：
   - 非 `armed`、`epoch != epoch_`、`source_ns < armed_ns_`、乱序/重复 `source_ns`、`expires_ns <= source_ns`、`expires_ns <= last_event_ns_`、`source_ns >= intent_->expires_ns` 均拒绝（保持原有时效撤销逻辑）。
   - **未授权轴保护**：若 `requested.pitch != 0 && !config_.allowed.pitch` 或 `requested.yaw != 0 && !config_.allowed.yaw`，直接拒绝本次 `submit` 返回 `false`（不放行未授权轴非零运动）。
   - 对授权轴执行 `[-max_rate_ddeg_s, +max_rate_ddeg_s]` 对称限幅（注意 `int16_t` 安全，假设 `max_rate_ddeg_s >= 0`）。
4. **软限位保护**：若某轴启用了 `soft_limit_enabled` 且已有 `last_joints_`：
   - 当 `joint <= min_joint_cdeg` 且目标速率 `< 0`（或 `< min_joint_cdeg` 且目标速率 `<= 0`）或 `joint >= max_joint_cdeg` 且目标速率 `> 0`（或 `> max_joint_cdeg` 且目标速率 `>= 0`）时，视为触碰/越界向外请求，**立即 `cancel()` 撤权并返回 `{0, 0}`**！
5. **加速度平滑与零延迟撤权红线**：
   - 仅在 `armed` 且本次有效输出时，按真实 `dt`（上次输出时刻至 `now_ns`，若首次输出则可用 10ms 周期或从 0 起步，确保不超过 `max_accel_ddeg_s2 * dt` 的最小步长 `>= 1` 防整数截断卡死）平滑逼近目标速率，并对输出再次钳位到 `[-max_rate_ddeg_s, +max_rate_ddeg_s]`；
   - **硬安全红线**：只要触发 `cancel()`、`fault()`、观测过期、反馈超时、漏 tick（`expirations > 1`）、未来 `source_ns` 或软限位越界，**必须立即清零内部 `last_output_` 并绕过加速度限幅，直接返回 `{0, 0}`**！
6. **`src/gimbal/uart_worker.cpp` 改动要求**：
   - 显式映射 `intent.value[0] = 0`（roll 恒 0）、`intent.value[1] = out.pitch`、`intent.value[2] = out.yaw`；
   - 从 `Rx::data[6]`（`pitch_cdeg`）和 `Rx::data[8]`（`yaw_cdeg`）构建 `JointAngles` 传入 `gate.feedback(t, good, joints)`，**绝不读取 `Rx::data[5]`**；
   - **实机安全锁不可弱化**：`--supervised-ttyS1-909008` 模式保持 `hold_only`（`raw == hold && out.pitch == 0 && out.yaw == 0` 且 `Gate` `allowed = {false, false}`）；
   - 保留原有 `--pty` 与 `--pty-cancel`，新增两个纯 PTY 测试模式：
     - `--pty-dual-cancel`：配置双轴允许，提交双轴非零意图，验证发出双轴非零帧并在 `cancel()` 后 ≤ 20ms 内写完零速保持帧，取消后新增非零 = 0；
     - `--pty-soft-limit`：配置 yaw 软限位（如 `[-500, 500]`，`soft_limit_enabled=true`），在 PTY 回复 `joint_yaw = +520` 后验证 `Gate` 立即撤销并退出/保持零速，越限后新增非零 = 0。
   - 退出观测（排查 `P1-B-004`）：在 `events.csv` 增记 `loop_done`、`save_begin` 等事件，不改变 30ms 超时阈值。
   - **保持 `hold` 帧 CRC 契约不变**：`hold[38]==0xee && hold[39]==0x47`。

## 4. 测试与验证门槛

- `tests/pty/test_gate.cpp` 必须覆盖：未授权轴拒绝、双轴正例、速度限幅、加速度平滑（斜坡递增）、取消/过期/超时/漏 tick **瞬间归零（无斜坡拖尾）**、软限位双向拦截与越界撤权、旧 `epoch` 迟到拒绝、时钟回拨故障锁存、30ms 超时不被迟到包掩盖。
- `tests/pty/test_worker.py` 新增 `dual_cancel` 与 `soft_limit` 场景，验证原始字节与 CSV 严格一致，并确保 `uart_worker` CTest 总耗时 `< 8s`（遵守 `test_native.sh` 的 `--timeout 12`）。
- 验证命令（由主会话在 Docker `edgevision-pocket-host:p0` 执行 Release 与 ASan/LSan，如环境中无 gcc/cmake 则代码编写完成后交由主会话验证，切勿声称未运行的测试已通过）。
