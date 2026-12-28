# P8　可选扩展功能实现工单（Batch 2：AF 守卫 + 有限裁切 EIS + 自拍/手势录像）

- **推荐执行档位**：`L3-high`（`gpt-6.2-sol high`）→ `L4-high` 只读审计（`gpt-6.3-astra high`）
- **基线状态**：在 Batch 1（`P467_CORE_FUNCTIONAL_CLOSURE.md`）完成后执行
- **目标平台**：纯 C++17 跨平台库 `pocket_extensions`（零第三方依赖，将在 RDK X5 V1.0 原生 Release `-Wall -Wextra -Werror` 编译与测试）

## 1. 文件归属与禁止修改边界

- **允许新增 / 修改**：
  - `src/focus/af_controller.hpp`、`src/focus/af_controller.cpp`
  - `src/eis/eis_stabilizer.hpp`、`src/eis/eis_stabilizer.cpp`
  - `src/interaction/gesture_record.hpp`、`src/interaction/gesture_record.cpp`
  - `tests/extensions/test_p8_extensions.cpp`
  - `src/app/p_bench.cpp`（追加 `--p8-af`、`--p8-eis`、`--p8-gesture` 并在 `--all` 中输出 `p8_summary.json`）
  - `CMakeLists.txt`（注册 `pocket_extensions` 与 CTest `p8_extensions`）
- **禁止修改**：`EdgeVision-RK/**`、`先飞云台/**`、`docs/ROADMAP.md`、`docs/tasks/**`、`docs/reviews/**`、`docs/site/**`、`configs/hardware/hardware.yaml`（保持 `motion_authorized: false`, `start_state: observe`），以及 Batch 1 中无关源文件。
- **重要提示**：Windows 沙箱阻塞 `pwsh`/编译器/Docker/SSH，**不要**搜索编译器或跑 SSH/Docker；专注编写零警告（`-Wall -Wextra -Werror`）、无 UB、边界严谨的 C++17 实现，完成后立即返回简明修改清单。

## 2. 功能规格

### 2.1 P8-A 光学 AF 能力守卫与 AF-S / AF-C 状态机（`src/focus/af_controller.{hpp,cpp}`）
- `struct ActuatorCapability { bool present = false; int min_pos = 0; int max_pos = 0; std::string driver; };`
- `enum class AfMode { Off, SingleShot, Continuous };`
- `enum class AfStatus { BlockedNoActuator, Idle, Sweeping, Locked, HoldLowConfidence, FrozenOcclusion };`
- `struct AfConfig { int coarse_step = 8; int fine_step = 2; double lock_ratio = 0.90; double unlock_ratio = 0.80; double min_confidence = 0.35; std::uint64_t settle_hold_ns = 500'000'000; };`
- `struct AfInput { double sharpness = 0.0; double confidence = 0.0; bool subject_occluded = false; std::uint64_t now_ns = 0; };`
- `struct AfCommand { AfStatus status; int target_pos = 0; bool move_lens = false; std::uint32_t reversals = 0; };`
- **硬安全守卫**：当 `capability.present == false`（或 `max_pos <= min_pos`）时，`status()` 恒返回 `AfStatus::BlockedNoActuator`，`step()` 恒返回 `move_lens = false`（诚实反映 IMX415-FL2.8 定焦无电动马达的物理现状）。
- 当 `present == true` 时：
  - `SingleShot`（AF-S）：由粗到细扫焦寻峰，回到峰值附近 `target_pos` 并进入 `Locked`；
  - `Continuous`（AF-C）：具备 `lock_ratio / unlock_ratio` 滞回、`confidence < min_confidence` 保持（`HoldLowConfidence`）、`subject_occluded == true` 冻结镜位（`FrozenOcclusion`），以及拉风箱反转次数 `reversals` 统计；严格钳制 `target_pos` 在 `[min_pos, max_pos]` 内。

### 2.2 P8-B 有限裁切电子防抖（`src/eis/eis_stabilizer.{hpp,cpp}`）
- **绝不回灌云台**：类内声明 `static constexpr bool feeds_back_to_gimbal = false;`。
- `struct EisConfig { double max_crop_margin_ratio = 0.075; /* 单边 7.5%，宽高保留 >= 85% */ double smooth_alpha = 0.15; int search_radius = 16; };`
  - 保证 `crop_w / width >= 0.85`、`crop_h / height >= 0.85`、`black_border_pixels == 0`。
- `struct EisMotion { double dx_px = 0.0; double dy_px = 0.0; bool valid = false; };`
- `struct EisCropWindow { int x = 0; int y = 0; int w = 0; int h = 0; double retain_w_ratio = 1.0; double retain_h_ratio = 1.0; int black_border_pixels = 0; };`
- 核心方法：
  1. `EisMotion estimate_background_shift(const std::uint8_t* prev_y, const std::uint8_t* curr_y, int width, int height, int stride, std::optional<quality::Rect> exclude_roi = std::nullopt) const;`
     - 基于水平/垂直边缘投影或稀疏块匹配（仅使用边界/背景带，**严格排除** `exclude_roi` 内前景主体像素），速度要求 X5 Cortex-A55 `640×360` 单帧 `< 5 ms`。
  2. `EisCropWindow update(EisMotion shift, int width, int height);`
     - 低通平滑累积轨迹（保留有意平移，仅抵消高频抖动偏移），并严格钳制 `x, y, w, h` 在图像内部，确保 **`0` 黑边** 与 **宽高保留 `>= 0.85`**。
  3. `bool crop_and_resize_y_plane(const std::uint8_t* src, int width, int height, int stride, const EisCropWindow& win, std::uint8_t* dst) const;`
     - 将 `win` 区域双线性/最近邻缩放回原尺寸 `width×height`（严格边界检查，拒绝空指针、越界窗或 `src == dst`）。
  4. `struct EisBenchResult { double pre_hf_rms; double post_hf_rms; double rms_reduction_ratio; double min_retain_w; double min_retain_h; int black_border_pixels; double avg_cpu_us; bool subject_motion_ignored; };`
     - `EisBenchResult run_p8b_eis_bench();`：合成带高频抖动（`±6 px`）+ 主体独立反向运动 ROI + 低频主动平移的 `640×360` Y 平面序列，验证背景高频残差 RMS 降低 `>= 20%`、保留比例 `>= 0.85`、黑边 `0`、主体运动不干扰背景估计，并记录单帧 CPU 耗时。

### 2.3 P8-C 自拍居中选人与手势触发录像（`src/interaction/gesture_record.{hpp,cpp}`）
- **硬安全守卫**：类内声明 `static constexpr bool authorizes_gimbal_motion = false;`（绝不绕过运动授权）。
- `SelfieSelector`：
  - 默认 `enabled = false`，仅在用户显式 `set_enabled(true)` 后工作。
  - 输入 `tracks` 与画幅尺寸，仅在存在**唯一**位于中心区域且连续稳定满足帧数的候选时返回 `track_id`；多人同时入中区或无目标返回 `std::nullopt`（歧义 0 越权选择）。
- `GestureRecordController`：
  - 枚举 `enum class GestureType { None, OpenPalmStart, ClosedFistStop, Ambiguous };`
  - 枚举 `enum class GestureCue { Idle, ConfirmingStart, ConfirmingStop, Recording, Cooldown, RejectedAmbiguous };`
  - 要求持续确认 `dwell_ns`（默认 `600 ms`）、冷却 `cooldown_ns`（默认 `1.5 s`）、立即取消 `cancel()`、多人歧义 `multi_person == true` 时立即拒止并重置确认计数。
  - 对外输出 `GestureDecision { bool toggle_recording; bool recording_active; GestureCue cue; bool motion_authorized /* 恒为 false */; }`。

### 2.4 单测与 `pocket_p_bench` 扩展
- 新增 `tests/extensions/test_p8_extensions.cpp`（CTest `p8_extensions`）：
  - P8-A：`present=false` → `BlockedNoActuator`、`move_lens=false`；仿真电动镜头 20 次近远切换 → `>= 18/20` 在 `2 s` 内恢复到参考峰值 `>= 90%` 并持续 `0.5 s`；遮挡冻结保持位置不变。
  - P8-B：运行 `run_p8b_eis_bench()` 断言 `rms_reduction_ratio >= 0.20`、`min_retain_w >= 0.85`、`min_retain_h >= 0.85`、`black_border_pixels == 0`、`subject_motion_ignored == true`；另测越界窗口与空指针拒绝。
  - P8-C：20 次启动手势 + 20 次停止手势均 `>= 18/20` 成功；`1,800 s` 普通动作负样本流（含短闪误识别）`false_triggers == 0`；10 次多人歧义 `unauthorized_selections == 0`；`SelfieSelector` 默认关闭与多人拒选；断言 `authorizes_gimbal_motion == false`。
- 修改 `src/app/p_bench.cpp`：新增 `--p8-af`、`--p8-eis`、`--p8-gesture`（含在 `--all` 中），输出 `<out>/p8_summary.json` 并汇总到 `summary.json`。
- 修改 `CMakeLists.txt`：新增静态库 `pocket_extensions`（链接 `pocket_imaging` / `pocket_tracking`），将 `pocket_extensions` 链接进 `pocket_p_bench`，注册 CTest `p8_extensions`。
