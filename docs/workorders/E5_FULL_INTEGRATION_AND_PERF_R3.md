# E5　整机模块集成与第三轮全栈性能优化工单

- **推荐执行档位**：`L3-high`（`gpt-6.2-sol high`）→ `L4-high` 只读审计（`gpt-6.3-astra high`）
- **基线提交**：`4f24293`（`main`）
- **目标平台**：Host Docker + RDK X5 V1.0（Cortex-A55 aarch64 NEON 原生 `Before vs After` A/B 实测）

## 1. 文件归属与禁止修改边界

- **允许修改**：
  - `src/quality/sharpness.cpp`
  - `src/stabilization/horizon_estimator.hpp`、`src/stabilization/horizon_estimator.cpp`
  - `src/eis/eis_stabilizer.hpp`、`src/eis/eis_stabilizer.cpp`
  - `src/tracking/byte_tracker.hpp`、`src/tracking/byte_tracker.cpp`
  - `src/app/pocket_app.cpp`
  - `src/app/vision_bench.cpp`
  - `src/app/p_bench.cpp`
  - `CMakeLists.txt`
  - `tests/composition/test_composition_quality.cpp`
  - `tests/stabilization/test_horizon_and_focus.cpp`
  - `tests/extensions/test_p8_extensions.cpp`
- **禁止修改**：`EdgeVision-RK/**`、`先飞云台/**`、`docs/ROADMAP.md`、`docs/tasks/**`、`docs/reviews/**`、`docs/site/**`、`configs/hardware/hardware.yaml`（保持 `motion_authorized: false`, `start_state: observe`）。
- **重要提示**：Windows 沙箱阻塞 `pwsh`/编译器/Docker/SSH，**不要**搜索编译器或跑 Docker/SSH；专注零警告（`-Wall -Wextra -Werror`）、无 UB、跨平台 C++17 实现，完成后立即返回简明修改清单。

## 2. 优化与集成规格

### 2.1 `src/quality/sharpness.cpp` — ARM64 NEON 8 像素整数精确向量化
- 在 `#if defined(__ARM_NEON) || defined(__aarch64__)` 下引入 `<arm_neon.h>`。
- 对 `y` 内层循环 `x`（每次处理 8 个内部像素，剩余走标量尾循环）：
  - 用 `vld1_u8` 加载 `above[x-1..x+6]`、`above[x..x+7]`、`above[x+1..x+8]`、`row[x-1..x+6]`、`row[x..x+7]`、`row[x+1..x+8]`、`below[x-1..x+6]`、`below[x..x+7]`、`below[x+1..x+8]`；
  - 扩宽到 `int16x8_t` / `uint16x8_t`，精确计算：
    - `sum_y`、`sum_y2`（8 像素亮度与平方和）
    - `lap = above_c + below_c + row_l + row_r - 4 * row_c`（精确 `int16x8_t`，范围 `[-1020, +1020]`）
    - `gx = (above_r - above_l) + 2*(row_r - row_l) + (below_r - below_l)`（范围 `[-1020, +1020]`）
    - `gy = (below_l - above_l) + 2*(below_c - above_c) + (below_r - above_r)`（范围 `[-1020, +1020]`）
  - 平方累加使用 `vmlal_s16`（`int32x4_t`），每行（或每 ≤256 像素批次）安全归约进 `int64_t` / `uint64_t`（避免任意宽度包括 4K 溢出）。
- **硬要求**：与标量路径在整数和（`sum_y`, `sum_y2`, `sum_lap`, `sum_lap2`, `grad_sum`）与最终浮点结果上 **100% 逐位一致**，保留 128 位精确中心矩方差 `variance()`。

### 2.2 `src/stabilization/horizon_estimator.{hpp,cpp}` — 零分配复用类 + 无分支滑窗
- 新增可复用 `class HorizonEstimator`：
  - 内部持久持有 `std::vector<float> down_, tmp_, smooth_;`，稳态同尺寸调用 **0 堆分配**；
  - 提供 `HorizonEstimate estimate_y_plane(const std::uint8_t* y_plane, int width, int height, int stride, std::optional<quality::Rect> exclude_roi = std::nullopt);`
  - 保留自由函数 `estimate_horizon_y_plane(...)` 委托给临时 `HorizonEstimator`，100% 向后兼容。
- 在 `box_pass` 中拆分左/右（及上/下）边界与内部区间循环，内部滑窗零 `std::clamp`。
- 在 Sobel 角度统计中先以平方阈值 `gx * gx + gy * gy <= min_grad * min_grad` 过滤弱像素，避免无效像素调用 `std::hypot` / `std::atan2`；再在计算 `mag = std::hypot(gx, gy)` 并计入 `total_weight` 后，先检查 `std::abs(sx) > sy * tan_30` 再决定是否调用 `std::atan2`（严格保留陡角拒绝语义）。
- 更新 `src/app/p_bench.cpp` `--p6-horizon` 复用同一个 `HorizonEstimator` 实例（先预热一次再计稳态耗时，避免混入首帧分配）。

### 2.3 `src/eis/eis_stabilizer.{hpp,cpp}` — 预计算 `x_map` + NV12 裁切 + `steady_clock`
- `crop_and_resize_y_plane()`：在 `y` 循环外预计算 1D `x_map`（`width` 个映射偏移），消除 `640×360` 下约 `230,400` 次 64 位整数除法；保证输出 0 越界、0 黑边。
- 新增 `bool crop_and_resize_nv12(const std::uint8_t* src, int width, int height, const EisCropWindow& win, std::uint8_t* dst) const;`：
  - 拒绝奇数 `width`/`height`、空指针、重叠缓冲区（`uintptr_t` 安全范围检查）或越界 `win`；
  - Y 平面与 UV 平面同步裁切缩放回原尺寸（UV 严格按 `(U, V)` 两字节成对搬移，保持色度字节序不串色），确保 0 黑边。
- `match_patch()`：参考块改用 `std::uint8_t` 数组，展开 5 像素一行 SAD（ARM64 NEON 下可用 `vld1_u8` / `vabd_u8` 加速或清晰标量展开，保持结果 100% 一致）。
- `run_p8b_eis_bench()`：改用 `std::chrono::steady_clock` 计时；在 `EisBenchResult` 增加 `double avg_crop_us = 0.0;`（每帧计时一次 `crop_and_resize_y_plane`），并在 `src/app/p_bench.cpp` 的 `p8_summary.json` 与 `summary.json` 中输出 `avg_crop_us`。

### 2.4 `src/tracking/byte_tracker.{hpp,cpp}` — 稳态零堆分配工作区
- 增加私有 `struct Workspace;`（`std::unique_ptr<Workspace> ws_;` 在构造函数分配），复用：
  - `high`, `low`, `confirmed`, `tentative` 指针数组
  - 匈牙利算法 `u`, `v`, `distance`, `owner`, `previous`, `visited`（使用 `std::vector<std::uint8_t>` 替代 `std::vector<bool>` 消除位代理开销）、`matches`
  - 成员 `std::vector<TrackedObject> active_`? **不要**改变 `update()` 返回类型（保持 `std::vector<TrackedObject>` 返回签名不变，100% 兼容既有调用方与单测）。
- 确保每次 `update()` 与每次 `assign()` 严格重置/覆盖工作区全部槽位，绝不残留上一帧脏数据。

### 2.5 `src/app/pocket_app.cpp`、`src/app/vision_bench.cpp` 与 `CMakeLists.txt`
- **`pocket_app.cpp`**：
  - 在 `Capture` 中接入 `common::FramePool`（`detection_pool_{4, yolo_frame_bytes}` 与 `preview_pool_{6, record_bytes}`）及连续 `stride == width` 单次 `memcpy` 快路径；
  - 保持既有 `--demo` 与 `--ab-seconds 60 --record on|off` 完全兼容，并新增 4 个可选 CLI 开关：
    - `--calibration <yaml>`：调用 `calibration::load_calibration_yaml()` 校验（失败则非零退出，不启动相机/云台），通过时注入 `OrchestratorConfig`；
    - `--speed slow|standard|fast`：启动后调用 `app.set_speed_profile()`；
    - `--horizon`：每帧调用复用 `stabilization::HorizonEstimator`，在 `summary.json` 输出 `horizon_ms`（P50/P95/P99/max）与 `horizon_valid_frames`；
    - `--eis`：每帧运行解耦的 `eis::EisStabilizer`（`static_assert(!EisStabilizer::feeds_back_to_gimbal)`，绝不写入云台），在 `summary.json` 输出 `eis_ms`（P50/P95/P99/max）与 `eis_min_retain`。
  - 在 `CMakeLists.txt` 中为 `pocket_app` 链接 `pocket_extensions`。
- **`vision_bench.cpp`**：
  - 改用 `common::FramePool`（容量 4，`yolo_frame_bytes`）+ 连续 `stride == yolo_width` 单次 `memcpy` 快路径，替代逐帧 `new PackedFrame`。

### 2.6 单测补充
- `tests/composition/test_composition_quality.cpp`：补充 `SharpnessEvaluator::evaluate_y_plane()` 在宽度 `3`、`7`、`15`、`17`、`640` 及非 8 对齐/非连续 stride ROI 上与参考标量公式的**精确相等**断言。
- `tests/stabilization/test_horizon_and_focus.cpp`：补充复用 `HorizonEstimator` 连续处理不同尺寸图像与 `40°` 陡角拒绝断言。
- `tests/extensions/test_p8_extensions.cpp`：补充 `crop_and_resize_nv12`（精确 Y 与 `(U, V)` 字节序校验、零黑边、奇数尺寸与重叠缓冲区拒绝）与 `avg_crop_us >= 0` 断言。
