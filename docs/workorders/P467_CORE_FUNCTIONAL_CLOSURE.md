# P4/P6/P7-A　核心功能补齐工单（Batch 1）

- **推荐执行档位**：`L3-high`（`gpt-6.2-sol high`）→ `L4-high` 只读审计（`gpt-6.3-astra high`）
- **基线提交**：`9f68b0b`（`main`）
- **目标平台**：纯 C++17 跨平台库 + CLI 基准工具（将在 RDK X5 V1.0 原生 Release `-Wall -Wextra -Werror` 编译与测试）

## 1. 文件归属与禁止修改边界

- **允许新增 / 修改**：
  - `configs/calibration/nominal_imx415_fl28_640x360.yaml`
  - `src/calibration/calibration_loader.hpp`、`src/calibration/calibration_loader.cpp`
  - `src/control/visual_servo.hpp`（新增 `set_max_rate` / `max_rate` 最小接口）
  - `src/control/servo_bench.hpp`、`src/control/servo_bench.cpp`
  - `src/stabilization/horizon_estimator.hpp`、`src/stabilization/horizon_estimator.cpp`
  - `src/quality/focus_bench.hpp`、`src/quality/focus_bench.cpp`
  - `src/app/pocket_orchestrator.hpp`、`src/app/pocket_orchestrator.cpp`
  - `src/app/p_bench.cpp`
  - `tests/calibration/test_calibration_and_p4.cpp`
  - `tests/stabilization/test_horizon_and_focus.cpp`
  - `CMakeLists.txt`
- **禁止修改**：`EdgeVision-RK/**`、`先飞云台/**`、`docs/ROADMAP.md`、`docs/tasks/**`、`docs/reviews/**`、`docs/site/**`、`configs/hardware/hardware.yaml`（保持 `motion_authorized: false`, `start_state: observe`）。
- **重要提示**：Windows 沙箱阻塞 `pwsh`/编译器/Docker/SSH，**不要**搜索编译器或跑 SSH/Docker；专注编写零警告（`-Wall -Wextra -Werror`）、无 UB、跨平台 C++17 实现与完整单测，完成后简明汇报修改清单。

## 2. 功能规格

### 2.1 P4-A 标定配置与 fail-closed 加载器
- 新增 `configs/calibration/nominal_imx415_fl28_640x360.yaml`（简单平铺 `key: value` 格式，`#` 注释）：
  - `calibration_id: nominal_imx415_fl28_640x360`
  - `nominal: true`
  - `width: 640`, `height: 360`, `fx: 322.0`, `fy: 322.0`, `cx: 320.0`, `cy: 180.0`
  - `k1: 0.0`, `k2: 0.0`, `p1: 0.0`, `p2: 0.0`, `k3: 0.0`
  - `yaw_sign: 1`, `pitch_sign: -1`, `rotate_180: true`, `mirror_x: false`
- 新增 `src/calibration/calibration_loader.{hpp,cpp}`（挂入 `pocket_servo`）：
  - `struct CalibrationConfig { CameraIntrinsics intrinsics; AxisDirection direction; bool nominal{}; bool rotate_180{}; bool mirror_x{}; };`
  - `struct CalibrationLoadResult { bool ok{}; std::string error; std::optional<CalibrationConfig> config; };`
  - `CalibrationLoadResult load_calibration_yaml(const std::string& path, const std::string& expected_id, bool expected_rotate_180, bool expected_mirror_x);`
  - 严格 fail-closed：拒绝缺失文件、空值、重复键、未知键、格式错误、缺必填字段、非有限/非正 `fx/fy`、越界 `cx/cy`、非 `{1,-1}` 的 `yaw_sign/pitch_sign`、`calibration_id` 不匹配、`rotate_180`/`mirror_x` 不匹配。

### 2.2 P4-B 20 次阶跃响应 & P4-C 构图 A/B 仿真基准
- 新增 `src/control/servo_bench.{hpp,cpp}`（挂入 `pocket_servo`）：
  - **P4-B `run_p4b_step_bench(const std::string& csv_path = "")`**：
    - 使用真实 `CameraModel`（`nominal_imx415_fl28_640x360`）与 `VisualServo`（`ProportionalDeadzone` 或默认配置，`max_rate_ddeg_s = 300`），配合受控 2D 一阶惯性云台模型（含 `100 ms` 观测延迟 / `33 ms` 视觉步长 / 软限位）。
    - 左右上下各 5 次 = **20 次阶跃**（初始偏移约为对应画幅 `±20%`，轻微随机/确定性扰动）。
    - 统计每轮 `settle_time_s`（进入水平与垂直各 `±5%` 并持续 `0.5 s`）、`max_overshoot_pct`、`reversals`、`soft_limit_margin_deg`、`limit_hits`、`unauthorized_outputs`、`passed`（`settle_time_s <= 2.0` 且无碰限/未授权输出）。
    - 可选写出 `step.csv`（列：`trial,direction,init_x_pct,init_y_pct,settle_time_s,max_overshoot_pct,reversals,min_limit_margin_deg,limit_hits,unauthorized_outputs,passed`）。
  - **P4-C `run_p4c_composition_ab(const std::string& csv_path = "")`**：
    - 对比 `AnchorMode::BboxBaseline` vs `AnchorMode::EyeLineWithShoulderFallback`，各 3 轮 × 60 s（30 Hz = 1,800 帧/轮）确定性轨迹（坐姿→起身→横移→停步→转身肩部兜底→恢复），叠加 10 次遮挡与 10 次主动取消验证失效后绝不自动重启。
    - 统计每轮 `in_frame_composition_rate`（眼线参考 `50%/35%`，允许误差 `±10%` 画幅）、`wrong_subject_switches`（必须 `0`）、`auto_restarts_after_revoke`（必须 `0`）。
    - 可选写出 `composition.csv`。

### 2.3 P6 Y 平面地平线滚转估计与 `SpeedProfile` 接入
- 新增 `src/stabilization/horizon_estimator.{hpp,cpp}`（挂入 `pocket_imaging`）：
  - `struct HorizonEstimate { double roll_deg{}; double confidence{}; std::size_t edge_pixels{}; bool valid{}; };`
  - `HorizonEstimate estimate_horizon_y_plane(const std::uint8_t* y_plane, int width, int height, int stride, std::optional<quality::Rect> exclude_roi = std::nullopt);`
  - 使用 Sobel 梯度（跳过边界与 `exclude_roi`）筛选强近似水平边缘（`abs(gy) > 20` 且倾斜角在 `[-30°, +30°]` 范围），通过 `0.5°` 细粒度梯度幅值加权直方图找主峰，再在主峰 `±3°` 内做加权平均（亚度精度）。
  - 边界与弱纹理安全：空指针、非法尺寸/stride、边缘像素过少（`< 40`）或主峰置信度低（`< 0.25`）返回 `valid = false`。
  - 性能要求：纯整数/查表或轻量浮点循环，目标 X5 Cortex-A55 `640×360` 单帧耗时 `< 5 ms`（可采用 2×2 降采样或隔行隔列步进，并在单测验证精度 `<= 1.0°`）。
  - 提供 `write_image_angle_csv(path, rows)`。
- 修改 `src/control/visual_servo.hpp` 与 `src/app/pocket_orchestrator.{hpp,cpp}`：
  - `VisualServo` 新增 `void set_max_rate(std::int16_t max_rate_ddeg_s)`（非法 `<= 0` 抛 `std::invalid_argument`）。
  - `PocketOrchestrator` 新增 `modes::SpeedLimits set_speed_profile(modes::SpeedProfile profile)`：调用 `cancel()` 撤销当前未完成运动意图，调用 `modes_.set_speed_profile(profile)`，在 `gate_mutex_` 保护外/内按锁序安全将 `servo_.set_max_rate(std::min(limits.max_rate_ddeg_s, config_.gate.max_rate_ddeg_s))`（注意不超过 `Gate` 硬上限且 `max_rate > 0`），返回最终生效 `SpeedLimits`。不破坏既有 `test_pocket_orchestrator` 行为。

### 2.4 P7-A 清晰度/对焦混淆矩阵基准
- 新增 `src/quality/focus_bench.{hpp,cpp}`（挂入 `pocket_imaging`）：
  - 基于确定性合成 `640×360` Y 平面图卡（4 档距离 `0.5 / 1.0 / 2.0 / 3.0 m` 对应不同棋盘/条纹尺度，共 `30` 帧清晰 + `30` 帧离焦/运动模糊 + 弱纹理样本），调用真实 `SharpnessEvaluator::evaluate_y_plane()`。
  - 输出 `FocusBenchSummary { ConfusionMatrix matrix; double balanced_accuracy; double false_reject_rate; double avg_cpu_us; std::size_t low_texture_count; }`，可选写出 `focus.csv`（列：`sample_id,distance_m,ground_truth,predicted,laplacian_var,tenengrad_mean,contrast_std,cpu_us`）。

### 2.5 CLI `src/app/p_bench.cpp` 与单测
- 新增 `src/app/p_bench.cpp`（target `pocket_p_bench`，无条件编译，链接 `pocket_app_core`）：
  - 支持 `--out <DIR>` 及 `--p4-step` / `--p4-ab` / `--p6-horizon` / `--p7-focus` / `--all`（写出 `step.csv`、`composition.csv`、`image_angle.csv`、`focus.csv`、`summary.json`）。
- 新增 `tests/calibration/test_calibration_and_p4.cpp`（CTest `calibration_and_p4`）：
  - 测试真实 `configs/calibration/nominal_imx415_fl28_640x360.yaml` 加载通过（通过编译期宏或相对路径定位），并测试缺文件、坏格式、未知键、重复键、`calibration_id`/`rotate_180`/`mirror_x` 不匹配、非正 `fx`、非法 `yaw_sign` 均被 fail-closed 拒绝。
  - 测试 P4-B：`>= 18/20` 通过、`limit_hits == 0`、`unauthorized_outputs == 0`。
  - 测试 P4-C：眼线构图 `>= 85%`、`wrong_subject_switches == 0`、`auto_restarts_after_revoke == 0`。
- 新增 `tests/stabilization/test_horizon_and_focus.cpp`（CTest `horizon_and_focus`）：
  - 测试合成旋转地平线图像 `0°`、`+5°`、`-8°`、`+12°` 估计误差 `<= 1.0°`、主体 `exclude_roi` 遮罩有效（ROI 内强倾斜线段不拉偏地平线）、弱纹理返回 `valid == false`。
  - 测试 P7-A：`balanced_accuracy >= 0.85`。
  - 测试 `PocketOrchestrator::set_speed_profile`（需包含 `app/pocket_orchestrator.hpp`，链接 `pocket_app_core`）：切换 `Slow/Standard/Fast` 返回对应上限且不越过 `gate.max_rate_ddeg_s`。
- 更新 `CMakeLists.txt` 注册新源文件、两个新 CTest 与 `pocket_p_bench`。
