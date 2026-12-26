# 工单 B2（离线）：相机畸变标定模型与 `atan2` 视觉伺服闭环仿真

> 状态：✅ 离线完成（Docker Release & ASan/LSan 15/15，畸变往返 `1.64e-7 px`、20/20 阶跃收敛、前馈稳态误差降低 68.6%，提交 `d246594`；待 X5 实物标定与实拍）　·　推荐档位：`L3-high`　·　对应清单：[P4 视觉伺服](../tasks/P4_SERVO.md)

## 1. 目标

在无硬件条件下完成镜头去畸变射线角误差模型 `CameraModel` 与视觉伺服控制器 `VisualServo`（支持纯 P + 双死区基线、以及 C2 速度前馈 + 帧龄时延补偿对照），并用 2D 云台运动学闭环仿真验证与 `ByteTracker → SubjectSelector → Gate` 的端到端安全性。

## 2. 严格文件边界

- **允许新建/修改**：
  - `src/calibration/camera_model.hpp`
  - `src/calibration/camera_model.cpp`
  - `src/control/visual_servo.hpp`
  - `src/control/visual_servo.cpp`
  - `tests/servo/test_visual_servo.cpp`
  - `CMakeLists.txt`（新增静态库 `pocket_servo` 与跨平台 CTest `visual_servo`）
  - `scripts/test_native.sh`（将新增文件加入 `sha256sum` 校验列表）
- **禁止修改**：`AGENTS.md`、`docs/**`、`configs/hardware/hardware.yaml`、`src/control/gate.hpp`、`src/gimbal/**`、`src/tracking/**`、`src/common/**`。

## 3. 接口与安全不变量

### 3.1 `pocket::calibration::CameraModel`（`src/calibration/camera_model.{hpp,cpp}`）
- 具名结构（禁止数组下标传控制器）：
  - `struct Point2d { double x{}; double y{}; };`
  - `struct CameraIntrinsics { int width{}; int height{}; double fx{}; double fy{}; double cx{}; double cy{}; std::array<double, 5> dist{}; std::string calibration_id; bool rotate_180{false}; bool mirror_x{false}; };`（Brown-Conrady 顺序：`k1, k2, p1, p2, k3`）
  - `struct AxisDirection { int yaw_sign{0}; int pitch_sign{0}; };`（仅允许 `±1`）
  - `struct AngularError { double yaw_deg{}; double pitch_deg{}; };`
- **fail-closed 标定有效性 `is_valid()`**：要求 `width > 0 && height > 0`、`fx > 0 && fy > 0`、所有参数 `std::isfinite`、`!calibration_id.empty()`、且 `yaw_sign` 与 `pitch_sign` 均为 `-1` 或 `+1`。任一不满足时拒绝输出。
- `std::optional<Point2d> project_normalized(double x_n, double y_n) const`：对归一化平面坐标施加 Brown-Conrady 径向/切向畸变并投影到像素坐标（若含 `rotate_180`/`mirror_x` 需与去畸变严格互逆）。
- `std::optional<Point2d> undistort_pixel(double u, double v) const`：先反解 `mirror_x`/`rotate_180`（像素索引 `size - 1 - coord`），再做最多 12 次迭代去畸变（收敛阈值 `1e-9`）；遇非有限值、奇异/发散返回 `std::nullopt`。
- `std::optional<AngularError> compute_angular_error(Point2d target_px, Point2d ref_px, double roll_rad = 0.0) const`：
  - 未标定或输入非有限/发散返回 `std::nullopt`；
  - 依据 `docs/ARCHITECTURE.md`：`err_h = std::atan2(x_n, 1.0) - std::atan2(x_ref_n, 1.0)`、`err_v = std::atan2(y_n, 1.0) - std::atan2(y_ref_n, 1.0)`；
  - 施加滚转倾角旋转矩阵补偿：`cos(roll)`/`sin(roll)` 将图像误差旋回云台水平/俯仰系（禁止水平小角近似直接外推）；
  - 弧度转度后乘以 `AxisDirection` 符号（`yaw_sign`, `pitch_sign`）。

### 3.2 `pocket::control::VisualServo`（`src/control/visual_servo.{hpp,cpp}`）
- 枚举：
  - `enum class ServoMode { ProportionalDeadzone, FeedforwardLatencyComp };`
  - `enum class ServoStatus { Active, InDeadzone, HoldUncalibrated, HoldCalibMismatch, HoldStale, HoldInvalidInput };`
- `struct ServoConfig`：
  - `ServoMode mode{ServoMode::ProportionalDeadzone};`
  - `double inner_deadzone_deg{0.8};`
  - `double outer_deadzone_deg{1.8};`（滞回：进入 `<= inner` 转 `InDeadzone`，超过 `>= outer` 才恢复 `Active`）
  - `double kp_yaw{2.2};`、`double kp_pitch{2.0};`（`(deg/s) / deg`）
  - `double k_ff{0.7};`（目标角速度前馈系数）
  - `double max_lead_s{0.08};`（帧龄时延补偿上限，单位秒）
  - `double vel_filter_tau_s{0.08};`（一阶低通滤波时间常数，按真实 `dt` 计算）
  - `std::int16_t max_rate_ddeg_s{300};`（`0.1 deg/s`，保守限幅）
  - `std::uint64_t max_age_ns{150'000'000};`
  - `std::string expected_calibration_id;`
- `struct ServoOutput { AxisRates rates{}; ServoStatus status{ServoStatus::HoldUncalibrated}; double yaw_err_deg{}; double pitch_err_deg{}; };`
- 方法：
  - `void reset();`：清除滞回状态、历史误差与滤波角速度。
  - `ServoOutput compute(const calibration::CameraModel& model, calibration::Point2d target_px, calibration::Point2d ref_px, std::uint64_t obs_ns, std::uint64_t now_ns, double roll_rad = 0.0, float gain_scale = 1.0f);`
  - **硬安全规则**：
    - `model` 无效 → `reset()` + `HoldUncalibrated` + `{0, 0}`；
    - `expected_calibration_id.empty()` 或 `model.calibration_id() != expected_calibration_id` → `reset()` + `HoldCalibMismatch` + `{0, 0}`；
    - `now_ns < obs_ns` 或 `now_ns - obs_ns > max_age_ns` → `reset()` + `HoldStale` + `{0, 0}`；
    - 非有限输入、发散去畸变、`gain_scale` 非法（`< 0` 或非有限） → `reset()` + `HoldInvalidInput` + `{0, 0}`；
    - 速率换算为 `0.1 deg/s`（`std::llround` 后钳位到 `[-max_rate_ddeg_s, max_rate_ddeg_s]` 再转 `int16_t`，防止溢出）。

## 4. 离线验证与闭环仿真门槛（`tests/servo/test_visual_servo.cpp`）

1. **畸变往返精度**：广角 FL2.8 参数（非零 `k1, k2, p1, p2, k3`）网格点正反投影往返 RMS `< 1e-4 px`（含 `rotate_180` / `mirror_x`）。
2. **五点方向矩阵与滚转补偿**：中心/左/右/上/下 × 3 次符号 100% 正确；`roll = 30°` 倾斜补偿准确；未标定/`calibration_id` 错配/`yaw_sign==0`/NaN 全部返回 `Hold*` 且速率 `{0, 0}`。
3. **2D 云台运动学闭环仿真（含 60 ms 视觉延迟、30 Hz 观测 + 100 Hz `Gate`）**：
   - 左右上下初始偏差约 20% 画幅，各 5 次共 **20 次阶跃**：**20/20** 在 `2.0 s` 内进入 `±5%` 并持续 `0.5 s`；
   - 匀速移动目标 A/B 对照：`FeedforwardLatencyComp` 稳态误差低于 `ProportionalDeadzone` 且无发散；
4. **端到端安全链**（`ByteTracker → SubjectSelector → VisualServo → Gate`）：300 ms 卡顿、双人交叉、取消后旧 `epoch` 晚到（复用 `track_id`）、软限位越界，**禁止运动态新增非零输出 = 0**。
5. Docker `edgevision-pocket-host:p0` 下 `host none` 与 `host address` 全量 CTest **15/15** 通过，0 警告、0 泄漏。
