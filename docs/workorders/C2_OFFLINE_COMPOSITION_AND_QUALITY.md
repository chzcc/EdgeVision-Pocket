# 工单 C2（离线）：眼线构图锚点与 NV12 Y 平面清晰度评价

> 状态：✅ 离线完成（Docker Release & ASan/LSan 16/16，已修复 `L4-high` 终审指出的时钟回退兜底锁存；待 X5 实拍与 AFM 实测）　·　推荐档位：`L3-med`　·　对应清单：[P3 主角跟踪](../tasks/P3_TRACKING.md) · [P7 质量与发布](../tasks/P7_QUALITY.md)

## 1. 目标

在无硬件与无姿态模型条件下，提前落地：
1. `FramingAnchor`：支持眼线构图预设（默认 50%/35%）、双眼中点定位、转身时肩部相对偏移兜底（降增益 + 1.5s 超时失效）与人体框基线 A/B 对照；
2. `SharpnessEvaluator`：纯 NV12 **Y 平面**清晰度计算（严禁 NV12→BGR 转换，严格支持 `stride >= width`）、X5 ISP 15×15 AFM 网格面积加权聚合、清晰度三分类及混淆矩阵/平衡准确率统计。

## 2. 严格文件边界

- **允许新建/修改**：
  - `src/composition/framing_anchor.hpp`
  - `src/composition/framing_anchor.cpp`
  - `src/quality/sharpness.hpp`
  - `src/quality/sharpness.cpp`
  - `tests/composition/test_composition_quality.cpp`
  - `CMakeLists.txt`（新增静态库 `pocket_imaging` 与跨平台 CTest `composition_quality`）
  - `scripts/test_native.sh`（将新增文件加入 `sha256sum` 校验列表）
- **禁止修改**：`AGENTS.md`、`docs/**`、`configs/**`、`src/control/**`、`src/gimbal/**`、`src/tracking/**`、`src/calibration/**`。

## 3. 设计要求

### 3.1 `pocket::composition::FramingAnchor`（`src/composition/framing_anchor.{hpp,cpp}`）
- `struct Keypoint { float x{}; float y{}; float score{}; };`
- `struct PoseKeypoints { Keypoint left_eye, right_eye, nose, left_shoulder, right_shoulder; };`
- `enum class FramingPreset { CenterEyeLine, LeftThird, RightThird };`
  - `CenterEyeLine`: `(0.50, 0.35)`；`LeftThird`: `(0.33, 0.35)`；`RightThird`: `(0.67, 0.35)`。
- `enum class AnchorMode { EyeLineWithShoulderFallback, BboxBaseline };`
- `enum class AnchorSource { EyeMidpoint, ShoulderFallback, BboxBaseline, Expired, Invalid };`
- `struct AnchorResult { AnchorSource source{AnchorSource::Invalid}; tracking::Point2f anchor_px{}; float gain_scale{0.0f}; bool valid{false}; };`
- `struct AnchorConfig { AnchorMode mode{AnchorMode::EyeLineWithShoulderFallback}; float min_eye_score{0.5f}; float min_shoulder_score{0.4f}; float fallback_gain_scale{0.5f}; std::uint64_t max_fallback_ns{1'500'000'000}; };`
- 关键规则：
  - `BboxBaseline` 模式显式返回 `AnchorSource::BboxBaseline`（人体框中心、`gain_scale = 1.0f`），绝不伪装为眼线版；
  - `EyeLineWithShoulderFallback` 模式：双眼置信度均达标且坐标有限时取双眼中点，刷新历史 `eye_minus_shoulder_offset` 与 `last_eye_ns`；双眼不可靠但曾有历史偏移且双肩达标时进入 `ShoulderFallback`（`gain_scale = fallback_gain_scale`），超过 `max_fallback_ns` 立即返回 `Expired`、`valid = false`、`gain_scale = 0.0f`；无历史偏移或输入非法返回 `Invalid`；
  - `reset()` 清除历史眼肩偏移与时间记录。
  - `preset_reference_px(FramingPreset preset, int width, int height)` 返回归一化预设在画幅中的像素参考点。

### 3.2 `pocket::quality::SharpnessEvaluator`（`src/quality/sharpness.{hpp,cpp}`）
- `struct Rect { int x{}; int y{}; int w{}; int h{}; };`
- `enum class SharpnessLabel { Sharp, BlurSuspect, LowTexture, InvalidRoi };`
- `struct SharpnessMetrics { double laplacian_var{}; double tenengrad_mean{}; double contrast_std{}; SharpnessLabel label{SharpnessLabel::InvalidRoi}; };`
- `struct SharpnessThresholds { double low_texture_std{6.0}; double blur_laplacian_var{80.0}; };`
- 核心函数（纯 Y 平面，零 BGR 转换）：
  - `SharpnessMetrics evaluate_y_plane(const std::uint8_t* y_plane, int width, int height, int stride, Rect roi, SharpnessThresholds thresholds = {})`：严格校验 `y_plane != nullptr`、`width >= 3`、`height >= 3`、`stride >= width`，ROI 裁剪到有效画幅并保证内部 3×3 卷积窗口不越界（裁剪后不足 3×3 返回 `InvalidRoi`）。
  - `std::optional<double> aggregate_afm_grid(const std::array<double, 225>& grid_15x15, int img_w, int img_h, Rect roi)`：将 ROI 按重叠面积加权聚合到 15×15 AFM 网格；ROI 非法/无有效交集或网格含非有限值返回 `std::nullopt`。
  - 混淆矩阵统计 `struct ConfusionMatrix { int tp{}, fn{}, fp{}, tn{}; double balanced_accuracy() const; double false_reject_rate() const; };`（除零安全返回 `0.0`）。

## 4. 离线单测门槛（`tests/composition/test_composition_quality.cpp`）

1. 预设参考点核验（中心 50%/35%、左/右三分位）。
2. 双眼中点锚定、起立高度变化下眼点稳定性、转身进入肩部兜底（`gain_scale = 0.5f`）、超过 `1.5s` 返回 `Expired`、`reset()` 后无历史偏移返回 `Invalid`、`BboxBaseline` 显式标记。
3. 清晰度对比：锐利棋盘格 (`Sharp`) > 盒式模糊 (`BlurSuspect`)，纯色 (`LowTexture`)；验证 `stride == width` 与 `stride == width + 64` 填充垃圾字节时输出**逐项完全一致**。
4. 15×15 AFM 网格精确重叠面积加权测试（含跨格子边界与局部 ROI）；越界/负尺寸/空指针 ROI 返回 `InvalidRoi`/`std::nullopt` 零越界。
5. 混淆矩阵与平衡准确率边界（含分母为 0）。
6. Docker `edgevision-pocket-host:p0` 下 `host none` 与 `host address` 全量 CTest **16/16** 通过，0 警告、0 泄漏。
