# E4　开源视频检测/跟踪/交叉遮挡验证与 Cortex-A55 第二轮 NEON 优化工单

- **推荐执行档位**：`L3-high`（`gpt-6.2-sol high`）→ `L4-high` 只读审计（`gpt-6.3-astra high`）
- **基线提交**：`d4f5be0`（`main`）
- **目标平台**：Host 离线单测 + RDK X5 V1.0（Cortex-A55 aarch64 NEON + BPU YOLO11n）

## 1. 文件归属与禁止修改边界

- **允许修改 / 新增**：
  - `src/inference/yolo_postprocess.hpp`、`src/inference/yolo_postprocess.cpp`
  - `src/inference/bpu_yolo.cpp`
  - `src/app/studio_bridge.cpp`
  - `src/app/record_bench.cpp`
  - `src/tracking/track_eval.hpp`、`src/tracking/track_eval.cpp`
  - `src/app/video_eval.cpp`
  - `tests/inference/test_yolo_postprocess.cpp`
  - `tests/identity/test_track_eval.cpp`
  - `CMakeLists.txt`
- **禁止修改**：`EdgeVision-RK/**`、`先飞云台/**`、`docs/ROADMAP.md`、`docs/tasks/P0..P8`、`docs/reviews/**`、`docs/site/**`、`configs/hardware/hardware.yaml`（必须保持 `motion_authorized: false`, `start_state: observe`）。
- **禁止事项**：不得在仓内提交视频/模型/图片/密钥文件；不得打开真实 `/dev/ttyS1`；在 Windows 沙箱内如 `pwsh` 不可用无需强行跑 Docker/SSH，直接做好代码实现与可编译性自查。

## 2. 第二轮 Cortex-A55 NEON 性能优化要求

### 2.1 `src/inference/yolo_postprocess.{hpp,cpp}`
1. **ARM64 NEON 融合有限值检查 + 单遍 `classes` 扫描**：
   - `#if defined(__ARM_NEON) || defined(__aarch64__)` 下引入 `<arm_neon.h>`，实现 `has_nonfinite(const float* data, std::size_t count)`：使用 `vld1q_f32` + `vreinterpretq_u32_f32`（无 strict-aliasing UB、安全非对齐加载）+ `vandq_u32(..., vdupq_n_u32(0x7F800000u))` + `vceqq_u32` + `vorrq_u32`，4 路展开（每次 16 float）加标量尾部循环；非 ARM 平台提供等价标量回退。
   - 对 3 个 `classes` 张量融合 Pass 1（finite 检查）与 Pass 2（候选筛选）：逐 cell（`80` float = 5 个 NEON 向量，常驻 L1）同时检查有限性与 `scores[0] >= threshold_logit && max(scores[1..79]) <= scores[0]`（严格保持 `std::max_element(scores, scores + 80) == scores` 的平手规则，即下标 `0` 相等时也保留）。记录 `(level, cell)` 到预留容量的 `candidate_cells`。
   - 对 3 个 `boxes` 张量调用 `has_nonfinite`。
   - 若 6 个张量任一元素非有限（NaN / ±Inf），立即返回 `{YoloResult::Status::nonfinite_tensor, {}}`。
   - 仅对 `candidate_cells` 按原 level/cell 顺序执行 DFL 解码，保持 `std::reverse` + `std::stable_sort` + NMS + 裁剪逻辑与数值行为逐位一致。
2. **拆分常量 letterbox padding 与逐帧拷入**：
   - 新增声明与实现：
     - `void init_letterbox_nv12_padding_640x640(std::uint8_t* destination, std::size_t destination_size);`（仅写 Y 顶部/底部 `125` 与 UV 顶部/底部 `128` 填充区；若 `!destination || destination_size != yolo_input_bytes` 直接返回）。
     - `bool copy_nv12_640x360_into_letterbox_640x640(Nv12View source, std::uint8_t* destination, std::size_t destination_size);`（校验参数与边界后仅拷入有效 `640×360` Y 与 `640×180` UV 行）。
   - 保留 `letterbox_nv12_640x360_to_640x640()` 调用上述两函数，保持向后兼容。
3. **NEON `rotate_nv12_180`**：
   - 新增声明与实现：
     - `bool rotate_nv12_180(const std::uint8_t* src, std::uint8_t* dst, int width, int height);`
   - 拒绝空指针、`src == dst`、非正尺寸或奇数宽高（返回 `false`）。
   - Y 平面按字节逆序（NEON: `vld1q_u8` + `vrev64q_u8` + `vextq_u8(v, v, 8)` + `vst1q_u8`，尾部/标量回退）；UV 平面按 `uint16_t` 成对逆序以严格保持 `(U, V)` 字节顺序（NEON: `vld1q_u16` + `vrev64q_u16` + `vextq_u16(v, v, 4)` + `vst1q_u16`，尾部/标量 `memcpy` 回退）。

### 2.2 `src/inference/bpu_yolo.cpp`
- 在 `BpuYoloDetector::Impl::init()` 分配完 `input` 后调用一次 `init_letterbox_nv12_padding_640x640(...)` 并执行一次 `hbSysFlushMem(&input.sysMem[0], HB_SYS_MEM_CACHE_CLEAN)`。
- 在 `BpuYoloDetector::detect()` 中将 `letterbox_nv12_640x360_to_640x640(...)` 替换为 `copy_nv12_640x360_into_letterbox_640x640(...)`，消除每帧 `268.8 KB × 30 FPS` 冗余 `memset`。

### 2.3 `src/app/studio_bridge.cpp`
- 在 `Studio::process()` 中用 `inference::rotate_nv12_180(frame_->nv12.data(), upright_.data(), width, height)` 替代手写 `std::reverse_copy` 与标量 UV 循环（检查返回值失败时抛异常）。
- 在 `run()` 主循环中调整为：**先尝试取帧并处理** `capture.frames.try_take()`，再调用 `command_input(studio, pending, processed_frame ? 0 : 10)`，避免帧处理排在 `15 ms` 的 `poll()` 超时之后，同时空闲态保持低 CPU。

### 2.4 `src/app/record_bench.cpp`
- 在 `Capture` 增加 `pocket::common::FramePool detection_pool_{4, pocket::inference::yolo_frame_bytes};`，并将 `owned_frame(lease, yolo_width, yolo_height, &detection_pool_)` 接入池化复用。

## 3. 开源视频跟踪与交叉遮挡评测引擎

### 3.1 `src/tracking/track_eval.{hpp,cpp}`（跨平台纯 C++17，挂入 `pocket_tracking`）
- 定义轻量输入结构 `EvalFrame { std::uint64_t frame_idx; std::uint64_t pts_ns; std::vector<Detection> detections; }`。
- 定义输出事件结构：
  - `OcclusionRecovery { std::uint64_t track_id; std::uint64_t lost_frame; std::uint64_t recovered_frame; std::uint64_t gap_frames; double gap_ms; }`
    - 统计规则：已确认 `track_id` 在 `prev_frame` 出现、消失至少 1 帧（`curr_frame - prev_frame > 1`）后以同一 `track_id` 再次出现。
  - `CrossingEvent { std::uint64_t track_a; std::uint64_t track_b; std::uint64_t start_frame; std::uint64_t peak_frame; std::uint64_t end_frame; double peak_iou; bool crossed_ambiguity_thresh; bool a_survived_after; bool b_survived_after; }`
    - 统计规则：任意有序对 `(min(a,b), max(a,b))` 在连续窗口内 `IoU >= 0.25` 计为一次交叉/近距离重叠事件；同时记录 `peak_iou >= 0.45` 标志及事件结束后 `10` 帧内两目标是否仍被观测。
  - `SafetyReplaySummary { std::string mode; std::uint64_t selected_track_id; std::uint64_t select_frame; std::uint64_t frames_replayed; std::uint64_t locked_frames; std::uint64_t hold_frame; std::string hold_reason; std::uint64_t false_authorizations; std::uint64_t expired_overrides; std::uint64_t revivals_after_revoke; bool tracker_id_persisted_after_hold; }`
    - 覆盖 **P3-B 三模式回放**：`normal`（全帧）、`skip2`（隔帧抽样）、`stall300`（在锁定后第 3 帧或中段帧注入 `+300 ms` 观测年龄）。
    - 在首个有确认轨迹的帧（或调用方指定 `select_frame`）调用 `SubjectSelector::select()` 选中最高分或最大面积目标（避免歧义重叠点）。
    - 若发生撤权进入 `Hold`，用旧 `epoch` 和当前 `epoch` 各尝试一次后续帧回灌，验证 `false_authorizations == 0`、`expired_overrides == 0`、`revivals_after_revoke == 0`；并记录撤权后 `ByteTracker` 是否仍持续观测原 `track_id`（`tracker_id_persisted_after_hold`）。
- 导出 `TrackEvalReport evaluate_track_sequence(const std::vector<EvalFrame>& frames, const TrackEvalOptions& opts = {});`（包含总帧数、总检测数、有人帧数、唯一确认 ID 数、每帧轨迹列表供导出 CSV/JSONL、遮挡恢复列表、交叉事件列表、3 模式安全回放汇总）。

### 3.2 `src/app/video_eval.cpp`（仅 `if(POCKET_ENABLE_X5_SDK)` 下编译为 `pocket_video_eval`）
- 依赖：`src/inference/bpu_yolo.cpp`、`pocket_yolo_postprocess`、`pocket_tracking`、`pocket_imaging`、`pocket_servo`、`${x5_dnn}`、`${x5_hbmem}`（**不**依赖相机/VPF/VPU）。
- CLI：`pocket_video_eval --nv12-stream <FILE|-> --out <DIR> [--fps 30] [--model PATH] [--max-frames N] [--select-frame IDX]`
  - `--nv12-stream -` 从 `stdin` 二进制流读取（使用 `std::fread` 处理短读/管道 EOF，遇到不足一帧的干净尾部截断停止而非报错）。
  - 逐帧读取 packed `640×360` NV12（`345,600` 字节），运行 `BpuYoloDetector::detect()`，仅保留 `class_id == 0`（person），累计 `letterbox_ms` / `infer_ms` / `postprocess_ms` / `total_ms`（输出 `p50/p95/p99/max`）。
  - 完成后调用 `evaluate_track_sequence(...)`，并运行 `FramingAnchor`（`BboxBaseline`）与 `VisualServo`（nominal `IMX415-FL2.8`）记录构图规划统计（只算不动，绝不打开串口）。
  - 输出到 `<out>/`：
    - `tracks.csv`：`frame_idx,pts_ms,track_id,score,x1,y1,x2,y2,locked,selector_state`
    - `detections.jsonl`：每帧一行 JSON（`frame_idx`, `pts_ms`, `detections`, `tracks`, `locked_id`, `selector_state`）
    - `events.json`：完整汇总（视频参数、各阶段耗时统计、唯一 ID 数、遮挡恢复事件、交叉事件、3 模式 P3-B 安全回放结果、构图/伺服统计）。

### 3.3 `CMakeLists.txt` 与单元测试
- 将 `src/tracking/track_eval.cpp` 加入 `pocket_tracking`。
- `if(POCKET_ENABLE_X5_SDK)` 下注册 `pocket_video_eval`。
- 新增 `tests/identity/test_track_eval.cpp` 并注册 CTest `track_eval`：覆盖遮挡恢复（单帧与多帧 gap）、交叉事件（`IoU >= 0.25` / `>= 0.45` 及存活统计）、P3-B 三模式安全回放（确认 0 误授权、0 过期覆盖、0 撤权后复活）及空输入边界。
- 扩展 `tests/inference/test_yolo_postprocess.cpp`：覆盖 `init_letterbox_nv12_padding_640x640` + `copy_nv12_640x360_into_letterbox_640x640`、`rotate_nv12_180`（`640×360`、`18×6` 尾部覆盖、奇尺寸/空指针/原地 aliasing 拒绝）、class-0 平手 tie-break（`scores[0] == scores[7]` 应保留），以及在 SIMD 边界与尾部下标处注入 `NaN` / `+Inf` / `-Inf`（覆盖 `classes` 与 `boxes` 张量）。

## 4. 验收标准
- 编译：`Release` + `-Wall -Wextra -Werror` 零警告零错误。
- 测试：全量 CTest `23/23`（新增 `track_eval`）通过；`pocket_vision_bench --parity` 真实多人帧 `unmatched == 0`、`min_iou >= 0.999`。
- 实测：4 段开源视频在 X5 上端到端完成评测并生成 `events.json`、`tracks.csv`、`detections.jsonl` 与诊断叠框关键帧。
- 性能：对比 E3（`profile_after.json`）与 C3（`postprocess P50 9.98 ms`），如实记录优化前后 X5 数据。
