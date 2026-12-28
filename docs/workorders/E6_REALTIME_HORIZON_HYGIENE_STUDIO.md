# E6 工单：30 FPS 地平线/EIS 实时化、严格零警告编译与 Live Studio v3 同步

**目标**：在不改动硬件安全策略、不触碰 `docs/site/**` 的前提下，通过行主序 ARM64 NEON 垂直滑窗消除 `HorizonEstimator` 的 L1D Cache 抖动、移除 `EisStabilizer` 逐帧堆分配、为 `pocket_app` 增加可配置 `--horizon-stride`、消除 GCC 11/12 `-O3 -Wall -Wextra -Werror` 下 `std::optional` 误报（PR104982），并将 Live Studio 看板（`web/milestones_data.py`）同步到 E3–E6 最新真实数据。

## 硬性约束与边界

1. **禁止修改**：`docs/site/**`、`docs/EdgeVision-Pocket-Phase0/**`、`EdgeVision-RK/**`、`先飞云台/**`、`docs/tasks/P0..P8`、`configs/hardware/hardware.yaml`（保持 `motion_authorized: false`, `start_state: observe`）。
2. **禁止在 Windows 沙盒中搜索编译器、Docker 或 SSH**；所有编译、CTest 与 RDK X5 实机验证由 Antigravity 主会话负责执行。
3. **严禁虚构或修饰指标**：所有写入 `web/milestones_data.py` 的数字必须与 `docs/reviews/` 实测记录逐项一致，并诚实区分真机已验证、开源视频/宿主机仿真已验证、定焦硬件阻塞与待现场实拍。
4. **C++17 严格兼容**：禁止使用 C++20 特性（如 lambda 捕获结构化绑定）。

---

## 任务 1：`HorizonEstimator` 行主序垂直滑窗 + ARM64 NEON + 快速 Sobel

修改 `src/stabilization/horizon_estimator.hpp` 与 `src/stabilization/horizon_estimator.cpp`：

1. 在 `HorizonEstimator` 类私有成员中新增 `std::vector<float> col_sum_;`，避免稳态逐帧堆分配。
2. 2×2 下采样阶段增加 `#if defined(__ARM_NEON)` 向量化快路径（每次读取两行各 16 字节 `vld1q_u8`，使用 `vpaddlq_u8` → `vaddq_u16` → `vmovl_u16` → `vcvtq_f32_u32` → `vmulq_n_f32(..., 0.25f)` → `vst1q_f32` 输出 8 个 `float`），末尾不足 16 字节部分走精确标量尾循环；非 NEON 平台保留原精确标量路径。注意 `stride` 与指针地址不保证 16 字节对齐，必须使用非对齐加载/存储 intrinsics（`vld1q_u8`/`vst1q_f32` 在 ARM64 安全）。
3. 水平滤波简化为连续行 `blur_row(const float* src, float* dst, int extent)`（移除 `step` 乘法）。保持 `box_r = 2`、端点复制边界与 `inv = 0.2f` 语义完全一致：
   - 初始窗口 `sum = 3 * src[0] + src[1] + src[2]`（或等效 `for (k = -2; k <= 2) sum += src[max(k, 0)]`）；
   - `i = 0..1`：左端复制 `src[0]`；
   - `i = 2..extent-4`：标准滑窗 `src[i + 3] - src[i - 2]`；
   - `i = extent-3..extent-1`：右端复制 `src[extent - 1]`（确保 `extent >= 5` 边界绝不越界读）。
4. 将原跨步列主序 `blur_line(..., h2, w2)` 替换为**行主序垂直滑窗** `blur_vertical(const float* src, float* dst, int w, int h, std::vector<float>& col_sum)`：
   - `col_sum.resize(static_cast<std::size_t>(w));`
   - 初始化（`h >= 5`，端点复制 `box_r = 2`）：
     `col_sum[x] = 3.0f * src[x] + src[w + x] + src[2 * w + x]`；
   - 循环 `y = 0 .. h - 1`：
     - 写出当前行：`dst[y * w + x] = col_sum[x] * inv`；
     - 若 `y + 1 < h`，按行更新滑动和：
       `add_row = std::min(y + box_r + 1, h - 1)`，
       `sub_row = std::max(y - box_r, 0)`，
       `col_sum[x] += src[add_row * w + x] - src[sub_row * w + x]`。
   - 在 `#if defined(__ARM_NEON)` 下对内层连续 `x` 循环以 4 个 `float` 为步长向量化（`vld1q_f32`、`vmulq_n_f32`、`vst1q_f32`、`vaddq_f32`、`vsubq_f32`），末尾不足 4 个元素走精确标量尾循环；非 NEON 保留精确标量实现。
   - 核验 `y = 0, 1, 2, h-3, h-2, h-1` 时窗口行数均为 5 且端点复制与原 `blur_line` 完全一致（例如 `y = 0` 使用 `{0,0,0,1,2}`，`y = 0→1` 减去 `row 0` 加上 `row 3` 得到 `{0,0,1,2,3}`，`y = h-2→h-1` 减去 `row h-4` 加上 `row h-1` 得到 `{h-3,h-2,h-1,h-1,h-1}`）。
   - 三遍 `box_pass` 继续复用 `down_`、`tmp_`、`smooth_`、`col_sum_`，确保稳态零堆分配。
5. Sobel 与直方图循环中，使用 `float gx, gy;` 与 `const float grad_sq = gx * gx + gy * gy;` 做预滤（`grad_sq <= 144.0f`），将 `std::hypot(gx, gy)` 替换为 `std::sqrt(static_cast<double>(grad_sq))`（输入 `[0,255]` 时 `|gx|,|gy| <= 1020`，无上溢/下溢风险）。保持 `edge_pixels >= 20`、`confidence >= 0.25`、`max_error_deg <= 0.1°`、`40°` 与弱纹理拒绝及 ROI 排除语义不变。

---

## 任务 2：`EisStabilizer` 栈上 `x_map` 零堆分配（保持 `const` 与线程安全）

修改 `src/eis/eis_stabilizer.cpp`：

1. 在 `crop_and_resize_y_plane()` 与 `crop_and_resize_nv12()` 中，移除每次调用的无条件 `std::vector<int> x_map(width)` 堆分配：
   - 定义 `constexpr int kStackMapCap = 2048;`；
   - 当 `width <= kStackMapCap` 时使用局部栈数组 `std::array<int, kStackMapCap> stack_map{};`，将 `int* x_map` 指针传入 `resize_plane`；
   - 当 `width > kStackMapCap` 时回退到 `std::vector<int> heap_map(static_cast<std::size_t>(width));` 并传 `heap_map.data()`；
   - 保持 `const` 成员函数签名不变，100% 线程安全。
2. `resize_plane<sample_bytes>` 参数改为 `int* x_map`，在 `sample_bytes == 2` 循环内缓存 `const int sx = x_map[x];` 避免重复下标读取。

---

## 任务 3：`pocket_app.cpp` 增加 `--horizon-stride <N>`

修改 `src/app/pocket_app.cpp`：

1. 在 `Options` 中增加 `int horizon_stride = 3;` 与 `bool has_horizon_stride = false;`。
2. 在 `options()` 解析中支持 `--horizon-stride <N>`：
   - 不允许重复设置；
   - 严格解析为完整十进制整数（拒绝尾随垃圾字符、负号、溢出），限定范围 `1 <= N <= 30`；
   - 参数解析完成后，若 `has_horizon_stride && !result.horizon`，抛出 `std::invalid_argument("--horizon-stride requires --horizon")`。
3. 视觉主循环中维护 `std::uint64_t vision_index = 0;`：
   - 当 `opts.horizon && (vision_index % static_cast<std::uint64_t>(opts.horizon_stride) == 0)` 时执行 `horizon.estimate_y_plane(...)`，否则跳过（第 0 帧立即执行一次）；
   - 每次循环迭代结束前（或取帧处理后）递增 `vision_index`；
   - 维护 `std::size_t horizon_evaluated_frames = 0;`（仅在 `in_window` 内实际运行地平线估计时自增）。
4. 在 `summary.json` 的 `if (opts.horizon)` 分支中新增 `"horizon_stride":<N>,"horizon_evaluated_frames":<count>`，保留原有 `"horizon_ms"` 与 `"horizon_valid_frames"` 字段。
5. 保持 `--demo` 与 `--ab-seconds 60 --record on|off` 100% 向后兼容。

---

## 任务 4：消除 GCC 11/12 `-O3 -Wall -Wextra -Werror` 下 `std::optional` 误报（零抑制编译）

修改以下 3 个文件，将触发 GCC PR104982（`-Werror=maybe-uninitialized`）的私有 `std::optional<T>` 成员替换为显式 `bool has_..._{false}; T ..._{};` 成员对，**所有公共接口签名与状态机语义保持 100% 完全等价**：

1. `src/control/gate.hpp`：
   - `last_joints_` → `bool has_last_joints_{false}; JointAngles last_joints_{};`
   - `last_output_ns_` → `bool has_last_output_ns_{false}; std::uint64_t last_output_ns_{};`
   - `intent_` → `bool has_intent_{false}; Intent intent_{};`
   - 逐一检查 `connect`、`feedback`、`submit`、`decide`、`valid_for_write`、`blocked`、`motion_valid`、`revoke`、`advance` 中所有读写与重置（尤其 `revoke()` 必须清零 `has_intent_ = false; has_last_output_ns_ = false;`）。
2. `src/interaction/gesture_record.hpp` 与 `src/interaction/gesture_record.cpp`：
   - `SelfieSelector::candidate_` → `bool has_candidate_{false}; std::uint64_t candidate_{};`
   - `GestureRecordController::confirm_since_` → `bool has_confirm_since_{false}; std::uint64_t confirm_since_{};`
   - `GestureRecordController::last_update_ns_` → `bool has_last_update_ns_{false}; std::uint64_t last_update_ns_{};`
   - `GestureRecordController::last_toggle_ns_` → `bool has_last_toggle_ns_{false}; std::uint64_t last_toggle_ns_{};`
   - 保留 `cancel(std::optional<std::uint64_t> now_ns = std::nullopt)` 与 `SelfieSelector::update(...)` 返回类型 `std::optional<std::uint64_t>` 不变。特别核验 `SelfieSelector::set_enabled(false)` 清零 `has_candidate_ = false; consecutive_frames_ = 0;`，以及 `GestureRecordController::update()` 与 `cancel()` 中的 `fresh`、`gap_too_large`、`cooldown`、`dwell` 与时间戳边界行为与改动前逐行完全一致。

---

## 任务 5：Live Studio v3 阶段看板同步

修改 `web/index.html`、`web/milestones_data.py` 与 `tests/test_studio_server.py`：

1. `web/index.html` 第 124 行副标题更新为：`Stage A–E6 · P0–P8 全模块与性能优化`。
2. `web/milestones_data.py`：
   - 保持全部 27 个验收编号 `P0-A`..`P8-C` 与过滤词表 `{"hardware", "offline", "pending"}` 不变。
   - 按真实已核验记录更新以下条目（不编造未测项）：
     - `P3-A`：`"开源视频 4 段 3,876 帧 / 7,025 框；30 帧多人 vtest BPU Parity 159/159（min_iou 0.999994）"` / `"开源验证完成，实体场景标注待补"` / `"offline pending"`
     - `P3-B`：`"vtest 54 次遮挡恢复（最大 9 帧 / 1000 ms）、6/6 交叉双存活；错授权/过期覆盖/复活均 0"` / `"开源回放通过，实景跟拍待测"` / `"offline pending"`
     - `P3-C`：`"眼线锚点算法就绪（P4-C 仿真 97.54% vs 人体框 5.09%）"` / `"离线算法完成，实拍待测"` / `"offline pending"`
     - `P4-A`：`"离线 Brown-Conrady RMS 1.64e-7 px；标定 YAML 严格 fail-closed 加载器就绪"` / `"离线通过，实物棋盘格标定延期"` / `"offline pending"`
     - `P4-B`：`"仿真阶跃 20/20，limit_hits=0，unauthorized_outputs=0"` / `"仿真通过，待真机授权阶跃"` / `"offline pending"`
     - `P4-C`：`"眼线版 97.54% vs 人体框 5.09%；60 遮挡 + 60 取消零错选零重启"` / `"仿真通过，待实拍人物"` / `"offline pending"`
     - `P6-A`：`"HorizonEstimator 三遍各向同性 5×5 平滑，0°/5°/−8°/12° 最大误差 0.0504°（X5 E5 7.21 ms）"` / `"算法 X5 已测，手持增稳待拍"` / `"offline pending"`
     - `P6-B`：`"Slow/Standard/Fast 速度档接入 PocketOrchestrator（切换先撤权再限速）"` / `"软件完成，待实机联动"` / `"offline pending"`
     - `P6-C`：`"整机演示 --horizon --eis 集成通过，控制 248/248（>20 ms=0）"` / `"台架演示完成，手持跟拍待拍"` / `"offline pending"`
     - `P7-A`：`"4 档清晰度基准 30/0/0/30（balanced_accuracy=1.0），X5 NEON 1.17 ms"` / `"合成基准 X5 已测，实拍靶标待补"` / `"offline pending"`
     - `P8-A`：`"无执行器恒返回 BlockedNoActuator；仿真 AF-S/AF-C 20/20（最坏 460 ms）"` / `"定焦镜头硬件阻塞（含仿真闭环）"` / `"offline pending"`
     - `P8-B`：`"有限裁切 EIS 高频 RMS −89.5%，保留 0.85/0.85，零黑边，feeds_back_to_gimbal=false"` / `"算法 X5 已测，待实拍验证"` / `"offline pending"`
     - `P8-C`：`"自拍居中 + 手势录像启停各 20/20，1,800 s 负样本零误触，10 组歧义零越权"` / `"状态机完成，待视觉手势头"` / `"offline pending"`
   - 在 `cards` 的 `P7-C` 后追加两张卡片：
     - `E3/E4`（标题 `"NEON 后处理与开源视频评测"`，value `"−87.0%"`，details 包含 `studio_bridge 主线程 CPU 62.78% → 8.15%（−87.0%），总 CPU 75.27% → 21.54%`、`record_bench 总 CPU 106.94% → 98.45%，RSS 29,444 → 27,076 KiB`、`4 段开源视频 3,876 帧 BPU 评测 · 54 次遮挡恢复 · 6/6 交叉双存活`、`sources: [REVIEWS + "E4_VIDEO_EVAL_AND_NEON_REVIEW.md"]`）。
     - `E5/E6`（标题 `"全模块集成与实时化优化"`，value `"26/26"`，details 先填入 E5 已验证基线数值：`X5 原生 Release CTest 26/26 通过`、`P6 Horizon E5 10.48 → 7.21 ms（−31.2%）· E6 待实机回填`、`P7 NEON Sharpness 1.32 → 1.17 ms（−11.7%）· EIS 0.139 + 0.944 ms`、`sources: [REVIEWS + "E5_INTEGRATION_AND_PERF_R3_REVIEW.md"]`；主会话会在 Step 5 用 E6 真机实测数值回填）。
   - 在 `questions` 末尾追加 2 项工程追问（共 6 项）：
     1. 为什么 E4 中满速 `video_eval` 的 `postprocess_ms` 是 `1.87–2.04 ms`，而 30 FPS 实况 `vision_bench` 却是 `8.68 ms`？（基于 `schedutil` `300 MHz–1.5 GHz` 实测解释）
     2. 为什么将 `HorizonEstimator` 的列主序滑窗改为行主序 NEON 垂直滑窗并配合 `--horizon-stride` 解耦？（基于 Cortex-A55 L1D Cache 行抖动与 E5 并发 `14.24 ms` 挤压 30 FPS 帧预算解释）
   - 在 `boundaries` 中追加：`["硬件阻塞", "P8-A 光学自动对焦", "IMX415-FL2.8 为定焦镜头，代码含 fail-closed 阻断与仿真 AF-S/AF-C 20/20"]`。
3. `tests/test_studio_server.py`：
   - 更新卡片 ID 断言为 `["A3", "C1", "C3", "D3", "P7-C", "E3/E4", "E5/E6"]`；
   - 更新追问数量断言为 `len(data["questions"]) == 6`；
   - 保持全部 27 项验收矩阵 ID、Soak 曲线与安全测试断言完整不变。

---

## 完成标准

- 仅修改上述指定文件，无多余改动，无临时文件遗留。
- 输出简明修改清单与每项关键边界说明，供 Antigravity 主会话进行 `L4-high` 审计及 Docker / RDK X5 实机严格编译与验收。
