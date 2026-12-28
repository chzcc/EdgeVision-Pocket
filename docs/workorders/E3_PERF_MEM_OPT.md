# 工单 E3 — Cortex-A55 CPU 与内存热点性能优化（附实机 A/B 基线）

> 所属阶段：**Stage E — 性能与内存优化（PERF-1）**  
> 执行档位：`L3-high` 实现 → `L4-high` 只读审计  
> 目标：针对 **RDK X5 实机 `/proc` 分线程采样** 定位出的真实 CPU / 内存热点进行手术式优化，不牺牲任何精度、安全与 `FrameLease` 守恒；优化完成后在 X5 用完全相同的 30 s 采样脚本复测 A/B。

---

## 1. X5 优化前实测基线（`f216f8b`，Release）

- **`pocket_studio_bridge`（30 s 实时 ISP + BPU + 清晰度 + JPEG）**：
  - 总 CPU：**`75.27%`**（`utime=20.89s`, `stime=1.71s`），**主线程独占 `62.78%`（占总 CPU 83.4%）**，DNN 6 工作线程合计 `~9.72%`，采集线程 `1.40%`；
  - 内存：`VmRSS 17,708 → 18,580 KiB`，`VmHWM 22,364 KiB`，`minflt=437`，`FD=73`，`temp=71.23°C`，`bpu_ms_p50=10.235 ms`，`live_jpg=33,201 B`，`live.nv12=true`（每秒额外写 ~3.5 MB 未被 Python 读取的文件！）。
- **`pocket_record_bench`（30 s 实时 ISP + BPU + 1080p VPU H.264）**：
  - 总 CPU：**`106.94%`**（`utime=21.73s`, `stime=5.24s`），推理线程 `32.63%`，采集+拷贝线程 `17.25%`，录像线程 `13.05%`，DNN 6 工作线程合计 `~37.15%`；
  - 内存：`VmRSS 28,572 → 29,444 KiB`，`VmHWM 29,444 KiB`，`minflt=433`，`FD=105`，`temp=74.36°C`，`capture_frames=924`，`bpu_frames=923`，`encoded_frames=900`，`dropped=0`。

---

## 2. 五项定向优化任务

### Opt 1：`src/quality/sharpness.cpp`（消除逐像素 `double` 除法）
- 原实现 `Moments::add()` 在每个像素上对 `intensity` 和 `laplacian` 各执行一次 64 位浮点除法（`mean += delta / ++count`），且内循环含逐像素边界 `if` 分支。
- **优化方案**：
  - 拆分“边框行/列（仅累加亮度）”与“内部像素（`[roi.y+1, roi.y+roi.h-1) × [roi.x+1, roi.x+roi.w-1)`，无分支）”；
  - 改用 `std::uint64_t` / `std::int64_t` 精确整数和累加：`sum_y`, `sum_y2`（8-bit 像素，`640×360×255² < 1.5e10`，远小于 `uint64_t` 上限 `1.84e19`）、`sum_lap`, `sum_lap2`（Laplacian 范围 `[-1020, +1020]`，`640×360×1020² < 2.4e11`）、`grad_sum`（Sobel `gx²+gy² <= 2×1020²`，总和 `< 5e11`；如 ROI 极大则按行/块校验或用 `double`/`__uint128_t` 防溢出，首选精确 `int64_t`/`uint64_t` 并加溢出安全边界）；
  - 仅在循环结束时计算一次方差 `std::max(0.0, (double(sum2) - double(sum) * double(sum) / n) / n)`。
- **验收**：`SharpnessMetrics` 与原数学定义误差 `< 1e-6`，`tests/composition/test_composition_quality.cpp` 全部通过。

### Opt 2：`src/common/frame_pool.hpp`（新增固定容量可复用帧缓冲池）+ `tests/common/test_frame_pool.cpp` + `CMakeLists.txt`
- 头文件实现 `pocket::common::FramePool`，返回 `record::FramePtr`（`std::shared_ptr<record::Frame>`）：
  - 内部 `std::shared_ptr<State>` 持有 `mutex` + `std::vector<std::unique_ptr<record::Frame>> free_` + `capacity` + `frame_bytes`；
  - 自定义 deleter 通过 `std::weak_ptr<State>` 回收归还的 `Frame`（**若池已销毁而外部仍持有 `FramePtr`，安全直接释放，零 UAF！**）；
  - 超出 `capacity` 时回退临时分配且归还时直接释放（保证内存严格有界，不发生无界膨胀）；
  - 提供简单统计接口 `stats()`（`acquired`, `reused`, `allocated`, `returned`）。
- 在 `tests/common/test_frame_pool.cpp` 编写单测并在 `CMakeLists.txt` 注册 CTest `frame_pool`：覆盖指针复用证明、容量上限有界回退、多线程并发借还、池先析构后 `FramePtr` 安全释放。

### Opt 3：`src/app/studio_bridge.cpp`（主线程 `62.78%` → 目标大幅下降）
1. **复用 `FramePool`**：为 `640×360` 检测帧（容量 4）和 `1920×1080` 录像帧（容量 6）建立 `FramePool`；`copy_frame()` 在 `plane.stride == w` 时走单次连续 `std::memcpy` 快路径。
2. **持久化 `JpegPublisher` 类**：构造时初始化 `jpeg_compress_struct`、`jpeg_std_error`、质量 `78` 与 `JCS_YCbCr` 参数，复用内部行缓冲 `std::array<JSAMPLE, width * 3>`；每帧仅 `jpeg_stdio_dest` + `jpeg_start_compress` + `jpeg_write_scanlines` + `jpeg_finish_compress`（`setjmp`/`longjmp` 错误分支确保 `FILE*` 关闭且状态安全重置）。内层打包循环改为 **每次处理 2 个像素共享 `(u, v)`**，消除逐像素 `x & ~1`。
3. **默认关闭冗余 `live.nv12` 落盘**：新增可选 CLI 参数 `--write-nv12`（默认 `false`），节省每秒 ~3.5 MB 冗余 tmpfs 写入（`web/server.py` 只读取 `live.jpg`，从不读取 `live.nv12`）。
4. **清晰度评估降频至 10 Hz**：将 `SharpnessEvaluator::evaluate_y_plane()` 移至 `telemetry()` 中仅在新帧发布时计算一次（前端遥测本身为 10 Hz，消除 2/3 无效重复计算！）。
5. **优化 180° NV12 翻转**：Y 平面用 `std::reverse_copy` 或 64-bit 分块翻转；UV 平面按 `uint16_t` 成对翻转（保持 `U/V` 色度顺序不交换！）。
6. **主循环空闲降唤醒**：`poll(&input, 1, 15)`（从 `5 ms` 放宽至 `15 ms`，降低空转系统调用，仍远小于 100 ms 遥测周期）。

### Opt 4：`src/app/record_bench.cpp`
- 为 `owned_frame()` 接入 `FramePool`（`1920×1080` NV12，容量 8），并在 `stride == width` 时走单次连续 `std::memcpy` 快路径，消除持续 `~93 MB/s` 堆分配/释放抖动与内核缺页开销。

### Opt 5：`src/inference/yolo_postprocess.cpp`
- 在 `copy_rows()` 中增加 `plane.stride == yolo_width` 连续单次 `std::memcpy` 快路径；
- 在 `decode()` 中对 `candidates.reserve(64)` 预分配，避免小向量多次扩容。

---

## 3. 文件范围与红线

### 仅允许修改 / 新增
1. `src/common/frame_pool.hpp`（新增）
2. `src/quality/sharpness.cpp`
3. `src/inference/yolo_postprocess.cpp`
4. `src/app/studio_bridge.cpp`
5. `src/app/record_bench.cpp`
6. `tests/common/test_frame_pool.cpp`（新增）
7. `CMakeLists.txt`（仅新增 `test_frame_pool` CTest 与依赖）

### 严禁修改 / 严禁操作
- 禁止修改 `AGENTS.md`、`docs/*`、`configs/*`、`web/*`、`src/media/*`、`src/inference/bpu_yolo.*`、`src/record/*`、`src/control/*`、`src/gimbal/*`。
- 禁止改变任何对外 JSON 接口或 `FrameLease` 语义；全部自有 C++17 代码必须保持 `-Wall -Wextra -Werror` 零告警。
- 完成后简洁汇报修改文件清单与关键设计（≤ 250 字）。
