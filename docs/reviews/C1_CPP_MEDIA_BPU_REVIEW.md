# P1-B-004 闭环与 C1（C++17 单进程硬件 ISP + BPU YOLO11n）评审

> **2026-12-28 · RDK X5 V1.0 实机（经 `codex-lb` 协作 · 全程零 `/dev/ttyS1` 访问、零云台运动、未重启板卡）**

## 1. `codex-lb` 适配、`P1-B-004` 闭环与 `audit_capture.py` 同步（`fd8a1b7`）

- **`codex-lb` 调度适配**：`scripts/dispatch_codex.ps1` 自动从 `User`（回退 `Machine`）环境内存加载 `CODEX_LB_API_KEY`（不打印、不落盘），因当前 key 对 `gpt-6-luna` 返回 `403`，`L1-low`/`L1-med` 映射为 `gpt-6.2-sol/low`；实测 `provider: codex-lb` 返回 `OK`（`exit=0`）。
- **`audit_capture.py` 同步**：接受 `flow_stop` 与 `*vse` 之间的可选完整逆序解绑三元组 `(unbind_isp_vse, unbind_vin_isp, detach_camera)`，兼容旧日志；复核 A1 `settle/round-01` 与 `live_result` 均 `ok:true`（`exit=0`）。
- **`P1-B-004` 闭环（X5 原生三门禁 17/17）**：证据目录 [preflight/20261228T024326Z-x5-p1b004](../../../outputs/edgevision-pocket/preflight/20261228T024326Z-x5-p1b004/summary.json)。

| 构建配置 | 退出码 | CTest 结果 | 耗时 / 关键说明 |
| :--- | ---: | :--- | :--- |
| `x5 none`（Release） | `0` | **17/17** | `Total=5.72 s`，`uart_worker=5.47 s`（`worker_seconds 5.121`） |
| `x5 address`（ASan/LSan） | `0` | **17/17** | `Total=147.62 s`，`uart_worker=60.01 s`（`worker_seconds 59.674`），0 ASan/LSan 报错；`CMakeLists.txt` 设 `TIMEOUT 120` + `POCKET_ASAN=1`、`test_worker.py` 按 ASan 放宽 `wait=12 s / elapsed<90 s`，不放松 30 ms / ≤20 ms 安全断言 |
| `x5 thread`（Full TSan） | `0` | **17/17** | `Total=7.82 s`，`uart_worker=5.90 s`（`worker_seconds 5.543`），0 数据竞争 |

## 2. C1 实现与勘察（`76cc826`）

- **SDK 勘察（[sdk_probe.txt](../../../outputs/edgevision-pocket/C1/20261228T025001Z/sdk_probe.txt)）**：确认板载 `hbDNN 1.24.5_(3.15.55 HBRT)`、`/usr/include/dnn/hb_dnn.h`、`/usr/lib/libdnn.so`，匹配 `yolo11n_detect_bayese_640x640_nv12.bin`（输入 `images [1,3,640,640]` NV12 `614400 B`；输出 6 路 NHWC float32：`output0 [1,80,80,80]`、`480 [1,80,80,64]`、`494 [1,40,40,80]`、`502 [1,40,40,64]`、`516 [1,20,20,80]`、`524 [1,20,20,64]`）。
- **翻转勘察（[flip_probe.txt](../../../outputs/edgevision-pocket/C1/20261228T025001Z/flip_probe.txt)）**：只读核查 `hbn_api.h`、`hbn_isp_api.h`、`vse_cfg.h`、`vin_cfg.h`、`isp_cfg.h` 与 `vp_sensors/imx415`，未发现受支持的 sensor/ISP/VSE 180° 硬件翻转接口；保持 A1 硬件 ISP 管线不变，在软件/几何层使用显式坐标变换（`rotate_detections_180` / `--rotate-180`）。
- **架构收敛**：新增跨平台 `YoloPostProcess`（CTest #18，Docker `host none` / `host address` 均 **18/18**）及受 `POCKET_ENABLE_X5_SDK` 门控的 `X5Camera`（RAII + move-only `FrameLease` + A1 逆序销毁）、`BpuYoloDetector`（`hbSysAllocCachedMem` + `CLEAN/INVALIDATE` 缓存同步）与 `pocket_vision_bench`（单进程 `X5Camera → LatestSlot → BpuYoloDetector → ByteTracker`）。自有 C++17 保持 `-Wall -Wextra -Werror`，第三方 SDK 头通过 `SYSTEM` 隔离。

## 3. 30 图对齐（Parity）与 60 s 单进程实测

证据目录：[C1/20261228T025001Z](../../../outputs/edgevision-pocket/C1/20261228T025001Z/summary.json)

- **30 图对齐（[parity.json](../../../outputs/edgevision-pocket/C1/20261228T025001Z/parity.json)）**：C++ `BpuYoloDetector + YoloPostProcess` vs 系统 Python3/NumPy `1.26.4` 官方参考 `scripts/p2/detect.py`，`30` 张同图 **`64/64` 匹配、未匹配 `0`、`min_iou = 0.999996698`、`max_score_difference = 0`**（远超 `IoU ≥ 0.98` 门槛）。
- **60 s 单进程实测（`summary.json`、`lifecycle.csv`、`fd_targets.tsv`）**：
  - `1,800` 帧、`60.057 s`、**`29.97 FPS`**（门槛 `≥ 25 FPS`）；
  - CPU `76.34%`（单核口径）、RSS **`17.23 MiB`**（峰值 `20.18 MiB`）；
  - `FrameLease`：**`borrowed=3,600 / returned=3,600`、`outstanding=0`、`duplicate_returns=0`、`max_held=1`**，`get_errors=2`（仅首帧前两路各一次 `-43`）；
  - `/proc/self/fd`：`initial=3` → **`steady_start=73` / `steady_end=73`（稳态 0 泄漏）** → `final=10`；对照 [fd_targets.tsv](../../../outputs/edgevision-pocket/C1/20261228T025001Z/fd_targets.tsv)，15 个 `/dmabuf:` 与 `/dev/ion` FD 已全部释放，残留 7 个为 `libdnn`/BPU 进程级单例（`/dev/bpu`、`/dev/bpu_core0`、`/dev/log_{events,main,radio,system}`、`/dev/shm/libcnn`）加 3 个标准/日志 FD；
  - [lifecycle.csv](../../../outputs/edgevision-pocket/C1/20261228T025001Z/lifecycle.csv) 严格按 `flow_pause → flow_stop_begin → flow_stop → unbind_isp_vse → unbind_vin_isp → detach_camera → vse/isp/vin_close → camera_close → flow_close → memory_close → exit_rc,0` 完成销毁。

| 阶段 | P50 (ms) | P95 (ms) | P99 (ms) | Max (ms) |
| :--- | ---: | ---: | ---: | ---: |
| `capture` | 33.07 | 33.26 | 33.41 | 33.68 |
| `letterbox` | 0.20 | 0.20 | 0.25 | 0.38 |
| `infer` | 13.69 | 13.81 | 14.08 | 21.09 |
| `postprocess` | 17.65 | 17.73 | 17.77 | 22.98 |
| `track` | 0.028 | 0.037 | 0.038 | 0.23 |
| `total` | 64.68 | 65.12 | 70.17 | 75.48 |

## 4. `L4-high` 只读审计、加固与复验

- **`L4-high` 审计结论**：**`NO_BLOCKER`**（`src/media/x5_camera.*`、`src/inference/bpu_yolo.*`、`src/inference/yolo_postprocess.*`、`src/app/vision_bench.cpp`、`CMakeLists.txt`）。
- **已落地加固（`76cc826`）**：
  1. `[MAJOR]` `src/inference/bpu_yolo.cpp`：增加 `dma_in_flight` 跟踪；`Task::release()`/`~Task()` 用 `std::exchange(handle, nullptr)` 杜绝 `hbDNNReleaseTask` 失败后二次释放；仅在 `wait_ok || rc == 0` 时清除 `dma_in_flight`；若析构时 DMA 仍可能未停，跳过张量与模型释放并打印告警；
  2. `[MINOR]` `src/media/x5_camera.cpp`：`FrameLease::frame_id()`、`source_timestamp()`、`received_ns()` 增加空指针守卫，与 `nv12()` 保持一致。
- **加固后复验**：
  - Docker `host none` / `host address`（`POCKET_ENABLE_X5_SDK=OFF`）：**均 18/18 通过**（`build-asan 5.09 s`）；
  - X5 `pocket_vision_bench` 构建 + `test_yolo_postprocess` + 5 s 实况冒烟（[C1/20261228T031720Z-audit-fix](../../../outputs/edgevision-pocket/C1/20261228T031720Z-audit-fix/summary.json)）：自有 C++17 **0 告警/错误**、`yolo_postprocess` **1/1**、5 s 实况 **`149` 帧 / `29.48 FPS`**、`FrameLease 298/298`、`outstanding=0`、`duplicate_returns=0`、`FD 73→73`、`lifecycle.csv exit_rc=0`。

## 5. 后续优化记录

- 当前 `postprocess` P50 `17.65 ms` 来自失败关闭的全张量 `std::isfinite` 扫描（约 121 万个 `float32`）。已满足 `29.97 FPS` 与 `IoU 0.999997` 门禁，本轮保留不改；后续 Stage C3/D 可按候选区域或 NEON 向量化 `isfinite` 扫描将其压至 `~1–2 ms`，同步降低端到端延迟与 CPU%。
- `fd_targets.tsv` 中 `final` 剩余 7 个 SDK 单例 FD 属单次进程退出前采样，后续长稳阶段可补多轮同进程重启对照进一步排除累计增长。

## 6. 安全与清理核查

- 全程零 `/dev/ttyS1` 访问、零云台运动、未执行 `reboot`、未改 `/boot` 或 `cam-service.service`。
- X5 残留进程 `NONE`，残留 `/tmp/evp-*` / `/tmp/pocket-*` `NONE`，`cam-service.service: active`，`/dev/ttyS1: free`。
- `~/.ssh/authorized_keys` 已清理临时行与空/CR 行，行数恢复为 `1`，SHA-256 精确匹配基线 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`；本地临时私钥已删除。
