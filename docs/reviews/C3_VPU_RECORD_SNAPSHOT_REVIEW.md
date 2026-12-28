# C3（VPU 1080p 硬编码无框录像、停稳抓拍与背压隔离）评审

> **2026-12-28 · RDK X5 V1.0 实机（经 `codex-lb` 协作 · 全程零 `/dev/ttyS1` 访问、零云台运动、未重启板卡）**

## 1. C1 `YoloPostProcess` 向量化有限值扫描复验（`5381d68`）

- 将全张量 `std::all_of(..., std::isfinite)` 替换为位级无分支 IEEE-754 扫描（`memcpy` + `0x7F800000u` 掩码归约），保留 100% 失败关闭语义并允许 GCC `-O3` 向量化。
- 证据：[c1_postprocess_recheck.json](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/c1_postprocess_recheck.json)。
  - **30 图对齐**：**`64/64` 匹配、未匹配 `0`、`min_iou = 0.999996698`、`max_score_difference = 0`**（无精度损失）；
  - **15 s 实况对比（vs C1 60 s 基线）**：`postprocess` P50 **`17.65 → 9.98 ms`**（**-43.4%**）、P95 **`17.73 → 10.05 ms`**，`29.82 FPS`，CPU `76.34% → 75.60%`，`FD 73→73`，`FrameLease 898/898`；注：`infer` P50 在本轮 15 s 短测中为 `21.42 ms`（基线 `13.69 ms`），总耗时 P50 `64.68 → 64.78 ms`（后续可单独核查 BPU 调度与功耗策略）。

## 2. 板端 VPU 勘察与核心指标（`7c2f0f9`）

证据目录：[C3/20261228T032537843Z](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/media.json)

- **SDK 勘察（[vpu_probe.txt](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/vpu_probe.txt)）**：`/usr/include/hb_media_codec.h`、`/usr/hobot/lib/libmultimedia.so`、`/app/multimedia_samples/sample_codec`、`/usr/bin/ffmpeg`（`4.4.2`）、`/usr/bin/ffprobe` 均就绪，根分区可用空间 `6,981 MiB`；VSE `ch1` 支持 `1920×1080` NV12 输出（`x5_camera` 保持默认 `1280×720` 兼容 C1）。
- **10/10 启停分段（[cycles_10.json](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/cycles_10.json)）**：常驻 `X5Camera`（`640×360` + `1920×1080`）下连续 10 次 5 s `VpuRecorder` 独立启停 → **`10/10` 可播、解码错误 `0`、最低帧率 `29.986 FPS`**。
- **600 s 连续 1080p 无框录像（[media.json](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/media.json) + [decode_600s.log](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/decode_600s.log)）**：并发 VPU `1920×1080` H.264 硬编 + BPU YOLO11n + `ByteTracker`：
  - `elapsed = 600.0025 s`，`decoded = 600.3667 s`，时长误差 **`0.061%`**（门槛 `≤ 1%`）；
  - `encoded = decoded = 18,011` 帧，**`decode_errors = 0`**，**`30.018 FPS`**（`634.3 MB`，MP4 无损封装）；
  - `pts_monotonic = true`、`vpu_pts_monotonic = true`、`dropped_frames = 0`、`no_overlay = true`；
  - `capture_p95_ms = 33.67 ms`、`bpu_frames = 18,045`、`tracker_outputs = 732`；
  - `FrameLease 36,091 / 36,091`（`outstanding=0`、`duplicate_returns=0`、`max_held=1`）；
  - 稳态 FD **`105 → 105`**（0 泄漏），`lifecycle_exit_rc = 0`。
- **慢盘与低空间故障注入（[fault_slow_disk.json](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/fault_slow_disk.json)）**：
  - 慢盘注入（`--slow-disk-ms 250`）：队列上限 `4`，有界丢帧 **`126`**（`dropped_full=126`），编码 `24` 帧，采集线程间隔 P95 **`33.73 ms`**（不被阻塞），`exit_rc = 0`；
  - 低空间注入（`min_free_mib=7229 > 6971`）：**`0.87 ms`** 内告警停写（`bytes=0`、`dropped_stopped=120`），采集线程间隔 P95 **`33.73 ms`**，`exit_rc = 2`。
- **20 次停稳抓拍实测（[shots.csv](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/shots.csv) + [shot_verification.json](../../../outputs/edgevision-pocket/C3/20261228T032537843Z/shot_verification.json)）**：
  - **`18/20` 原子落盘且 `observed_frame_id == selected_frame_id`**；#19 `missing_frame`、#20 `late` 均被明确拒绝；**`wrong_frame=0`、`duplicates=0`、`false_success=0`**。
  - **说明**：本轮零打开 `/dev/ttyS1`，停稳角速度信号由台架脚本注入（`observation_source=scripted_fixed_mount`），物理云台角速度门控待 A3 联调验证。

## 3. `L4-high` 只读审计、加固与复验

- **发现与修复（`7c2f0f9`）**：
  1. `[BLOCKER]` `src/media/x5_camera.cpp`：原 `acquire()` 取帧失败时同步调用 `fprintf` + `fflush()`，慢盘可能阻塞采集热路径 → 改为预分配 64 条 `deferred_get_errors` 数组记录，统一在 `close()` 阶段刷新落盘（不改变 `lifecycle.csv` 格式）。
  2. `[MAJOR]` `src/app/record_bench.cpp`：原逻辑要求录像段起止 FD 严格相等，若录制中途低空间关闭文件会误判返回 `1` → 改为 `low_space` 下允许 `fd_end <= fd_start`（仍拒绝任何 FD 增长泄漏），确保返回 `2`。
  3. `[MINOR]` `src/record/vpu_recorder.cpp`：视频与 PTS 改为先写 `.part` 临时文件，待 `encoder.close()` 与 `close_output()` 全成功后原子 `rename` 至最终文件名，异常时清理 `.part`。
- **加固后复验**：
  - Docker `host none` / `host address`（`POCKET_ENABLE_X5_SDK=OFF`）：**均 19/19 通过**（`build-asan 5.07 s`）；
  - X5 `pocket_record_bench` 构建 + 2/2 定向 CTest（自有 C++17 0 告警/错误）+ 5 s `--record 5 --with-bpu` 冒烟（[C3/20261228T040403Z-audit-fix](../../../outputs/edgevision-pocket/C3/20261228T040403Z-audit-fix/smoke.log)）：**`exit_rc=0`、`capture_frames=157`、`capture_p95_ms=33.75 ms`、`leases=313/313`、`bpu_frames=156`**，目录无 `.part` 残留，延迟记录的 `get_detection,-43` 正确出现在 `flow_pause` 前且 `exit_rc,0`。

## 4. A3 偏航工具离线就绪（`896a951`）

- 已完成 `scripts/p1c/{axis_probe,bench,join_axis}.py` 与 `tests/{test_p1c_axis,test_p1c_join}.py` 的 `--mode yaw` / `--supervised-yaw` 扩展；对照 `src/gimbal/codec.cpp:45` 精确核对字节偏移（`roll` 5–6、`pitch` 8–9 恒零，`yaw_control` 10，`yaw_cmd` ±30 小端 11–12，CRC 大端 38–39）。
- `unittest`：**`52` 项中 `41` 通过、`11` 因无 NumPy 跳过**。
- X5 只读串口检查（零打开 `/dev/ttyS1`）：`/dev/ttyS1` 存在（`crw-rw----`）、空闲、`serial-getty@ttyS1: inactive`、无 `console=ttyS1`、`pyserial 3.5`。

## 5. 安全与清理核查

- 全程零 `/dev/ttyS1` 打开或写入、零云台运动、未执行 `reboot`、未改 `/boot` 或 `cam-service.service`。
- X5 残留进程 `NONE`，残留 `/tmp/evp-*` / `/tmp/pocket-*` / `/home/sunrise/evp-*` `NONE`（所有大型 `.mp4`/`.h264`/`.ppm` 已从 X5 清除），`cam-service.service: active`，`/dev/ttyS1: free`。
- `~/.ssh/authorized_keys` 恢复为基线 `1` 行、SHA-256 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`；本地临时私钥已删除。
