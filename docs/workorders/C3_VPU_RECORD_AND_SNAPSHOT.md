# 工单 C3：VPU 1080p 硬编码无框录像、停稳抓拍与背压隔离

> 状态：✅ 已完成（见 [C3 评审](../reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md)：10/10 启停、600 s `30.018 FPS`/误差 `0.061%`/FD `105→105`、慢盘 P95 `33.73 ms`、抓拍 `18/20`，`L4-high` 加固复验 Docker 19/19 通过）　·　阶段：Stage C　·　对应清单：[P5 高清录像与抓拍](../tasks/P5_RECORDING.md)　·　前置：[C1 评审](../reviews/C1_CPP_MEDIA_BPU_REVIEW.md)（`hbDNN 1.24.5` 单进程 `29.97 FPS`）

## 1. 目标

在 C1 单进程 C++17 硬件 ISP + BPU YOLO11n 基线上，补齐 **VPU 1080p 硬件编码无框录像**、**停稳抓拍控制器（帧号精确匹配高清环）**、**慢盘/低空间背压隔离**，并复验 C1 `YoloPostProcess` 的 IEEE-754 无分支向量化有限值扫描优化效果。

```text
X5Camera (hw ISP VIN→ISP→VSE: ch0 640×360 + ch1 1920×1080)
  ├─→ LatestSlot → BpuYoloDetector → YoloPostProcess → ByteTracker
  └─→ Bounded Record Queue (drop-oldest, 慢盘绝不阻塞采集/控制)
        → VpuRecorder (hw H.264/H.265) → .mp4/.h264 + media.json
        → High-Res Ring (frame_id 精确匹配) → SnapshotController → atomic shots.csv
```

## 2. 涉及文件与边界

- **跨平台必编（CTest #19，`POCKET_ENABLE_X5_SDK=OFF` 必须编译并通过）**：
  - `src/record/record_policy.hpp`
  - `src/record/record_policy.cpp`
  - `tests/record/test_record_and_snapshot.cpp`
- **受 `option(POCKET_ENABLE_X5_SDK ... OFF)` 门控（仅 X5 上开启）**：
  - `src/media/x5_camera.hpp`
  - `src/media/x5_camera.cpp`（允许配置 ch1 分辨率，**默认保持 `1280×720`** 以兼容 C1 `pocket_vision_bench`；C3 使用 `1920×1080`）
  - `src/record/vpu_recorder.hpp`
  - `src/record/vpu_recorder.cpp`
  - `src/app/record_bench.cpp`（构建可执行文件 `pocket_record_bench`）
- **构建与测试入口**：
  - `CMakeLists.txt`
  - `scripts/test_native.sh`（将新增跨平台文件加入 `sha256sum`）
- **原始证据输出**：`../outputs/edgevision-pocket/C3/<UTC-run-id>/`
- **禁止修改**：`AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`、`EdgeVision-RK/**`、`先飞云台/**`。
- **硬件安全红线**：
  - **严禁打开 `/dev/ttyS1` 或发送任何云台运动指令**；
  - 严禁 `reboot`、修改 `/boot`、永久修改 `cam-service.service` 或修改 `~/.ssh/authorized_keys`；
  - 严禁复制/打印/提交 SSH 私钥、`CODEX_LB_API_KEY`、板卡密码或大型二进制视频文件。

## 3. 实现要求

### 3.1 跨平台录像策略与停稳抓拍控制器（`src/record/record_policy.{hpp,cpp}`）

1. **有界录像队列与背压隔离**：`BoundedRecordQueue` / `RecordPolicy`，满队列丢最旧帧并累加 `dropped_frames` 与 `drop_reason`，**绝不阻塞采集线程或控制线程**。
2. **低空间告警与单调 PTS 保护**：监控剩余空间（小于 `min_free_mb` 立即告警并可安全停止写入），拒绝非单调/回退 PTS。
3. **`SnapshotController`（对齐 P5-B）**：
   - 每次授权 `epoch` 最多抓拍 1 张；
   - 必须满足目标居中、角速度低于阈值、且连续有效 `>= 0.5 s` 才触发；
   - 按 `frame_id` 在高清帧环中精确匹配对应源帧，缺失/迟到/错人/重复/写盘失败必须明确拒绝并在结果中标注原因，**绝不把失败误报为成功**。
4. `tests/record/test_record_and_snapshot.cpp` 覆盖：慢盘非阻塞、丢帧计数、低空间告警、非单调 PTS 拒绝、以及 20 次授权停稳抓拍序列（含缺帧/迟到/错人/重复触发/写盘失败负例）；注册为 CTest #19。

### 3.2 X5 VPU 1080p 硬编码与抓拍（`src/record/vpu_recorder.{hpp,cpp}` + `src/app/record_bench.cpp`）

1. **先勘察再写代码（`vpu_probe.txt`）**：
   - 探测板载 `/usr/include/hb_media_codec.h`、`libmultimedia.so`、`/app/multimedia_samples/sample_codec`、`ffmpeg`/`ffprobe`、VSE ch1 `1920×1080` 能力；
   - 探测 `/tmp` 与 `/home/sunrise` 可用空间（若 `/tmp` 较小，600 s 录像临时写入 `/home/sunrise/evp-c3-tmp-*`，验收解码后清理）。
   - 若缺失硬编码头/库或 VSE ch1 不支持 `1920×1080`，立刻止损汇报，不要私自降分辨率宣称通过。
2. **`VpuRecorder` RAII**：
   - 异步消费 `1920×1080` NV12，有界队列隔离编码与写盘；
   - 封装为 `.mp4`（或 `.h264` 经 `ffmpeg -c copy` 无损封装为 `.mp4`，在 `media.json` 注明容器、编码格式与校验工具）；
   - 支持单相机常驻下多次独立 `start()/stop()` 启停分段；支持 `--slow-disk-ms` 故障注入与 `--min-free-mb` 告警阈值；
   - 抓拍采用原子写（临时文件 + `fsync` + `rename`），仅真实落盘成功后写入 `shots.csv` `status=ok`。
3. **`pocket_record_bench` CLI**：支持 `--record <seconds> --out <dir>`、`--with-bpu`、`--cycles <N>`、`--slow-disk-ms <ms>`、`--min-free-mb <mb>`、`--snapshots <N>`。

## 4. X5 必测验证矩阵

1. **`vpu_probe.txt`**：SDK、编码器、`ffmpeg`/`ffprobe`、1080p 与磁盘空间证据。
2. **`c1_postprocess_recheck.json`**：优化后的 `YoloPostProcess` 在 X5 复验 30 图对齐（`64/64`、未匹配 `0`、`min_iou >= 0.99999`）并运行 15 s `pocket_vision_bench --live 15` 记录新 `postprocess` P50/P95 ms 与 CPU%。
3. **10/10 启停分段（`cycles_10.json`）**：常驻 `X5Camera`（`640×360` + `1920×1080`）+ 连续 10 次 5 s `VpuRecorder` 启停，`10/10` 均通过 `ffmpeg -v error -i <file> -f null -` 与 `ffprobe`。
4. **10 分钟（600 s）连续 1080p 无框录像（`media.json` + `decode_600s.log`）**：并发 `1920×1080` VPU 硬编 + `640×360` BPU YOLO11n + `ByteTracker`；完整 `ffmpeg -v error` 解码 `0` 错误、PTS 单调、解码时长与 `CLOCK_MONOTONIC` 差异 `<= 1%`、FPS `>= 25`、`FrameLease` 借还平衡、稳态 FD `0` 泄漏、`lifecycle.csv exit_rc=0`。
5. **慢盘与低空间故障注入（`fault_slow_disk.json`）**：`--slow-disk-ms 250` + 低空间阈值触发及时告警与有界丢帧，采集线程间隔 P95 保持 `~33 ms`（不被阻塞）。
6. **20 次停稳抓拍实测（`shots.csv`）**：实拍双路 `frame_id` 精确匹配 1080p 帧环 + 缺帧/迟到负例，`>= 18/20` 有效原子文件、`0` 错帧、`0` 重复、`0` 失败误报成功。
7. **清理**：所有大型 `.mp4`/`.h264`/原始抓拍图在 `ffmpeg` 校验并提取 JSON/CSV/日志后立即从 X5 删除；确认无残留自建进程和临时目录。

## 5. 验收门槛

- 离线 Docker（`POCKET_ENABLE_X5_SDK=OFF`）：`host none` 与 `host address` 均 **19/19 通过**。
- X5：`10/10` 启停分段可播、600 s 1080p 无框录像 `>= 25 FPS` 且解码 `0` 错误/时长误差 `<= 1%`、慢盘不拖采集、`>= 18/20` 停稳抓拍准确落盘、`c1_postprocess_recheck` 保持 `IoU >= 0.99999`、`cam-service.service` 维持 `active`。
