# EdgeVision Pocket

**RDK X5 · IMX415-FL2.8 · 先飞 C-20T 三轴云台 · C++17**

面向独立拍摄与嵌入式影像岗位的云台相机系统，作为 [`EdgeVision-RK`](https://github.com/chzcc/EdgeVision-RK)（RK3588S + RK3566 多路边缘网关）的技术延续。项目不再重复安防多路推流与量化调优，而是聚焦 **嵌入式影像（硬件 ISP 3A/画质权衡/VPU 硬编 VUI）+ YOLOv11n-Pose 视觉伺服与持久跟踪 + 100 Hz 三轴云台安全控制**。

> **当前版本：`v0.9.0+opt-v3`** — Stage A → G3 与 Stage H 三轮系统优化（`Opt-v1 → Opt-v2 → Opt-v3`）均已完成 **RDK X5 Cortex-A55 真机验证**（X5 GCC 11 `-Werror` 零告警、`isp_3a −36.7%`、`sharpness −25.3%`、`1080p NV12 5.76×`、异步 VPU+VUI+ΔE2000 全过；Docker ASan `35/35`、Python `179/179`；详见 [三轮优化总报告](docs/reviews/H_THREE_VERSION_OPT_REPORT.md)）。

---

## 与 EdgeVision-RK 的演进分工

| 分类 | 内容 |
|---|---|
| **直接迁入升级** | RK `detection.hpp`、`byte_tracker.{hpp,cpp}`、`bounded_queue.hpp` → 增加单调时钟过期、`epoch` 授权绑定、交叉歧义保持、外观 Re-ID 与 `LatestSlot` |
| **方法论延续** | `FrameBuffer` RAII 生命周期、NV12 stride 对齐、背压隔离、分阶段计时、故障注入与长稳压测（后端迁至 X5 HBN / libdnn / VPU） |
| **Pocket 新增** | 100 Hz 串口安全状态机、固件内环+视觉外环解耦、镜头标定与 `atan2` 伺服、X5 硬件 ISP 闭环与 ΔE2000 评估、眼线构图、地平线增稳、Live Studio v4 |

---

## 系统架构

- **采集与推理（单进程 RAII）**：`VIN → ISP → VSE` 双路零拷贝帧租约管理（`FrameLease` 借还守恒），`libdnn` BPU 运行 **YOLO11n / YOLO11n-Pose**，支持异步 `PreviewWorker` 与节能 `eco_10hz` 预览节流。
- **主角跟踪与构图**：`ByteTracker`（预计算代价矩阵）+ `AppearanceReID` + `FramingAnchor`（眼线优先 / 肩部与头部安全框兜底），支持 `4 s` 丢失保持、`0.5 s` 交叉歧义保持与同帧 Re-ID。
- **视觉伺服与运动安全**：`VisualServo` 平滑死区斜坡控制 + **100 Hz UART 安全状态机**（严格区分 `ARMED/FOLLOW/PRESET` 的 `90 90 90` 偏航保持与 `OBSERVE/RECENTERING/estop` 的 `90 90 00` 归零，配合 dead-man 看门狗、相对编码器软限位与瞬时撤权）。
- **嵌入式影像与色彩管线**：
  - `ColorPipeline`：AArch64 NEON `vqtbl4q_u8` 256 字节 Y-LUT 查表 + 预计算 UV-LUT + `pure_range_scale_` 向量路径（支持 `standard` / `flat` / `cinema_warm` / `portrait` 与 `RAW | <PROFILE>` 分屏 A/B）。
  - `X5IspBackend` + `IspController`：fail-closed 硬件 ISP 控制器，兼容 X5 默认 `HBN_ISP_MODE_AUTO (0)`，支持安全 `AUTO → MANUAL → AUTO` 写入/读回/恢复及只读状态探测（`hist/exposure/awb/cproc/ae_roi/ae_zone/2dnr/3dnr/wdr`）。
  - `VpuRecorder`：X5 硬件 H.264 编码，在 `hb_mm_mc_initialize()` 与 `hb_mm_mc_configure()` 之间正确配置 VUI 色彩描述，输出标准 `yuv420p / tv / smpte170m` 码流。
  - `iq_eval.py` & `measure_preview_record_iq.py`：纯标准库 CIEDE2000（Sharma 2005 误差 `< 1e-4`）评估器与预览 JPEG vs VPU H.264 一致度测试工具。
- **Live Studio v4（零依赖 Web 控制台）**：`web/server.py` + `pocket_studio_bridge`，提供待机↔实时启停、点选锁定、安全死人开关点动、录像列表、HW ISP 面板、色彩预设分屏与长稳指标看板。

---

## 核心实机验证指标（RDK X5 V1.0）

| 维度 | 验证项 | 实测结果 | 证据 |
|---|---|---|---|
| **构建与测试** | GCC 11.2.0 `-O3 -Wall -Wextra -Werror` | `BUILD_RC=0`，零告警 | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |
| **原生 CTest** | X5 全量 C++ 单元与集成测试 | **`32/32`（`100%`，`17.28 s`）** | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |
| **Python 单测** | 服务端、评测器与工作流校验 | **`170` 项运行、`0` 失败、`11` 跳过** | `tests/` |
| **30 min 长稳（P7-C）** | 实机全栈 UART + 采集 + BPU + VPU | UART `179,999/179,999`（`>20 ms = 1`）；采集 `54,064` 帧（`30.036 FPS`）；VPU `53,959` 帧零解码错误；`FrameLease 108,127/108,127`；FD `105→105`；RSS `32,924 KiB`；最高温 `82.52°C` | [P7-C 评审](docs/reviews/P7C_30MIN_SOAK_REVIEW.md) |
| **CPU 与算子优化** | `studio_bridge` 主线程 CPU | `62.78% → 8.15%`（**`−87.0%`**） | [E4 评审](docs/reviews/E4_VIDEO_EVAL_AND_NEON_REVIEW.md) |
| **增稳与清晰度** | `HorizonEstimator` / `Sharpness` NEON | 地平线 `10.48 → 4.83 ms`（**`−53.9%`**）；清晰度 **`1.17 ms`** | [E6 评审](docs/reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md) |
| **色彩管线 NEON** | `ColorPipeline` Cortex-A55 P50 | `640×360` 扫描行 `10.02 → 2.01 ms`（**`5.0×`**）；`1080p NV12` `58.01 → 14.33 → 10.08 ms`（**`5.75×`**，`vqtbl4q_u8`） | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |
| **BPU Pose 评测** | X5 `people.mp4` 60 帧 | `total_ms` P50 **`9.80 ms`**（`infer 9.35 ms`，`post 0.331 ms`）；3 组安全回放误授权/过期覆盖/复活均 **`0`** | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |
| **硬件 ISP 闭环** | `pocket_isp_probe --test-write-rollback` | `cproc_mode`: **`0(AUTO) → 1(MANUAL) → 0(AUTO)`**；`1.0 → 1.01 → 1.00999999`；`rollback_verified=true`、`locked_out=false`；9 项只读模块全 `true` | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |
| **VPU VUI & ΔE2000** | `ffprobe` & 24 色块预览/录像一致性 | `pix_fmt=yuv420p`、`color_range=tv`、`smpte170m`；`standard ΔE2000 = 2.09`、`cinema_warm = 2.30`（均 `PASS ≤ 5.0`） | [G3 评审](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md) |

---

## 快速开始

### 1. RDK X5 原生编译与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

### 2. 本地 Python 单元测试

```bash
python -B -m unittest discover -s tests -p "test_*.py"
```

### 3. 启动 Live Studio 控制台

```powershell
# 离线 Mock 模式（无需硬件）
python web/server.py --mode mock --port 8080

# X5 实机联调（默认通过 SSH 隧道启动，带自动重连）
scripts/launch_studio.ps1 -Mode x5 -Port 8080 -AutoReconnect
```

无云台模式下可在 X5 端执行 `python3 web/server.py --mode x5 --no-gimbal --bridge ./build/pocket_studio_bridge --port 18080 --record-dir /tmp/evp_rec`。

### 4. 硬件 ISP 探针与色彩一致性评测

```bash
# 硬件 ISP AUTO->MANUAL->AUTO 写读回闭环探针（不打开串口）
./build/pocket_isp_probe --out /tmp/isp_probe --test-write-rollback

# 预览 JPEG vs VPU H.264 24 色块 ΔE2000 一致性评估
python3 scripts/field/measure_preview_record_iq.py \
  --studio-url http://127.0.0.1:18080 \
  --recordings-dir /tmp/evp_rec \
  --duration-s 1.5 --profile standard --out /tmp/iq_standard
```

---

## 工程边界与后续现场验收（Track B）

**待用户在场值守的实拍验收**（汇总脚本：[run_field_acceptance.py](scripts/field/run_field_acceptance.py)）：
- **B1 / Studio**：Live Studio 有人值守 `ARMED` 点动与真人 `FOLLOW` 持续跟头/预设观感验收。
- **B2 / P7-A**：`0.5 / 1 / 2 / 3 m` 四档物距实拍清晰/模糊靶标（当前合成基准 `30/0/0/30` 已过）。
- **B3 / P3**：板载相机 6 类人物/遮挡/交叉实景采集评测（当前开源视频 4 段 + X5 `people.mp4` Pose 已过）。
- **B4 / P4**：真机授权双轴 20 次阶跃与真人走动眼线构图 A/B（当前仿真 `20/20`、`97.54% vs 5.09%` 已过）。
- **B5 / P5**：真云台实测角速度反馈下的 20 次停稳抓拍（当前台架注入 `18/20` 已过）。
- **B6 / P6**：手持三轴增稳实拍与端到端交付样片录制（含可选 ColorChecker 色卡绝对色准实拍）。

**已明确延期或硬件/环境固有边界**：
- **P4-A 实物棋盘格标定**：延期（离线 Brown-Conrady `RMS 1.64e-7 px` 与 fail-closed YAML 加载器已完成）。
- **P1-C / A3 外部同步录像**：`external_video: UNVERIFIED`（机载画面与编码器已交叉验证）。
- **P7-C 模拟 2 h 压测**：延期（已完成实机 30 min 全栈长稳）。
- **P8-A 光学自动对焦**：`IMX415-FL2.8` 为定焦镜头，代码保留 `BlockedNoActuator` 阻断与仿真 `AF-S/AF-C 20/20`。
- **P0-C-002 主机 Docker TSan**：主机容器环境阻塞，已由 X5 原生 TSan `20/20` 替代闭环。

---

## 文档索引

- [四阶段路线图](docs/ROADMAP.md) · [系统架构](docs/ARCHITECTURE.md) · [验收规则](docs/VALIDATION.md) · [实测汇总表](docs/BENCHMARK_TEMPLATE.md)
- [环境表](docs/ENV_REPORT.md) · [协作契约](AGENTS.md) · [排障索引](docs/debug/INDEX.md) · [Stage A–E Debug 经验](docs/debug/STAGE_AE_DEBUG_LESSONS.md)
- 核心评审：[A1 ISP 恢复](docs/reviews/A1_P2R_REVIEW.md) · [C1 BPU/媒体](docs/reviews/C1_CPP_MEDIA_BPU_REVIEW.md) · [C3 硬编抓拍](docs/reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md) · [D3 整机演示](docs/reviews/D3_UNIFIED_APP_REVIEW.md) · [P7-C 30m 长稳](docs/reviews/P7C_30MIN_SOAK_REVIEW.md) · [F5 回零修复](docs/reviews/F5_ZERO_RETURN_PERSISTENT_TRACK_REVIEW.md) · [G3 ISP 闭环与 VUI](docs/reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md)
