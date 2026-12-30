# EdgeVision Pocket　项目路线图（v2.0 精简四阶段）

> 规划版 2.0　·　2026-12-26　·　由原 24-Part 串行审批精简为 **Stage A → Stage D 四阶段交付主线**（原 P0–P8 明细保留为内部检查清单）　·　所有未实测数值为拟定门槛

**核心定位**：作为 `EdgeVision-RK`（RK3588S + RK3566 多路边缘网关）的延续，不重复做安防多路推流与量化调优，而是聚焦 **嵌入式影像（硬件 ISP 3A/画质权衡/VPU 硬编）+ 视觉伺服控制 + 三轴云台增稳与运动安全**。

**交付场景**：拍摄一段主讲人从坐姿起身、横向移动、转身取物再面向镜头的连续视频。点选决定跟谁，眼线决定构图，滚转增稳负责地平线。面对旁人穿过、推理卡顿或取消操作，设备能保持或退出，并用日志解释原因。

## 已有基线（P0–P2，已归档于 Git 基线提交）

| 阶段 | 已验证事实 | 遗留阻塞 |
|---|---|---|
| [P0 硬件与基线](tasks/P0_HARDWARE.md) | RDK X5 V1.0 + IMX415-FL2.8 + C-20T 三轴；4K 30.016 fps，千帧零缺号，10/10 启停，双端回放通过 | 主机 Docker TSan 已知环境阻塞（`P0-C-002`） |
| [P1 UART 与状态机](tasks/P1_UART.md) | 100 Hz 600s 获 60,000/60,000 有效应答，最大间隔 10.165 ms；俯仰 10/10 + 偏航 10/10；X5 三门禁 20/20（`P1-B-004` 已闭环） | 无外部录像（`external_video: UNVERIFIED`） |
| [P2 图像与 BPU](tasks/P2_MEDIA.md) | 硬件双路 18,010 对帧；BPU YOLO11n 平均 29.52–29.56 FPS，64 对框最低 IoU 1.000；RAW 备用链路 10/10 | 硬件 ISP 复启无帧（`P2-B-002`）待 `A1`；180° 仅在 RAW 支路生效 |

详细评审见 [P0](P0_RUNBOOK.md) · [P1-B](reviews/P1_PART_B_REVIEW.md) · [P1-C](reviews/P1_PART_C_REVIEW.md) · [P2-B](reviews/P2_PART_B_REVIEW.md) · [P2-C](reviews/P2_PART_C_REVIEW.md) · [P2 备用链路](reviews/P2_RECOVERY_REVIEW.md)。

## 四阶段主线（Stage A → Stage D）

| 阶段 | 工单 | 核心交付与最小验收门槛 | 推荐档位 | 阻塞止损 / 回退 | 状态 |
|---|---|---|---|---|---|
| **Stage A** 底层收敛与运动安全 | **A0** | Git 建库（`main`）、`.gitignore`、`AGENTS.md`、v2 路线图、`scripts/dispatch_codex.ps1` | Antigravity | — | ✅ 已完成 |
| **Stage A** | [A1/P2-R](workorders/A1_P2R_ISP_RECOVERY.md) | 排查 `P2-B-002` 硬件 ISP 复启无帧；核验 `cam-service` 前置与 180° 方向 | `L3-high`（升级 `L4-high`） | 1–2 天驱动固有缺陷则转常驻管线或 180° RAW 基线 | ✅ 已恢复（[A1 评审](reviews/A1_P2R_REVIEW.md)：12/12 启停、600s 18,010 对零缺号、29.4 FPS；画面仍倒置待 C1 修正） |
| **Stage A** | [A2](workorders/A2_DUAL_AXIS_GATE.md) | `Gate` 与 `uart_worker` 扩展 yaw+pitch 双轴、软限位、瞬时撤权与 PTY 回归 | `L3-high` + `L4-high` 终审 | 保留实机 `hold_only` 安全锁 | ✅ X5 三门禁 17/17（`P1-B-004` 已闭环，见 [C1 评审](reviews/C1_CPP_MEDIA_BPU_REVIEW.md)） |
| **Stage A** | [A3](workorders/A3_YAW_AND_SOFT_LIMITS.md) | 补齐 P1-C 偏航点动 10/10、双轴软限位与真串口共存，签收授权轴 | `L3-med` + 0-Token 审计 | 未验证轴永久禁用，roll 由固件保持 | ✅ 实机偏航 10/10 + 60s 真串口共存过（[A3 评审](reviews/A3_YAW_AND_COEX_REVIEW.md)，`external_video: UNVERIFIED`） |
| **Stage B** 真机闭环 MVP | [B1](workorders/B1_TRACKER_AND_IDENTITY.md) | 迁入升级 RK `ByteTracker` + `LatestSlot` + `epoch` 主角选择器，6 类×3 节奏回放误授权 0 | `L3-med` | 纯回放不打开串口；先人体框基线 | ✅ X5 Release+TSan 17/17（18/18 回放 0 误授权） |
| **Stage B** | [B2](workorders/B2_OFFLINE_CALIB_AND_SERVO.md) | 内参畸变标定 + `atan2` 视觉伺服 + 2D 闭环仿真（20/20 阶跃，前馈降稳态误差 68.6%） | `L3-high` | 反向/发散立即撤权退单轴 | ✅ 离线通过（Release+ASan 15/15；待 X5 实物标定与实拍） |
| **Stage C** 影像与伺服深化 | [C1](workorders/C1_CPP_MEDIA_AND_BPU.md) | C++17 单进程收敛（`VIN→ISP→VSE` RAII + `libdnn` YOLO11n，淘汰 Python 桥接），30 图 IoU ≥0.98 | `L3-high` + `L4-high` 审计 | 允许有界拷贝，受阻隔离接口 | ✅ 已完成（[C1 评审](reviews/C1_CPP_MEDIA_BPU_REVIEW.md)：64/64 IoU `0.999997`、60s `29.97 FPS`、3600/3600、FD 73→73；Docker 18/18） |
| **Stage C** | [C2](workorders/C2_OFFLINE_COMPOSITION_AND_QUALITY.md) | 眼线构图（50%/35% + 肩部兜底 1.5s 失效）+ 纯 Y 平面清晰度/15×15 AFM 聚合 | `L3-med` | 无关键点退人体框，无 AFM 用 Y 梯度 | ✅ 离线通过（Release+ASan 16/16，已修复时钟回退兜底锁存；待接实拍） |
| **Stage C** | [C3](workorders/C3_VPU_RECORD_AND_SNAPSHOT.md) | X5 VPU 硬编码 1080p ≥25 FPS 无框录像（连录 10m、启停 10/10）+ 停稳抓拍 ≥18/20，慢盘不拖控制 | `L3-high` + `L4-high` 审计 | 无 ISP 时 720p 单列演示 | ✅ 已完成（[C3 评审](reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md)：10/10、600s `30.018 FPS`/误差 `0.061%`/FD `105→105`、抓拍 `18/20`；Docker 19/19） |
| **Stage D** 增稳与可靠性 | [D1](workorders/D_OFFLINE_MODES_FAULTS_AND_TOOLS.md) | `ModeManager` 6 向切换 30/30 + 纯标准库增稳/构图评测器 + X5 预检脚本 | `L3-med` + `L1-med` | 缺基座测量/支架则止于台架 | ✅ 离线通过（待 X5 实机增稳数据与预检） |
| **Stage D** | [D2](workorders/D_OFFLINE_MODES_FAULTS_AND_TOOLS.md) | 6 类故障×10 轮 = 60/60 + FIFO-4 vs `LatestSlot` 帧龄 P95（226.7 → 126.7 ms） | 0-Token + `L4-high` | 手持未过则发布固定机位 v1.0 | ✅ 实机 30m 长稳已过（[P7-C 评审](reviews/P7C_30MIN_SOAK_REVIEW.md)；偏航已回正至 `+0.18°`；模拟 2h 与 B2 实物标定按范围延期） |
| **Stage C/D** | [D3](workorders/D3_UNIFIED_POCKET_APP.md) | 整机单进程 `pocket_app` + 3 轮端到端演示 + P5-C 录像开关 A/B（3+3×60 s）+ X5 三门禁 20/20 | `L3-high` + `L4-high` 审计 | 录像退化即隔离或降级 | ✅ 已完成（[D3 评审](reviews/D3_UNIFIED_APP_REVIEW.md)：3/3 演示、36,000/36,000 控制 0 超 20ms、30.017 FPS、X5 三门禁 20/20） |
| **Stage D** | [D4](workorders/D4_P7B_LATENCY_FAULT_BENCH.md) | P7-B 实机闭环：2×2×3×60s 帧龄 A/B + 6×10 真实 PTY 故障矩阵 + 3×60s X5 ISP+BPU 帧龄（`P95≤120 ms`）+ `launch_studio.ps1` | `L3-high` + `L4-high` 审计 | P95 超限则定位瓶颈 | ✅ 已完成（[P7-B 评审](reviews/P7B_LATENCY_FAULT_REVIEW.md)：60/60 零撤权后非零、A/B P95 `180.04→86.71 ms`、实机 P95 `42.07–42.12 ms`） |
| **Stage E** 成果展示与控制台 | [E1](workorders/E1_POCKET_STUDIO_WEB_APP.md) | 零依赖 Web 控制台与成果看板（`web/` + `pocket_studio_bridge`）：实时画面/点选/安全云台死人开关/录像/30m 曲线 | `L3-high` + `L4-high` 审计 | 离线 Mock 保底开箱即用 | ✅ 已完成（[E1 评审](reviews/E1_POCKET_STUDIO_REVIEW.md)：74/74 单测、`L4-high` 7 项安全加固闭环、X5 实机只读冒烟 `30.15 FPS`/JPEG `34 KB`/串口 `99.89%`/`403` 联锁通过） |
| **Stage E** | [E2](workorders/E2_LIVE_FOLLOW_AND_STUDIO_V2.md) | Studio v2：一键待机↔实时启停（`--standby`）、`VisualServo` 三态跟拍闭环、Sparkline/胶片条/录像列表/27 项筛选矩阵 | `L3-high` + `L4-high` 审计 | 失败回滚释放串口，默认 `OBSERVE` | ✅ 已完成（[E2 评审](reviews/E2_LIVE_FOLLOW_AND_STUDIO_V2_REVIEW.md)：89/89 单测、`L4-high` 5 项深层加固闭环、X5 5 阶段启停复启冒烟全过） |
| **Stage E** | [E3](workorders/E3_PERF_MEM_OPT.md) | Cortex-A55 CPU/内存热点优化（整数清晰度、`FramePool` 复用池、持久 `JpegPublisher`、默认停写 `live.nv12`）与 Stage A–E debug 日志归档 | `L3-high` + `L4-high` 审计 | 精度/守恒退化即回退 | ✅ 已完成（[E3 评审](reviews/E3_PERF_MEM_REVIEW.md)：X5 CTest 22/22；主线程 CPU `62.78%→39.25%`、`record_bench` RSS `−6.2%`） |
| **Stage E** | [E4](workorders/E4_VIDEO_EVAL_AND_NEON_OPT.md) | 4 段开源视频 BPU 检测/跟踪/交叉遮挡评测 + ARM64 NEON 融合后处理/单次 letterbox/NEON 旋转 + `schedutil` 核验 | `L3-high` + `L4-high` 审计 | Parity 或安全回放退化即回退 | ✅ 已完成（[E4 评审](reviews/E4_VIDEO_EVAL_AND_NEON_REVIEW.md)：CTest 23/23、Parity 159/159 IoU `0.999994`、`studio_bridge` 主线程 `39.25%→8.15%` / 总 `21.54%`、`record_bench` `98.45%` / `27,076 KiB`、`video_eval` 后处理 `1.87–2.04 ms`） |
| **Stage E** | [P4–P8](workorders/P467_CORE_FUNCTIONAL_CLOSURE.md) · [P8](workorders/P8_EXTENSIONS_FUNCTIONAL.md) | 全方案软件功能收口：P4 标定加载/阶跃/构图 A/B、P6 地平线估计与速度档、P7-A 清晰度基准、P8-A/B/C（AF 守卫/EIS/手势）+ `pocket_p_bench` | `L3-high` + `L4-high` 审计 | X5 离线则先 Docker 闭环 | ✅ 已完成（[评审](reviews/P4_P8_FUNCTIONAL_CLOSURE_REVIEW.md)：Docker Release `26/26`、`p_bench --all passed=true`；X5 复验已由 E5 闭环） |
| **Stage E** | [E5](workorders/E5_FULL_INTEGRATION_AND_PERF_R3.md) | 整机集成（`--calibration/--speed/--horizon/--eis` + `FramePool`）与第三轮 NEON/零分配优化（`sharpness` / `horizon` / `eis` / `byte_tracker`） | `L3-high` + `L4-high` 审计 | 精度/守恒退化即回退 | ✅ 已完成（[E5 评审](reviews/E5_INTEGRATION_AND_PERF_R3_REVIEW.md)：X5 CTest `26/26`、`horizon` `−31.2%`、`sharpness` `−11.7%`、`pocket_app --demo --horizon --eis` 100 Hz 控制 `248/248` 零超时） |
| **Stage E** | [E6](workorders/E6_REALTIME_HORIZON_HYGIENE_STUDIO.md) | 地平线行主序 NEON 垂直滑窗、`EisStabilizer` 栈上 `x_map`、`--horizon-stride`、消除 GCC 11/12 `std::optional` `-Werror` 抑制与 Studio v3 同步 | `L3-high` + `L4-high` 审计 | 精度/控制退化即回退 | ✅ 已完成（[E6 评审](reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md)：双端零抑制 `-Werror`、X5 CTest `26/26`、`horizon` `4.83 ms`（`−53.9%`）、`--demo` 同口径 `horizon_ms` `14.24→9.52 ms` / `eis_ms` `2.27→1.66 ms`） |
| **Stage E** | [E7](workorders/E7_STUDIO_VISUAL_UPGRADE.md) | Live Studio v4（Cinema Instrument Edition）：黑曜石监视器体系、HiDPI 电影级 HUD、暗室 `mockScene()`、三轴姿态/偏航仪表盘与渐变 SVG 长稳曲线 | Antigravity（`codex-lb` 503 降级） | CSP/安全测试退化即回退 | ✅ 已完成（[E7 评审](reviews/E7_STUDIO_VISUAL_UPGRADE_REVIEW.md)：零 CSP 违规、`90` 单测 OK、桌面 `1440×900` / 移动 `390×844` 零溢出实测通过） |
| **Stage F** | [F2](workorders/F2_POSE_FACE_FRAMING_AND_PERF.md) | Pose 人脸构图、跟拍平滑与融合旋转 | L3-high + L4-high 审计 | 有人实拍后复核人脸锚点与 FOLLOW | X5 已验证（6020dad）：原生 CTest 27/27，只读 Pose 冒烟 30.62 FPS，帧龄 P95 59.75 ms。[F2 评审](reviews/F2_POSE_FACE_FRAMING_AND_PERF_REVIEW.md) |
| **Stage F** | [F3](workorders/F3_PERSISTENT_TRACKING_EIS_ECO.md) | 持久跟踪、ReID、EIS、节能与手势录控 | L3-high + L4-high 审计 | 有人值守后复核跟踪恢复、边界保持与空景节能 | X5 已验证（acfc8b2）：原生 CTest 27/27，Phase B 有人入画时保持活动模式 30.06 FPS，新鲜帧 30/30。[F3 评审](reviews/F3_PERSISTENT_TRACKING_EIS_ECO_REVIEW.md) |
| **Stage F** | [F4](workorders/F4_ASYNC_PREVIEW_PANORAMA_ECO.md) | 异步预览、Eco JPEG 节流、全景与延时预设 | L3-high + L4-high 审计 | 预设运动待现场授权验收 | X5 已验证（e88da0b）：只读预览 30.10 FPS，新鲜帧 30/30，帧龄 P95 36.55 ms，非零命令 0。[F4 评审](reviews/F4_ASYNC_PREVIEW_PANORAMA_ECO_REVIEW.md) |
| **Stage F** | [F5](workorders/F5_ZERO_RETURN_FIX_PERSISTENT_TRACK_AND_ROADMAP.md) | 偏航回零修复、平滑死区、长时跟踪、无云台模式与 Pose 视频评测 | L3-high + L4-high 审计 | X5 上电后复验 | 61d331d 已完成离线验证，F5/F6/G1 合并验收 X5 原生 CTest 30/30。[F5 评审](reviews/F5_ZERO_RETURN_PERSISTENT_TRACK_REVIEW.md) · [CTest](../outputs/f5_f6_g1_x5_verify/ctest3.log) |
| **Stage F** | [F6](workorders/F6_PERF_OPTIMIZATION_AND_ROADMAP_PROGRESS.md) | 跨模块 NEON 与缓冲复用、`--perf-modules` 基准和 Track B 验收记分卡 | L3-high | X5 上电后执行原生验证 | X5 原生 CTest 30/30，`--perf-modules` 5/5。[CTest](../outputs/f5_f6_g1_x5_verify/ctest3.log) · [基准](../outputs/f5_f6_g1_x5_verify/summary.json) |

> **可选扩展（原 P8）**：光学 AF（须先证电动马达）、EIS（须先证高帧率原始 IMU）、手势录像与学习站，在 Stage D 后按求职目标择一推进。

## Stage G 嵌入式影像与客观画质

| 工单 | 交付 | 状态 |
|---|---|---|
| [G1](workorders/G1_ISP_COLOR_3A_AND_IQ_LAB.md) | NV12 色彩配置、软件 3A 建议、ΔE2000 评估、ISP 后端控制契约、JPEG/VPU 集成与 Studio A/B | F5/F6/G1 合并验收 X5 原生 CTest 30/30。Cortex-A55 P50 基线为 640×360 扫描行 10.02 ms、1920×1080 NV12 58.01 ms。[CTest](../outputs/f5_f6_g1_x5_verify/ctest3.log) · [基准](../outputs/f5_f6_g1_x5_verify/summary.json) |
| [G2](workorders/G2_X5_HARDWARE_ISP_VPU_VUI_AND_FAST_COLOR.md) | 色彩查表加速、X5 硬件 ISP 能力与读回、Studio 硬件 ISP 控制、H.264 VUI | ✅ 已完成（`472622f`）：X5 原生 CTest `30/30`；640×360 扫描行 `10.02 → 2.01 ms`（`5.0×`），1080p NV12 `58.01 → 14.33 ms`（`4.05×`）；`pocket_isp_probe` 实时读出通过，VUI 遗留项已在 G3 闭环 |
| [G3](workorders/G3_X5_ISP_AUTO_MANUAL_VUI_AND_CONSISTENCY.md) | X5 硬件 ISP `AUTO↔MANUAL` 闭环、VPU H.264 VUI 修复、NEON `vqtbl4q_u8` 1080p LUT、预览/录像 ΔE2000 与 Pose 视频评测 | ✅ 已完成（[G3 评审](reviews/G3_X5_ISP_LIVE_CLOSED_LOOP_REVIEW.md)）：X5 GCC 11 `-Werror` 零告警、CTest `32/32`；1080p NV12 **`10.08 ms`**（较 G1 `5.75×`）；ISP `AUTO(0)→MANUAL(1)→AUTO(0)` 写读回 `1.0→1.01→1.00999999` 通过（9 项只读模块全 `true`）；VUI `yuv420p/tv/smpte170m` 生效；预览 vs 录像 `standard` `ΔE2000=2.09`、`cinema_warm` `2.30`；`people.mp4` BPU Pose `total_ms` P50 `9.80 ms` |
| [H1 / Opt-v1](workorders/H1_OPT_V1_SAFETY_ALLOC_POWER_TELEMETRY.md) | 度量真实性、软限位双轴清零、零拷贝预览、`LatestSlot`/追踪零分配、`PowerThermalSampler` 与实时 VPU 状态 | ✅ 已完成（`99bd1bc`）：`L4-high` 审计 `B1/M1/M2/M3` 闭环，Docker Release+ASan `31/31`、Python `173/173` |
| [H2 / Opt-v2](workorders/H2_OPT_V2_ADAPTIVE_POWER_KERNELS_JERK_3A.md) | `PowerGovernor` 热迟滞状态机、`Isp3A` LUT / NEON 滑窗 `Sharpness`、加加速度限幅、绝对死线 UART 与单读 MJPEG 缓存 | ✅ 已完成（`638cc6e`）：`isp_3a` `−32.6%`、静止 RMS `−74.7%`、Jerk P95 `−87.3%`，Docker ASan `32/32`、Python `177/177` |
| [H3 / Opt-v3](workorders/H3_OPT_V3_SYSTEM_CONVERGENCE_PREDICTIVE_DIAG.md) | `EnergyBudgetController`、共享 4× 亮度金字塔、异步 VPU 写盘、`std::to_chars`、Alpha-Beta 预测伺服与陀螺仪解码、双层 Re-ID 与 `IncidentRecorder` | ✅ 已完成并完成 X5 真机复测（[三轮优化总报告](reviews/H_THREE_VERSION_OPT_REPORT.md)）：X5 `isp_3a` `3.02→1.91 ms`（`−36.7%`）、`sharpness` `1.42→1.06 ms`（`−25.3%`）、`1080p NV12` `10.075 ms`（`5.76×`）、移动跟踪 RMS `−75.9%`、60m 能耗评分 `−36.5%`、ISP `AUTO↔MANUAL` 与异步 VPU `yuv420p/tv/smpte170m` 全过（`std ΔE=2.65`/`cw 2.53`）；Docker ASan `35/35`、Python `179/179`；X5 CTest `36/37`（`p7b_bench_smoke` `11/12` 已知抖动） |

## 与 EdgeVision-RK 的技术演进与分工

| 分类 | 内容 |
|---|---|
| 直接迁入升级 | RK `inference/detection.hpp`、`tracking/byte_tracker.{hpp,cpp}`、`common/bounded_queue.hpp` → 增加时间过期、`epoch` 授权绑定、交叉歧义保持与 `LatestSlot` |
| 方法论延续 | `FrameBuffer` RAII 生命周期、NV12 stride 对齐、背压隔离、分阶段计时、故障注入与长稳压测（后端迁至 X5 SDK） |
| Pocket 独有新增 | 100 Hz 串口安全状态机、固件内环+视觉外环解耦、镜头标定与 `atan2` 伺服、ISP 3A/模糊权衡、眼线构图、三轴增稳与地平线评测 |

## 原明细分阶段检查清单索引（兼容 `pocket_workflow.py`）

- [P0 硬件与基线](tasks/P0_HARDWARE.md) · [P1 UART 与状态机](tasks/P1_UART.md) · [P2 图像与 BPU](tasks/P2_MEDIA.md)
- [P3 主角跟踪](tasks/P3_TRACKING.md) · [P4 视觉伺服](tasks/P4_SERVO.md) · [P5 录像与抓拍](tasks/P5_RECORDING.md)
- [P6 手持增稳](tasks/P6_STABILIZATION.md) · [P7 质量与发布](tasks/P7_QUALITY.md) · [P8 可选扩展](tasks/P8_EXTENSIONS.md)

[系统架构](ARCHITECTURE.md) · [公共规则](VALIDATION.md) · [协作与省 Token 规范](COLLABORATION.md) · [环境表](ENV_REPORT.md) · [实测表](BENCHMARK_TEMPLATE.md) · [评审单](reviews/REVIEW_TEMPLATE.md) · [资料与证据](REFERENCES.md) · [学习站计划](site/PLAN.md)
