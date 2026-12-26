# EdgeVision Pocket　项目路线图（v2.0 精简四阶段）

> 规划版 2.0　·　2026-12-26　·　由原 24-Part 串行审批精简为 **Stage A → Stage D 四阶段交付主线**（原 P0–P8 明细保留为内部检查清单）　·　所有未实测数值为拟定门槛

**核心定位**：作为 `EdgeVision-RK`（RK3588S + RK3566 多路边缘网关）的延续，不重复做安防多路推流与量化调优，而是聚焦 **嵌入式影像（硬件 ISP 3A/画质权衡/VPU 硬编）+ 视觉伺服控制 + 三轴云台增稳与运动安全**。

**交付场景**：拍摄一段主讲人从坐姿起身、横向移动、转身取物再面向镜头的连续视频。点选决定跟谁，眼线决定构图，滚转增稳负责地平线。面对旁人穿过、推理卡顿或取消操作，设备能保持或退出，并用日志解释原因。

## 已有基线（P0–P2，已归档于 Git 基线提交）

| 阶段 | 已验证事实 | 遗留阻塞 |
|---|---|---|
| [P0 硬件与基线](tasks/P0_HARDWARE.md) | RDK X5 V1.0 + IMX415-FL2.8 + C-20T 三轴；4K 30.016 fps，千帧零缺号，10/10 启停，双端回放通过 | 主机 Docker TSan 已知环境阻塞（`P0-C-002`） |
| [P1 UART 与状态机](tasks/P1_UART.md) | 100 Hz 600s 获 60,000/60,000 有效应答，最大间隔 10.165 ms；俯仰点动 10/10 | 偏航方向/软限位/外拍待 `A3`；X5 ASan 超时（`P1-B-004`）待复查 |
| [P2 图像与 BPU](tasks/P2_MEDIA.md) | 硬件双路 18,010 对帧；BPU YOLO11n 平均 29.52–29.56 FPS，64 对框最低 IoU 1.000；RAW 备用链路 10/10 | 硬件 ISP 复启无帧（`P2-B-002`）待 `A1`；180° 仅在 RAW 支路生效 |

详细评审见 [P0](P0_RUNBOOK.md) · [P1-B](reviews/P1_PART_B_REVIEW.md) · [P1-C](reviews/P1_PART_C_REVIEW.md) · [P2-B](reviews/P2_PART_B_REVIEW.md) · [P2-C](reviews/P2_PART_C_REVIEW.md) · [P2 备用链路](reviews/P2_RECOVERY_REVIEW.md)。

## 四阶段主线（Stage A → Stage D）

| 阶段 | 工单 | 核心交付与最小验收门槛 | 推荐档位 | 阻塞止损 / 回退 | 状态 |
|---|---|---|---|---|---|
| **Stage A** 底层收敛与运动安全 | **A0** | Git 建库（`main`）、`.gitignore`、`AGENTS.md`、v2 路线图、`scripts/dispatch_codex.ps1` | Antigravity | — | ✅ 已完成 |
| **Stage A** | [A1/P2-R](workorders/A1_P2R_ISP_RECOVERY.md) | 排查 `P2-B-002` 硬件 ISP 复启无帧；核验 `cam-service` 前置与 180° 方向 | `L3-high`（升级 `L4-high`） | 1–2 天驱动固有缺陷则转常驻管线或 180° RAW 基线 | 待上电 |
| **Stage A** | [A2](workorders/A2_DUAL_AXIS_GATE.md) | `Gate` 与 `uart_worker` 扩展 yaw+pitch 双轴、软限位、瞬时撤权与 PTY 回归 | `L3-high` + `L4-high` 终审 | 保留实机 `hold_only` 安全锁 | ✅ 离线通过（Release+ASan 13/13，L4 终审闭环；待 X5 补 TSan） |
| **Stage A** | **A3** | 补齐 P1-C 偏航点动 10/10、双轴软限位与外部停稳录像，签收授权轴 | `L3-med` + 0-Token 审计 | 未验证轴永久禁用，roll 由固件保持 | 待上电 |
| **Stage B** 真机闭环 MVP | [B1](workorders/B1_TRACKER_AND_IDENTITY.md) | 迁入升级 RK `ByteTracker` + `LatestSlot` + `epoch` 主角选择器，6 类×3 节奏回放误授权 0 | `L3-med` | 纯回放不打开串口；先人体框基线 | ✅ 离线通过（Release+ASan 14/14，18/18 回放 0 误授权；待 X5 补 TSan） |
| **Stage B** | **B2** | 内参标定（RMS ≤1.5 px）+ `atan2` 射线误差 + P 控制/双死区；20 次阶跃 ≥18/20，完成 30–60s 单人实拍 | `L3-high` + `L4-med` 审参 | 反向/发散立即撤权退单轴 | 未开始 |
| **Stage C** 影像与伺服深化 | **C1** | C++17 单进程收敛（`VIN→ISP→VSE` RAII + `libdnn` YOLO11n，淘汰 Python 桥接），30 图 IoU ≥0.98 | `L3-high` | 允许有界拷贝，受阻隔离接口 | 未开始 |
| **Stage C** | **C2** | 眼线构图（50%/35%）+ 曝光/模糊/跟踪权衡实验 + 速度前馈/时延补偿对照；构图率 ≥85%，误换人 0 | `L3-med/high` | 无关键点退人体框，无 AFM 用 Y 梯度 | 未开始 |
| **Stage C** | **C3** | X5 VPU 硬编码 1080p ≥25 FPS 无框录像（连录 10m、启停 10/10）+ 停稳抓拍 ≥18/20，慢盘不拖控制 | `L3-high` | 无 ISP 时 720p 单列演示 | 未开始 |
| **Stage D** 增稳与可靠性 | **D1** | 三轴分频段增稳残差 RMS 比 ≤0.5、地平线 P95 ≤3°；锁定/平移/跟拍 6 向切换 0 旧命令 | `L3-med` | 缺基座测量/支架则止于台架 | 未开始 |
| **Stage D** | **D2** | FIFO-4 vs 最新帧单槽对照（写出 P95 ≤120 ms）+ 6 类故障注入×10 + 30m 实机 / 2h 模拟长稳 | 0-Token + `L1-low` + `L4-high` | 手持未过则发布固定机位 v1.0 | 未开始 |

> **可选扩展（原 P8）**：光学 AF（须先证电动马达）、EIS（须先证高帧率原始 IMU）、手势录像与学习站，在 Stage D 后按求职目标择一推进。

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
