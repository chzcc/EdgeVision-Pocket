# EdgeVision Pocket

RDK X5 · IMX415 · 先飞云台 · C++17

为独立拍摄讲解视频设计的云台相机。选定主讲人后自动构图，站定时减少反摆，有人经过时不抢镜。保存无框视频和可对齐的事件日志。

**P0 核心功能已通过 · 2026-12-24**　X5 + C-20T 三轴套装，4K 采集 30.016 fps，复测 1,000 帧无缺号，10 次启停成功。[回位](docs/reviews/P0_YAW_RETURN.md)及[双端回放](docs/reviews/P0_PART_C_REVIEW.md)已验证。

**P2 人物检测**　X5 本地 BPU 已运行 YOLO11n，3 × 60 秒共 5,314 帧，平均 29.52 FPS。仅输出人物框和置信度。[P2-C 评审](docs/reviews/P2_PART_C_REVIEW.md) · [构建与复跑](scripts/p2/README.md) · [排障记录](docs/debug/P2_DEBUG_LESSONS.md)

**P2 验收**　[备用链路](docs/reviews/P2_RECOVERY_REVIEW.md) 连续启停 10/10，600 秒 18,010 对帧，三轮推理平均 29.56 FPS。180° 方向修正版已单独短测。原 [硬件 ISP 启停](docs/reviews/P2_PART_B_REVIEW.md) 尚未修复。暂不进入 P3。

在 X5 执行 `/home/sunrise/EdgeVision-Pocket/p2-raw180-6gs3_swn/run_raw.sh 60` 使用方向修正后的备用链路。脚本打印私有结果目录，逐帧结果见 detections.jsonl，摘要见 summary.json，检出人物时保留 best.jpg。两张供用户核对方向的样图另存于本机，禁止对外发布。

**云台状态**　P1-B 实机 600 秒获 60,000 帧有效应答。P1-C 俯仰方向和零速保持实测 10/10，独立外拍与偏航待补，整阶段暂不签收。主机 TSan 和板端扩展 ASan 超时继续单独跟踪。[P1-B 评审](docs/reviews/P1_PART_B_REVIEW.md) · [P1-C 评审](docs/reviews/P1_PART_C_REVIEW.md) · [核心实测](docs/P0_RUNBOOK.md) · [问题索引](docs/debug/INDEX.md)

1. 阅读[工程与协作契约](AGENTS.md)、[四阶段路线图](docs/ROADMAP.md)和[打印手册](docs/EdgeVision-Pocket-Plan.pdf)。
2. 离线执行工单：[A1/P2-R 硬件 ISP 恢复（待上电）](docs/workorders/A1_P2R_ISP_RECOVERY.md) · [A2 双轴门控](docs/workorders/A2_DUAL_AXIS_GATE.md) · [B1 跟踪与身份](docs/workorders/B1_TRACKER_AND_IDENTITY.md) · [B2 标定与视觉伺服](docs/workorders/B2_OFFLINE_CALIB_AND_SERVO.md) · [C2 构图与清晰度](docs/workorders/C2_OFFLINE_COMPOSITION_AND_QUALITY.md) · [D 模式/故障/离线工具](docs/workorders/D_OFFLINE_MODES_FAULTS_AND_TOOLS.md)。
2. 从 [P0 实物与环境核验](docs/tasks/P0_HARDWARE.md) 开始，将证据填入[环境表](docs/ENV_REPORT.md)。
3. 开发前对照[架构与状态机](docs/ARCHITECTURE.md)，测试前读取[验收规则](docs/VALIDATION.md)。
4. 每次运行按[调试记录流程](docs/DEBUG.md)保存原始证据，重要问题当场记入[排障索引](docs/debug/INDEX.md)。交接小任务时使用[协作约定](docs/COLLABORATION.md)。
5. 每完成一个 Part，更新[实测表](docs/BENCHMARK_TEMPLATE.md)，按[评审模板](docs/reviews/REVIEW_TEMPLATE.md)记录结论。通过后补齐[学习站交接单](docs/site/SYNC_BRIEF.md)，再回填路线图。

## 开工与收尾工具

在 EdgeVision-Pocket 目录执行，使用 Python 3 标准库。脚本只操作本地文件，不连接板卡。第一条仅创建当次运行目录和记录表，实际测试命令的输出由执行者保存。

```text
python scripts/pocket_workflow.py init P1-B --mode pty
python scripts/pocket_workflow.py scan <已脱敏的文本日志路径>
python scripts/pocket_workflow.py check
```

scan 只输出候选异常的类别、行号与次数，回看原文核实后再写复盘。check 核对文档链接和任务编号，不能代替阶段评审。

## 工单索引

- [P0 硬件与基线](docs/tasks/P0_HARDWARE.md)
- [P1 UART 与状态机](docs/tasks/P1_UART.md)
- [P2 图像与 BPU](docs/tasks/P2_MEDIA.md)
- [P3 主角跟踪](docs/tasks/P3_TRACKING.md)
- [P4 视觉伺服](docs/tasks/P4_SERVO.md)
- [P5 录像与抓拍](docs/tasks/P5_RECORDING.md)
- [P6 手持增稳](docs/tasks/P6_STABILIZATION.md)
- [P7 质量与发布](docs/tasks/P7_QUALITY.md)
- [P8 可选扩展](docs/tasks/P8_EXTENSIONS.md)

## 本轮执行范围

[A 型号核验](docs/reviews/P0_PART_A_REVIEW.md) · [B 图像与通信](docs/reviews/P0_PART_B_REVIEW.md) · [C 双端回放](docs/reviews/P0_PART_C_REVIEW.md)。实测仅使用既有硬件接口，未刷固件，未测试主动跟随、增稳或光学调焦。

[旧桌面方案](../outputs/edgevision-xf-plan/X5_JOB_PROJECT.md)和[旧人物方案](../outputs/edgevision-xf-plan/X5_PORTRAIT.md)作为设计沿革保留。后续以本目录的阶段编号、轴能力表和测试口径为准。
