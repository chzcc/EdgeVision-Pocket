# 分阶段实测与签收表

> 横线表示未测。每次回填链接到对应 run-id 的原始记录和评审单。主表只列摘要，完整要求见工单和公共规则。

| 编号 | 测量项 | 口径提示 | 实测及证据 | 结论 |
|---|---|---|---|---|
| P0-A | 型号及轴结构 | 配置记录、实物证据 | [订单与结构](reviews/P0_PART_A_REVIEW.md)确认 C-20T 三轴、IMX415-FL2.8 | 身份通过，未授权运动 |
| P0-B | 采集、启停与通信 | 1,000 帧，10 轮，60 秒 | [首轮缺 2 帧，复测缺 0 帧，10/10 启停，5,999/5,999 应答](reviews/P0_PART_B_REVIEW.md) | [回位复测](reviews/P0_YAW_RETURN.md)静置 6,001 笔全部在 ±3° 内 |
| P0-C | 离线构建 | 模拟输出不打开串口 | [双端 Release 和 ASan 各 7/7，TSan 主机 0/7、X5 7/7](reviews/P0_PART_C_REVIEW.md) | 主机 TSan 阻塞 |
| P1-A | 协议与伪终端 | 样例、拆包与异常恢复 | [19 条对照、425 个拆分点，X5 三组各 11/11](reviews/P1_PART_A_REVIEW.md) | 功能通过，主机 TSan 2/11 |
| P1-B | 通信周期 | 600 秒逐秒统计、应答比例 | [每秒 100 帧，60,000/60,000，最大间隔 10.165 ms，撤销后新增非零 0](reviews/P1_PART_B_REVIEW.md)；[X5 三门禁 17/17（`P1-B-004` 闭环）](reviews/C1_CPP_MEDIA_BPU_REVIEW.md) | 通过 |
| P1-C | 方向和保持 | 每个授权轴每方向 5 次 | [俯仰 10/10](reviews/P1_PART_C_REVIEW.md)；[偏航 10/10（`179/179` 帧、`1,401` 对零 CRC 错误、`roll/pitch=0`、`+3°/s→dx+`）](reviews/A3_YAW_AND_COEX_REVIEW.md) | 机载双轴通过（`external_video: UNVERIFIED`） |
| P2-A | 双路采集 | 10 分钟与时钟验证 | [18,010 对，缺号 0，收帧差 P95 1.249 ms](reviews/P2_PART_A_REVIEW.md) | 双路基线通过，曾发生一次 −217 |
| P2-B | 资源归还 | 10 轮，未归还 0 | [RAW 备用链路 10/10，三池各 1,490 借还，10 次预览阻塞通过](reviews/P2_RECOVERY_REVIEW.md) | 备用链路通过，[硬件 ISP 故障保留](reviews/P2_PART_B_REVIEW.md) |
| P2-C | BPU 基线 | 30 组输入、3 × 60 秒 | [64 对框最低 IoU 1.000，29.38 / 29.60 / 29.58 FPS](reviews/P2_PART_C_REVIEW.md) | 通过，未做实景空场误检测试 |
| P3-A | 标注集 | 6 类共 ≥18 段 | — | 待测 |
| P3-B | 主角关联 | 3 种节奏，误授权 0 | — | 待测 |
| P3-C | 锚点 | 覆盖率、误差 P95 | — | 待测 |
| P4-A | 几何校准 | 留出 RMS、五点方向 | 离线 Brown-Conrady 求解器已验证（`RMS 1.64e-7 px`）；无棋盘格，实物标定未做 | 离线通过（实物延期） |
| P4-B | 台架阶跃 | ≥18/20，分方向 ≥4/5 | — | 待测 |
| P4-C | 人物构图 | 每轮 ≥85%，误换人 0 | — | 待测 |
| P5-A | 录像 | 10 分钟解码、启停 10 次 | [10/10 启停、600s 1080p `30.018 FPS`、18,011 帧零解码错误、时长误差 `0.061%`、慢盘采集 P95 `33.73 ms`](reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md)；[30m 真串口并发 `53,959` 帧零解码错误、背压丢帧 `75`（`0.139%`）](reviews/P7C_30MIN_SOAK_REVIEW.md) | 通过（含 30m 串口负载） |
| P5-B | 抓拍 | ≥18/20，错帧 0 | [20 次授权 `18/20` 原子落盘、零错帧/重复/误报（停稳角速度为台架注入）](reviews/C3_VPU_RECORD_SNAPSHOT_REVIEW.md) | 链路通过（实机角速度待 A3） |
| P5-C | 整机演示 | 3 轮，录像负载对照 | [PTY 3/3 `--demo` + A/B 3×60 s 均 `6,000/6,000` `>20 ms=0`](reviews/D3_UNIFIED_APP_REVIEW.md)；[真 `/dev/ttyS1` 60 s 共存 `6,000/6,000`、P95 `10.056 ms`、Max `15.726 ms`、`>20 ms=0`、`30.015 FPS` 零丢帧](reviews/A3_YAW_AND_COEX_REVIEW.md) | 通过（含真串口 1080p 共存） |
| P6-A | 增稳 | 分轴分频段 RMS、滚转 P95 | [E6 `HorizonEstimator` 行主序 NEON 垂直滑窗：0°/5°/−8°/12° 最大误差 `0.0504°`，X5 `1.2 GHz` `4.83 ms`（较 E5 `−33.0%` / 较 `4f24293` `−53.9%`）](reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md) | 算法 X5 已测（手持增稳待拍） |
| P6-B | 模式切换 | 6 个方向各 5 次 | — | 待测 |
| P6-C | 手持跟拍 | 每轮 ≥80%，误换人 0 | [E6 `--demo --horizon --eis`（`stride=1/3`）均 `exit_rc=0`，控制 `100%` `>20 ms=0`，同口径 `horizon_ms` P50 `14.24→9.52 ms`](reviews/E6_REALTIME_HORIZON_HYGIENE_STUDIO_REVIEW.md) | 台架演示完成（手持跟拍待拍） |
| P7-A | 清晰度 | 4 档物距与混淆矩阵 | — | 待测 |
| P7-B | 帧龄与异常 | 12 轮对照、6 类故障 | [60/60 故障零撤权后非零；`stall60` A/B P95 `180.04→86.71 ms`（超期 `35.9%→0%`）；实机 3×60s P95 `42.07–42.12 ms`、`FrameLease` 零泄漏（R1 `fd 6→13` 为 BPU 惰性单例，R2/R3 `13→13`）](reviews/P7B_LATENCY_FAULT_REVIEW.md) | 通过（PTY 闭环零物理运动） |
| P7-C | 长稳 | 实机 30 分钟、模拟 2 小时 | [实机 30m：UART `179,999/179,999`（100%，`>20ms=1`）、采集 `54,064` 帧（`30.036 FPS`）、BPU `54,063` 帧、VPU `53,959` 帧 `ffmpeg` 零解码错误、`FrameLease 108,127/108,127`、FD `105→105`、RSS `32,924 KiB`、最高温 `82.52°C`](reviews/P7C_30MIN_SOAK_REVIEW.md) | 实机 30m 通过（模拟 2h 延期） |
| P8-A | 光学 AF | 近远切换 ≥18/20 | — | 待测 |
| P8-B | 电子防抖 | 残差、保留画幅与黑边 | — | 待测 |
| P8-C | 手势录像 | 误触与歧义测试 | — | 待测 |

## 每轮记录样式

| 试验 ID | 设备与配置 | 样本量 | 成功 / 失败 / 跳过 | P50 / P95 / P99 / 最大 | 单位 | 日志 |
|---|---|---|---|---|---|---|
| — | — | — | — | — | — | — |

按轮保留分子与分母。对照组不得只填效果最好的一次。错人、异常运动和越限单列，不能用平均数抵消。可选项未做时注明原因。

[返回路线图](ROADMAP.md) · [评审模板](reviews/REVIEW_TEMPLATE.md)
