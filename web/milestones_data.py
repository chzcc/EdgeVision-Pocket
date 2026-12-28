"""Public benchmark figures and the metric columns of the reviewed soak trace."""

REVIEWS = "docs/reviews/"

# Acceptance evidence follows docs/BENCHMARK_TEMPLATE.md. Partial passes can
# appear both under the verified scope and under pending.
ACCEPTANCE = [
    ("P0-A", "型号及轴结构", "订单与结构确认 C-20T 三轴、IMX415-FL2.8", "身份通过，未授权运动", "hardware"),
    ("P0-B", "采集、启停与通信", "首轮缺 2 帧，复测缺 0 帧；10/10 启停，5,999/5,999 应答；回位复测 6,001 笔均在 ±3° 内", "通过", "hardware"),
    ("P0-C", "离线构建", "双端 Release、ASan 各 7/7；TSan 主机 0/7、X5 7/7", "主机 TSan 阻塞", "offline pending"),
    ("P1-A", "协议与伪终端", "19 条对照、425 个拆分点，X5 三组各 11/11", "功能通过，主机 TSan 2/11", "offline pending"),
    ("P1-B", "通信周期", "每秒 100 帧，60,000/60,000，最大间隔 10.165 ms，撤销后新增非零 0；X5 三门禁 17/17", "通过", "hardware"),
    ("P1-C", "方向和保持", "俯仰与偏航各 10/10；偏航 179/179 可用帧，1,401 对零 CRC 错误，roll/pitch=0，+3°/s → dx+", "机载双轴通过，外部录像未验", "hardware pending"),
    ("P2-A", "双路采集", "18,010 对，缺号 0，收帧差 P95 1.249 ms", "双路基线通过，曾出现 −217", "hardware"),
    ("P2-B", "资源归还", "RAW 备用链路 10/10，三池各 1,490 借还，10 次预览阻塞通过", "备用链路通过，原硬件 ISP 故障记录保留", "hardware pending"),
    ("P2-C", "BPU 基线", "64 对框最低 IoU 1.000，29.38 / 29.60 / 29.58 FPS", "通过，实景空场误检未验", "hardware pending"),
    ("P3-A", "标注集", "—", "待测", "pending"),
    ("P3-B", "主角关联", "—", "待测", "pending"),
    ("P3-C", "锚点", "—", "待测", "pending"),
    ("P4-A", "几何校准", "离线 Brown-Conrady RMS 1.64e-7 px", "离线通过，实物棋盘格标定延期", "offline pending"),
    ("P4-B", "台架阶跃", "—", "待测", "pending"),
    ("P4-C", "人物构图", "—", "待测", "pending"),
    ("P5-A", "录像", "10/10 启停；600 s 1080p 30.018 FPS，18,011 帧零解码错误，时长误差 0.061%，慢盘采集 P95 33.73 ms；30 min 真串口并发 53,959 帧零解码错误，背压丢帧 75（0.139%）", "通过（含 30 min 串口负载）", "hardware"),
    ("P5-B", "抓拍", "18/20 原子落盘，零错帧、重复、误报；停稳角速度为台架注入", "链路通过，实机角速度待验", "offline pending"),
    ("P5-C", "整机演示", "PTY 3/3；A/B 3×60 s 均 6,000/6,000，>20 ms=0；真串口 60 s 6,000/6,000，P95 10.056 ms，Max 15.726 ms，>20 ms=0，30.015 FPS 零丢帧", "通过（含真串口 1080p 共存）", "hardware"),
    ("P6-A", "增稳", "—", "待测", "pending"),
    ("P6-B", "模式切换", "—", "待测", "pending"),
    ("P6-C", "手持跟拍", "—", "待测", "pending"),
    ("P7-A", "清晰度", "—", "待测", "pending"),
    ("P7-B", "帧龄与异常", "60/60 PTY 故障零撤权后非零；stall60 A/B P95 180.04→86.71 ms（超期 35.9%→0%）；实机 3×60 s P95 42.07–42.12 ms，FrameLease 零泄漏（R1 fd 6→13 为 BPU 惰性单例，R2/R3 13→13）", "通过（PTY 闭环零物理运动）", "hardware"),
    ("P7-C", "长稳", "实机 30 min，UART 179,999/179,999（>20 ms=1），采集 54,064 帧（30.036 FPS），BPU 54,063 帧，VPU 53,959 帧零解码错误，FrameLease 108,127/108,127，FD 105→105，末次 RSS 32,924 KiB，最高温 82.52°C", "实机 30 min 通过，模拟 2 h 延期", "hardware pending"),
    ("P8-A", "光学 AF", "—", "待测", "pending"),
    ("P8-B", "电子防抖", "—", "待测", "pending"),
    ("P8-C", "手势录像", "—", "待测", "pending"),
]

MILESTONES = {
    "matrix": [
        dict(id=ident, title=title, evidence=evidence, result=result, filters=filters.split())
        for ident, title, evidence, result, filters in ACCEPTANCE
    ],
    "questions": [
        {"question": "P2-B-002 复启无帧如何定位和验收？",
         "answer": "A1 补齐 ISP→VSE、VIN→ISP 逆序解绑与相机 detach，并在进程间留 1 s。按此条件实测 12/12 通过，原故障未复现，唯一根因仍未确认。RAW 备用链路提供独立对照。",
         "sources": [REVIEWS + "P2_PART_B_REVIEW.md", REVIEWS + "A1_P2R_REVIEW.md"]},
        {"question": "C1 的向量化后处理收益如何衡量？",
         "answer": "C3 短测对照 C1，postprocess P50 从 17.65 ms 降到 9.98 ms（−43.4%）。同轮 infer P50 从 13.69 ms 升到 21.42 ms，阶段收益和端到端耗时要分别看。",
         "sources": [REVIEWS + "C1_CPP_MEDIA_BPU_REVIEW.md", REVIEWS + "C3_VPU_RECORD_SNAPSHOT_REVIEW.md"]},
        {"question": "XF(A5) 绝对偏航漂移时，如何设置软限位？",
         "answer": "600 s 保持中绝对偏航漂移 −114.25°。软限位读取 mtr_yaw 和 mtr_pitch 相对编码器角，按实测极性判断外推越限。反馈失效时立即归零撤权。",
         "sources": [REVIEWS + "P1_PART_B_REVIEW.md", REVIEWS + "A3_YAW_AND_COEX_REVIEW.md"]},
        {"question": "C3/P7-C 如何隔离慢盘背压并验证 30 分钟长稳？",
         "answer": "有界录像队列在背压时丢弃录像帧，帧租约和 UART 控制周期独立复核。30 min 实机中背压丢弃 75 帧（0.139%），53,959 帧零解码错误，UART 179,999/179,999，FrameLease 借还 108,127/108,127，FD 105→105。",
         "sources": [REVIEWS + "C3_VPU_RECORD_SNAPSHOT_REVIEW.md", REVIEWS + "P7C_30MIN_SOAK_REVIEW.md"]},
    ],
    "cards": [
        {"id": "A3", "title": "偏航点动与真串口共存", "value": "10/10",
         "details": ["179/179 可用画面 · 1,401 对完整收发，零 CRC 错误",
                     "真串口共存 60 s · 6,000/6,000 · >20 ms = 0",
                     "external_video: UNVERIFIED"],
         "sources": [REVIEWS + "A3_YAW_AND_COEX_REVIEW.md"]},
        {"id": "C1", "title": "硬件 ISP 与 YOLO11n", "value": "64/64",
         "details": ["30 图对齐 · min_iou = 0.999997",
                     "后处理 P50 17.65 → 9.98 ms（−43.4%，C3 对照）",
                     "60 s · 29.97 FPS · FrameLease 3600/3600 · FD 73→73"],
         "sources": [REVIEWS + "C1_CPP_MEDIA_BPU_REVIEW.md", REVIEWS + "C3_VPU_RECORD_SNAPSHOT_REVIEW.md"]},
        {"id": "C3", "title": "1080p 硬编与抓拍", "value": "30.018 FPS",
         "details": ["录像启停 10/10 · 连录 600 s · 18,011 帧，零解码错误",
                     "时长误差 0.061% · 原子抓拍 18/20"],
         "sources": [REVIEWS + "C3_VPU_RECORD_SNAPSHOT_REVIEW.md"]},
        {"id": "D3", "title": "整机演示与录像 A/B", "value": "3/3",
         "details": ["--demo 演示 · 录像 A/B 6×60 s · 控制 36,000/36,000 · >20 ms = 0",
                     "X5 Release / ASan / TSan 均 20/20"],
         "sources": [REVIEWS + "D3_UNIFIED_APP_REVIEW.md"]},
        {"id": "P7-C", "title": "全栈实机长稳", "value": "30 min",
         "details": ["偏航 +8.38° → +0.18°（90 90 00）· 静置跨度 0.25°",
                     "UART 179,999/179,999（100%）· >20 ms = 1",
                     "采集 54,064 帧（30.0355 FPS）· BPU 54,063 帧",
                     "VPU 53,959 帧 · ffmpeg 零解码错误 · FrameLease 108,127/108,127",
                     "FD 105→105 · 末次 RSS 32,924 KiB · 最高温 82.52°C"],
         "sources": [REVIEWS + "P7C_30MIN_SOAK_REVIEW.md", "docs/BENCHMARK_TEMPLATE.md"]},
    ],
    "architecture": [
        ["复用迁移", "YOLO 检测结构 · ByteTracker · 有界队列", "单调时钟过期 · LatestSlot · epoch 主角选择"],
        ["方法论延续", "帧缓冲 RAII · NV12 stride · 背压隔离", "X5 HBN 帧租约 · 分段计时 · 故障注入与长稳"],
        ["Pocket 新增", "多路边缘视频分析", "100 Hz 云台安全门控 · 视觉伺服 · 构图与清晰度 · VPU 录像"],
    ],
    "boundaries": [
        ["延期", "P4-A 实物棋盘格标定", "离线 Brown-Conrady RMS 1.64e-7 px"],
        ["延期", "P7-C 模拟 2h 压测", "已完成实机 30 min"],
        ["UNVERIFIED", "A3 外部同步录像", "机载画面与编码器已交叉验证"],
        ["环境阻塞", "P0-C-002 主机 Docker TSan", "X5 原生 TSan 20/20"],
    ],
    # P7-C review §2.3 and its linked telemetry.csv. Only elapsed time and metrics are exported.
    "soak": {
        "step_s": 30, "last_s": 1775, "steady_start_s": 30,
        "temp_c": [57.26, 70.55, 72.94, 74.12, 75.34, 75.97, 76.9, 77.49, 78.07, 78.22,
                   78.27, 78.95, 79.44, 79.83, 79.93, 80.12, 80.27, 80.32, 80.56, 80.86,
                   81.25, 81.2, 81.0, 81.1, 81.25, 81.3, 81.25, 81.15, 81.3, 81.3,
                   81.3, 81.35, 81.35, 81.54, 81.49, 81.79, 81.69, 81.44, 81.74, 81.59,
                   81.49, 81.44, 81.39, 81.88, 81.93, 81.39, 81.35, 81.3, 81.69, 81.98,
                   82.13, 82.08, 82.27, 82.32, 82.27, 82.47, 82.52, 82.47, 82.47, 82.52],
        "rss_kib": ([29432] * 4 + [29696] * 2 + [29684] * 7 + [29804, 29528]
                    + [32688] * 2 + [32952] * 24 + [29772] + [32932] * 5 + [32924] * 12),
        "fd": [105] * 59,
        "source": REVIEWS + "P7C_30MIN_SOAK_REVIEW.md",
    },
}
