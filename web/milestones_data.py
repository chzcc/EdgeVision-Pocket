"""Public benchmark figures and the metric columns of the reviewed soak trace."""

REVIEWS = "docs/reviews/"

MILESTONES = {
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
