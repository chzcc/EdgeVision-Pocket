# P2 备用链路验收 · 2026-12-25

**备用链路运行指标通过，原硬件 ISP 故障仍未关闭。** 10 轮启停、10 分钟采集和三轮吞吐测试使用 [旋转前的版本](../../../outputs/edgevision-pocket/P2/B/20261225T050018.508663Z-ksf77anc/versions.log)。按实机安装方向修正 180° 后，已完成 [独立短测](../../../outputs/edgevision-pocket/P2/B/20261225T051415.016735Z-_gdprfo_/audit.json)，未以新版重跑整套测试。两版的图像方向、性能和验收范围分列如下。

## P2-A　双路采集

[运行配置](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/pipeline.yaml) · [逐帧审计](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/audit.json) · [VIN](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/vin.csv) · [VSE](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/frames.csv) · [池统计](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/pool.csv)

```text
IMX415 3840×2160 RAW10 → VIN 缓冲 → CPU 四线程转换 → 归还 VIN
→ 刷新 1280×720 NV12 缓存 → VSE 输入
  ├─ 640×360 → 拷贝并归还 → 最新帧单槽 → BPU YOLO11n
  └─ 1280×720 → 拷贝并归还 → 独立预览线程
两路输出均完成后，才复用同一个 VSE 输入。
```

600 秒内 VIN 借还 18,010 次。两路各 18,010 帧、缺号 0，全数配对，最大持有各 1 帧。检测和预览间隔 P95 分别为 35.909 和 35.906 ms，收帧差 P95 为 0.424 ms。先匹配帧号与源时间戳，再核对输出序号、单调收帧时间和逐次归还。VIN 首帧前一次取帧失败与首次有效帧后的缺号分开计量。检测槽忙时丢弃 85 次发布，未导致采集缺号。两支路计数内拷贝量为 12,419,827,200 与 49,796,812,800 字节，未含 RAW 转换和模型内存。

[首中尾帧](../../../outputs/edgevision-pocket/P2/A/20261225T050216.241950Z-nd1jn9mo/samples.log) 分别为 0、9004、18009，两路缩至相同尺寸后平均绝对色差 2.96、2.93、2.80。两路相对方向一致，实际画面整体倒置。用户确认需要旋转 180°。该对照不能替代实物朝向与色卡标定。

## P2-B　启停与背压

| 测试 | 结果 |
|---|---|
| [独立启停](../../../outputs/edgevision-pocket/P2/B/20261225T050048.701764Z-7s63i5d2/lifecycle.tsv) | 10/10，每轮新进程取流 5 秒。另有 VIN 故障注入退出 1、SIGTERM 退出 143，合计 12/12 |
| [独立复算](../../../outputs/edgevision-pocket/P2/B/20261225T050048.701764Z-7s63i5d2/checked.json) | 常规十轮中 VIN、检测、预览各借出 1,490，归还 1,490，重复归还、未归还、释放失败、未完成均为 0。SIGTERM 单列，每池 29 借 29 还 |
| [压力测试](../../../outputs/edgevision-pocket/P2/B/20261225T050049.086658Z-yv65qxui/audit.json) | 10 个 300 ms 窗口各有 9 帧进入两支路，每个窗口 8 至 9 帧获得推理结果。26 秒 771 帧，29.65 FPS |
| [丢弃策略](../../../outputs/edgevision-pocket/P2/B/20261225T050049.086658Z-yv65qxui/pool.csv) | 预览共接收 840 帧，消费 760、替换 80。检测发布 830、槽忙 10。两池均归还 840 次 |

本次通过范围为软件转换加真实 VSE 双路。原 VIN → 硬件 ISP → VSE 的 [失败复测](../../../outputs/edgevision-pocket/P2/B/20261225T045247.807961Z-wk5jnig8/checked.json) 单独保留。未重载驱动，未修改系统开机配置。仅批准并执行本轮一次整板重启。

## P2-C　相机与 BPU

沿用 [同图对照和模型清单](P2_PART_C_REVIEW.md)。每轮预热 3 帧，单调时钟 60 秒。原始日志中的 5,320 条推理记录全部能在采集表定位，平均 29.56 FPS。CPU 用量按单核百分比计算，采集超过 100% 来自并行转换。

| 轮次 | 帧数 | FPS | 推理跳号 | BPU P50 ms | 四段总耗时 P50 / P95 / P99 ms | 采集 CPU |
|---|---:|---:|---:|---:|---|---:|
| [1](../../../outputs/edgevision-pocket/P2/C/20261225T050216.638566Z-no5ino4d/report.json) | 1772 | 29.53 | 29 | 13.75 | 15.28 / 17.07 / 17.76 | 123.2% |
| [2](../../../outputs/edgevision-pocket/P2/C/20261225T050217.008832Z-cojsnw2o/report.json) | 1778 | 29.63 | 24 | 13.69 | 14.97 / 15.81 / 16.64 | 119.4% |
| [3](../../../outputs/edgevision-pocket/P2/C/20261225T050217.392932Z-9v0urnan/report.json) | 1770 | 29.50 | 32 | 13.74 | 15.23 / 15.64 / 15.99 | 123.2% |

各阶段细分和资源统计见表内链接。四段不含采集、颜色转换和帧等待。倒置画面的结果只支持吞吐结论。未做实景空场误检测试。

## 方向修正与交付边界

[当前版本](../../../outputs/edgevision-pocket/P2/B/20261225T051331.479949Z-6gs3_swn/versions.log) 在 Bayer 转 NV12 时反向写入亮度与 UV 采样位置，保持 U/V 顺序，先旋转后分路。独立运行 11 秒，两路各 329 帧，缺号 0。[5 秒 BPU 短测](../../../outputs/edgevision-pocket/P2/B/20261225T051415.016735Z-_gdprfo_/summary.json) 处理 151 帧，每帧均有 person 框，最高置信度 0.892。该数字不代表检测准确率。实拍 PNG 仅供用户在本机核对，未交给学习站。

X5 上运行 `/home/sunrise/EdgeVision-Pocket/p2-raw180-6gs3_swn/run_raw.sh 60`。见 [部署文档](../../scripts/p2/README.md)、[问题索引](../debug/INDEX.md) 和 [验收工单](../tasks/P2_MEDIA.md)。本次不推进 P3，不驱动云台。
