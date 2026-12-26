# P0-B　出图与 UART1 通信基线

**2026-12-23　采集通过，零速通信通过，机械静止待核实。** [工单](../tasks/P0_HARDWARE.md)中的通信测试只覆盖 60 秒收发。未确认底座在整个测试窗口内是否静止，暂不签收静态姿态基线。未授权任何轴主动运动。

主会话独占 X5，先测 CSI0，再单独测 UART1。设备与安装条件见[现场表](../ENV_REPORT.md)。[板端盘点](../../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/inventory.txt)和[初始化日志](../../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/probe-1.log)确认这版镜像上索引 11 对应 IMX415。首轮查询中一项内核参数无读取权限，见[原始记录](../../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/sample-info.log)。未改系统设置。

**后续更新**　[专门回位与静置复测](P0_YAW_RETURN.md)完成。以下保留首轮结果，原试验底座是否移动仍待核实。

## 相机

| 口径 | 首轮，采集时写盘 | 复测，采完后写盘 |
|---|---:|---:|
| 取得有效帧 | 1,000 / 1,000 | 1,000 / 1,000 |
| 帧号范围与缺号 | 0–1001，缺 2 和 502 | 0–999，无缺号 |
| 帧号或时刻非递增 | 0 | 0 |
| 独立启动出图 | 10 / 10 | 10 / 10 |
| 应用收帧率 | 29.957 fps | 30.016 fps |
| 帧间隔 P50 / P95 / 最大，ms | 33.307 / 35.057 / 85.741 | 33.312 / 34.080 / 35.718 |
| 复算 | [首轮统计](../../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/capture-summary.json) | [复测统计](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/capture-summary.json) |

- [构建](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/build.log)与[命令及退出码](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/manifest.json)保留板端依赖和探针摘要。对[原始输出](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/capture-raw.log)按分隔符拆出[十轮启停](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/restart.log)与[逐帧表](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/capture.csv)。用 999 个 CLOCK_MONOTONIC 收帧间隔算帧率，P95 取升序第 950 个值。SDK 原时间戳另存，未作曝光延迟推算。
- ISP 输出 NV12 3840×2160，SDK 报告公共 stride 3840、vstride 2160。Y / UV 分别占 8,294,400 / 4,147,200 B。每帧校验布局、大小、返回值及稀疏亮度范围。抽检[首帧](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/sample-0000.nv12.png)、[中帧](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/sample-0499.nv12.png)、[尾帧](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/sample-0999.nv12.png)的 32×18 降采样预览与[平面统计](../../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/planes.log)。首帧色调有差异，未见明显花屏。抽检无法排除所有局部或瞬时错误。首次平面统计脚本缩进错误已单独留档。
- P0-B-001 记录了存图时机调整。复测达标，尚未证明两次缺号的唯一原因。原图未进入站点。

## 串口

- 用户确认 40Pin 8、10 脚接 UART1。只使用 /dev/ttyS1，115200 8N1。每次 40 B 零速保持请求、26 B 应答。三轴字段 0x90，命令码 0，无非零速度、回中或自动动作。固件原始值 0x26，手动状态 4，硬件错误字段全零。
- [实测窗口](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/serial-summary.json)为 60.000140 s。目标周期 10 ms，实际发出 5,999 帧，收到 5,999 帧有效应答。相邻写调用完成的最大间隔 19.570327 ms，超过 20 ms 共 0 次。分母取实际请求数，少于名义 6,000 个周期。该数字不代表执行器已响应。
- [原始字节](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/serial.bin)共 395,934 B。第 n 笔从 66×n 字节起，与[时间及状态表](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/serial.csv)的 seq 对应。独立[复核结果](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/audit.log)确认双向 CRC、时序、零速请求及回包字段。见[运行清单](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/manifest.json)。
- **P0-B-002**　[偏航曲线](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/yaw.svg)显示电机相对角介于 −55.83° 和 +12.74°，同时相机姿态角介于 −81.26° 和 −80.24°。两者参照系不同。没有同步基座或独立画面，无法判断是外部转动、安装变化还是其他原因。静置对照及独立参考留待现场核查。
- [现场清理](../../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/cleanup.log)确认串口已释放、无 P0 进程，专用临时目录已移除。

[调试记录](../debug/P0_DEBUG_LESSONS.md) · [复核步骤](../P0_RUNBOOK.md) · [实测表](../BENCHMARK_TEMPLATE.md)
