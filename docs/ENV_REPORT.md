# 环境与轴能力确认单

> P0 现场登记 · 2026-12-23。订单识别和实测结果分别标记，横线表示尚未测量或缺少证据，每一轮配置变更创建新版本。

## 现场登记

| 项目 | 历史线索或检查内容 | 本次结果与证据 |
|---|---|---|
| X5 主板 | 版型、内存、系统镜像、内核、SDK、编译器 | [RDK X5 V1.0](<../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/inventory.txt>)，Ubuntu 22.04.5 LTS，Linux 6.1.83 aarch64，MemTotal 7250308 KiB，G++ 11.2.0，CMake 3.22.1 |
| 相机 | 历史 IMX415、CSI0、地址 0x1A。复核实际端口和输出 | [CSI0，IMX415，四通道 RAW10，0x0514](<../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/probe-1.log>)，索引 11 仅限本镜像 |
| 镜头 | 标识、焦距、镜片是否可电动移动、驱动接口 | 订单 IMX415-FL2.8，标称 2.8 mm，电动调焦待证 |
| 云台型号 | 订单与手册 | [先飞 C-20T 三轴](reviews/P0_PART_A_REVIEW.md)，固件字节 0x26，回报立装 |
| 通信 | 设备节点、占用者、115200 8N1、协议版、原始状态 | [UART1 /dev/ttyS1](<../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/serial-summary.json>)，XF(A5) V1.0.4，手动状态 4 |
| 安装 | 净空、支架、排线、可用软限位、供电与停机办法 | 回位前确认固定、值守、净空、排线余量及独立断电。软限位未验证，日常主动运动未开放 |
| 图像链 | VIN、ISP、VSE、时域、格式、各平面 stride 与缓冲数 | [NV12 3840×2160](<../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/capture-summary.json>)，共用 stride 3840、vstride 2160，Y/UV 8294400/4147200 B，VSE 未启用 |
| 模型 | 来源、文件摘要、输入尺寸、布局、量化、运行时和阈值 | P0 未加载模型。hobot-camera 3.1.1，hobot-multimedia 3.0.5，hobot-dnn 3.0.4 |
| 运行 | 提交号、构建类型、频率策略、环境温度、存储余量 | [构建清单和文件摘要](<../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/none.log>)，未改频率，初始可用 6.9 GiB，温度未测 |

## 三轴分别核实

| 轴 | 机械存在 | 可控 | 反馈可信 | 已验稳 | 正负方向与软限位 | 证据 |
|---|---|---|---|---|---|---|
| 指向 yaw | 有 | [已回位](reviews/P0_YAW_RETURN.md)，点动未测 | 相对角已核查，绝对姿态待核查 | 未知 | — | P0-B-002 |
| 俯仰 pitch | 有 | P1-C 台架点动已观察 | 反馈方向已观察，可信度待复核 | 未知 | 正向 cam_pitch+、mtr_pitch−、背景 dy−；反向相反。软限位未标定 | [P1-C axis-map](../../outputs/edgevision-pocket/P1/C/20261224T021128.399254Z-9mer8r3r/axis-map.csv) |
| 滚转 roll | 有 | 未知 | 待分轴核验 | 未知 | — | P0-A 订单 |

P0 记录结构与标识。P1 在台架核对可控性、方向与反馈。P6 用独立图像测量验稳。安装标志不代表轴数。不能因为固件返回三组字段就自动开启三轴。没有单独控制需求的轴可以只验证固件增稳，明确未验证主动控制。

## 逻辑接线与权限

- 图像路径　IMX415-FL2.8 → 先飞套装底板 → X5 CSI0 → VIN → ISP。按运行时拓扑记录，未据此推断连接器丝印。
- 控制路径　X5 40Pin 8（TX）→ 云台 RX，10（RX）← 云台 TX，信号共地。用户确认 UART1；[板端接口记录](<../../outputs/edgevision-pocket/P0/B/20261223T064801.071045Z-e6wf218j/pinout.log>)显示 ttyS5 为蓝牙，ttyS0 是控制台。USB 模块不在本次通信路径。
- P1-B [实机记录](../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/uart-summary.json)　固件 0x26，立装，手动 4，控制字节 90 / 90 / 08。600 秒偏航相对角 +0.14° 至 +0.26°，姿态偏航解绕净变化 −114.25°。保留观测，不据此推断镜头实际旋转角度。
- P1-C [俯仰轴向记录](../../outputs/edgevision-pocket/P1/C/20261224T021128.399254Z-9mer8r3r/axis-map.csv)　±3°/s、各 400 ms、正反各 5 次；像素 dy 向下为正，正向 cam_pitch+、mtr_pitch−、背景 dy−，反向相反。外拍未核验。最后一次静置控制位为 90 90 00，仅适用于本次上电，不是通用默认值。
- 逻辑接线观察提示　P1-C 仅完成俯仰台架方向观察，不构成全轴授权；外拍未核验，机械软限位未标定。保持 motion_authorized: false。
- 三轴额定结构来自订单和规格书。认证前不把额定行程写成可用限位。[hardware.yaml](../configs/hardware/hardware.yaml) 仅作现场记录。

## P2　板端检测环境

2026-12-24 在 RDK X5 V1.0 复核。Ubuntu 22.04.5 LTS，Linux 6.1.83 aarch64，BPU Platform 1.3.6，HBRT 3.15.55.0，DNN 1.24.5，模型构建器 1.24.3。使用系统 Python 3.10 的 `-s -B`、NumPy 1.26.4、OpenCV 4.10.0 和 hbm_runtime。OMP 与 OpenBLAS 线程数均为 1。未修改系统 Python 环境。

采集端固定 IMX415 CSI0，传感器索引 11，VIN → ISP → VSE。检测 640×360、预览 1280×720，两路均为 NV12。测试版本、模型哈希、阈值及复现方式见 [P2-C 评审](reviews/P2_PART_C_REVIEW.md) 和 [板端说明](../scripts/p2/README.md)。

## 既有证据的边界

- [抓帧记录](../../outputs/x5-check/capture.log)包含两帧 3840×2160 ISP 输出，无法证明持续录制帧率。
- [串口探测](../../outputs/x5-check/uart-probe.log)、[点动记录](../../outputs/x5-check/uart-motion.log)和[解析表](../../outputs/edgevision-xf-plan/uart-feedback-audit.csv)共有 16 条已保存回包。缺少完整发送时间序列，不能推出链路成功率。
- 点动 start 到 hold，俯仰姿态角从 −0.21° 到 +1.54°，相对角从 +3.56° 到 +1.74°。先区分坐标系和轴序，再用同步录像核验指令符号。

[返回路线图](ROADMAP.md) · [P0 工单](tasks/P0_HARDWARE.md)
