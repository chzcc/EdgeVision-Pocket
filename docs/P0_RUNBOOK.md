# P0　复现与交接

**P0 核心验收通过 · 2026-12-24 复核原始记录**

| 核心项 | 实测结果 |
|---|---|
| [硬件](reviews/P0_PART_A_REVIEW.md) | RDK X5、C-20T 三轴、IMX415-FL2.8、CSI0、UART1 |
| [相机与通信](reviews/P0_PART_B_REVIEW.md) | 3840×2160 NV12，30.016 fps，连续 1,000 帧无缺号，10/10 启停，60 秒 5,999/5,999 应答 |
| [回位](reviews/P0_YAW_RETURN.md) | 跟随零角度静置 60 秒，偏航相对角 +0.20° 至 +0.38° |
| [工程](reviews/P0_PART_C_REVIEW.md) | P0 双端 Release 各 7/7，通过离线回放，串口打开次数 0 |

完整签收仍待主机 TSan 通过。[P1-B 长测](reviews/P1_PART_B_REVIEW.md)验证了通信连续性，姿态偏航读数变化仍需固定画面核对。三轴自稳、人物跟随和光学对焦未验收。

## 在 Windows 复算现有记录

从 EdgeVision-Pocket 目录执行。使用 Python 3.10+ 标准库，离线复算无需连接 X5。相机分析脚本会生成文件，在新的临时目录计算，保留原始证据。

```powershell
$camera = '../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4'
$uart = '../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme'
$review = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString()))
Copy-Item -LiteralPath "$camera/capture-raw.log" -Destination $review.FullName
python -B scripts/inventory/audit_capture.py $review.FullName
python -B scripts/inventory/yaw_report.py $uart "$review/yaw.svg"
python -B -m unittest discover -s tests -p 'test_*.py' -v
python -B scripts/pocket_workflow.py check
```

[偏航图](../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/yaw.svg)由脚本先核对串口原始字节，再按回包时间绘制。首尾角度与极值分别打印。两图纵轴不同，不能据此计算增稳比。

## 构建离线程序

在 Linux 主机的工程根目录下执行，各次使用全新的构建目录。在 X5 原生构建时将首个参数 host 换成 x5。Release、地址和线程检测分开运行并分别保存退出码。

```bash
bash scripts/test_native.sh host none build-release
bash scripts/test_native.sh host address build-asan
bash scripts/test_native.sh host thread build-tsan
./build-release/pocket_replay tests/fixtures/uart-motion.log
```

Windows 本轮使用 [Dockerfile](../scripts/host/Dockerfile) 构建 Linux x86_64 环境。已有本地镜像时可直接运行第二条。把 none 分别替换为 address、thread 复现其他两组。

```powershell
docker build -t edgevision-pocket-host:p0 -f scripts/host/Dockerfile .
docker run --rm --network none --mount "type=bind,source=$($PWD.Path),target=/src,readonly" edgevision-pocket-host:p0 bash scripts/test_native.sh host none /tmp/build
```

[程序](../src/main.cpp)仅接收普通文本日志。成功退出 0，解析失败退出 1，参数错误或非普通文件退出 2。正常输出包含 frames=6、simulated_span_ms=50、serial_open_attempts=0、motion_commands=0。无常驻服务，无需停止守护进程。不要把模拟时间用于计算串口实测延迟。

## 实机证据如何重建

1. 主会话独占板卡，按[环境表](ENV_REPORT.md)核实设备、传感器索引和占用情况。新建运行目录并保存[盘点脚本](../scripts/inventory/x5.sh)输出。首轮、失败和复测使用不同 run-id。
2. 参照[相机清单](../../outputs/edgevision-pocket/P0/B/20261223T065506.918908Z-uf76imn4/manifest.json)在独立空目录运行[构建脚本](../scripts/inventory/build_isp.sh)。从本机 SDK 示例提取初始化和释放代码，保留原厂文件。独立启动十次，每次取一帧。随后单进程取 1,000 帧，退出后再分析。脱敏预览仅供内部检查。
3. [零速测试记录](../../outputs/edgevision-pocket/P0/B/20261223T075414.433054Z-sakj0dme/manifest.json)仅用于追溯这次实测。该探针会写串口，不纳入离线回归。后续现场核验先确认固定基座、线缆余量、独立停机方式及人员值守，配合同步外部参考。发现意外动作先停测，不重放原始发送字节。
4. 运行后检查设备占用、样张处理、临时目录和退出码。敏感文件仅在内部归档。复盘见[问题索引](debug/INDEX.md)。

## 协作记录

两路离线任务分别负责[历史证据重算](../../outputs/edgevision-pocket/P0/A/offline-evidence/README.md)和[C++ 回放测试](../tests/test_replay.cpp)。主会话独占 X5、比对证据、负责修复与评审。固定统计和链接检查交给脚本。未测量多模型用量差值，不承诺节省比例。网站仅使用[已核准的教学摘要](site/SYNC_BRIEF.md)。
