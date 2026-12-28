# P1　串口调度与撤销排障记录

## P1-B-001　为什么 TSan 失败最后显示缺少 run.json

**[BUG] 现象**　[首轮 thread.log](../../../outputs/edgevision-pocket/P1/B/20261223T082004.342954Z-zbn__3ih/thread.log)的 uart_worker 测试出现 FileNotFoundError。按先后顺序看，子进程启动阶段已经出现 ThreadSanitizer 的 unexpected memory mapping。工作循环没有来得及生成运行清单。测试器又尝试读取文件，产生第二个错误。

**定位与修复**　把[首次脚本](../../../outputs/edgevision-pocket/P1/B/20261223T082004.342954Z-zbn__3ih/test_worker.py)与[第一次修复](../../../outputs/edgevision-pocket/P1/B/20261223T082740.371468Z-0q_mbz6c/test_worker.py)对照。打开文件前先检查退出状态和产物是否存在，失败时直接输出场景名和子进程退出码。启用 POCKET_PTY_ARTIFACTS 时将伪终端收到的原始字节、事件、退出码和已有文件单独保留。无论什么退出码，缺失运行清单都会判失败。

**复测**　[第一轮修复日志](../../../outputs/edgevision-pocket/P1/B/20261223T082740.371468Z-0q_mbz6c/thread.log)能看到退出码 66。[最终版本](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/thread.log)中 hold 场景退出 −11，其他多个场景在生成清单前退出 66。退出 −11 表示子进程被 SIGSEGV 终止，未确认与映射失败同源。最终完整主机 TSan 0/13。Release 与 ASan 均 13/13。关闭测试器的连带错误，主机运行时问题继续沿用 [P0-C-002](P0_DEBUG_LESSONS.md)。未放宽失败断言。

**[NOTE] 面试追问**　连运行清单都没有时，为什么要保留子进程退出码和标准错误？它们能区分启动失败、测试逻辑失败和日志写入失败，避免把后继报错当成第一现场。

## P1-B-002　收到取消、反馈静默与设备保护的处理为何不同

**[SPEC] 受控注入**　以下为[主机 Release 伪终端记录](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/scenarios.csv)。所有非零命令只到内核创建的伪终端。发出端 tx.csv 与对端 wire.bin 逐字节核对。各序列都有非零正例，排除了“全程只发零”的假通过。

| 场景 | 撤销前非零帧 | 撤销后新增非零帧 | 对照 |
|---|---:|---:|---|
| 主动取消 | 8 | 0 | [取消时间](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/cancel/events.csv)到[保持帧写完](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/cancel/tx.csv)为 17,501 ns |
| 运动期间停止应答 | 3 | 0 | [最后反馈](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/active_silent/rx.csv)加 30 ms 为截止点，[发送记录](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/active_silent/tx.csv)和[故障记录](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/active_silent/events.csv)分别核对 |
| 运动期间回报保护 | 1 | 0 | [保护帧](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/active_protection/rx.csv)和[故障记录](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none-pty/active_protection/events.csv) |

**[NOTE] 时间边界**　静默用例中，上次反馈为 513334423068 ns，失效界限是 513364423068 ns。最后一次非零写完在 513364302864 ns，早于界限 120,204 ns。下一次调度发现超时后关闭连接，故障事件记于 513374250362 ns。30 ms 是判定阈值，实际检测还受调度周期影响。故障事件在关闭串口后记录，不能当作精确的判定时刻。取消到写完也不包括用户点击进入调度线程前的等待。

**防回归**　[时钟模拟](../../tests/pty/test_gate.cpp)覆盖等于过期时刻、迟到反馈、积压、代号和重复帧。[伪终端](../../tests/pty/test_worker.py)用健康取消和故障退出分别断言。链路失效时未宣称零速命令已送达或电机已停稳。所有原始材料限内部复核。

## P1-B-003　偏航从 −179.99° 跳到 +179.99°，实际变化有多大

**[SPEC] 观察**　[回绕窗口](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/wrap-window.csv)中，第 35,804 笔姿态偏航为 −179.99°，相对偏航 +0.18°。约 10 ms 后第 35,805 笔分别为 +179.99°、+0.17°。直接相减得到 +359.98°，按最短角差得到 −0.02°。这一步是角度表示跨界，不能解读为电机突然转了一圈。

**[BUG] 统计修正**　只看最小最大值会丢掉连续变化方向。保留原始数据，以 0.01° 整数计算相邻差值，按 `(差值 + 18000) % 36000 - 18000` 归一化后累计。成立条件是相邻两笔真实变化小于半圈，长缺口时要另行核查。增加正向、反向跨界与单样本测试，见[回归结果](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/audit-tests.log)。

**[?] 仍待查**　[审计摘要](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/uart-summary.json)显示本轮只有一次跨界，相邻最大角差 0.04°。解绕后姿态偏航净变化 −114.25°，约 −0.19042°/s。全程相对偏航仅 +0.14° 至 +0.26°。跨界解释了某一笔突跳，但不能解释持续的航向变化。与 [P0-B-002](../reviews/P0_YAW_RETURN.md) 一并跟踪。P1-C 先在固定基座和可见固定参照下同步记录画面、角速度、相机姿态与相对角，再区分姿态估计和实际机械偏移。未经独立验证不使用绝对偏航闭环，未自行校准。

**[NOTE] 面试追问**　如何区分串口丢包、角度回绕和传感器慢漂？分别查帧与时间连续性、相邻归一化角差、固定参照下的长期趋势。CRC 只校验接收数据完整性。

## P1-B-004　X5 的 ASan 伪终端测试退出超时

**[SPEC]**　[原始日志](../../../outputs/edgevision-pocket/P1/B/20261223T082905.965834Z-ugmk9kiv/address.log)中 hold、cancel、crc、disconnect 在等待子进程退出时超过 2 秒。整组 12/13。Release 和独立 TSan 各 13/13。尚未区分消毒器退出开销和工作进程阻塞。后续分别标记末次收发、串口关闭、日志写完与进程退出，不改变 30 ms 反馈超时。此项没有使用真实 UART1。

**[2026-12-28 实测定因]**　X5 预检 [test-native-address.log](../../../outputs/edgevision-pocket/preflight/20261228T020540Z-x5/test-native-address.log) 显示 X5 原生 Release 和 Full TSan 均 **17/17** 通过，ASan/LSan 为 **16/17**（0 报错），且单次无串口测试耗时均达 `5.44–5.47 s`（`bad_sample` `5.45 s`、`replay_cli` `5.44 s`、`missing_file` `5.47 s`）。证实 X5 ASan/LSan 进程退出开销本身超过 `test_worker.py` 硬编码的 `task.wait(timeout=2)`，后续仅需按 ASan 场景放宽测试器等待时间即可关闭。

**[2026-12-28 修复关闭]**　提交 `fd8a1b7` 在 `CMakeLists.txt` 对 `POCKET_SANITIZER STREQUAL "address"` 设置 `TIMEOUT 120` 与 `ENVIRONMENT "POCKET_ASAN=1"`，在 `tests/pty/test_worker.py` 仅当 `POCKET_ASAN=1` 时放宽 `task.wait(timeout=12)` 与 `elapsed<90`（保留全部 30 ms / ≤20 ms 安全断言）。X5 复验 [preflight/20261228T024326Z-x5-p1b004](../../../outputs/edgevision-pocket/preflight/20261228T024326Z-x5-p1b004/summary.json) 三门禁全过：`none` **17/17**（`5.72 s`）、`address` **17/17**（`147.62 s`，`uart_worker` `60.01 s`，0 ASan/LSan 报错）、`thread` **17/17**（`7.82 s`）。

[串口运行手册](../P1_B_RUNBOOK.md) · [返回索引](INDEX.md)

## P1-C-001　俯仰指令、编码器与画面坐标的方向

**[SPEC] 观察**　固定台架上，俯仰正向和反向各点动 5 次。融合窗口在同一 `CLOCK_MONOTONIC` 时基上比较指令前后角度与固定画面特征。正向 +3.0°/s 时，姿态俯仰变化 +0.98° 至 +1.03°，相对（编码器）俯仰 −1.04° 至 −0.99°，特征 dy −3.103 至 −3.023 px。反向 −3.0°/s 时，三项分别为 −0.99° 至 −0.96°、+0.98° 至 +0.99°、+2.930 至 +3.055 px。画面 y 轴向下，特征在画面内与相机姿态分别记录。十个半程均为 `OBSERVED`。见 [方向表](../../../outputs/edgevision-pocket/P1/C/20261224T021128.399254Z-9mer8r3r/axis-map.csv)和 [对齐摘要](../../../outputs/edgevision-pocket/P1/C/20261224T021128.399254Z-9mer8r3r/alignment.json)。

**[NOTE] 回位证据**　相对角与姿态角在该装配下随同一指令呈相反符号，复现 P0-A-001 的方向线索。逐帧串口审计核对 400 帧俯仰非零指令，滚转、偏航各 0 帧。首对反向后的编码器中位数残差为 −0.045°，退出另有一对通过 CRC 校验的零速保持收发帧。留存原始收发、时间窗和派生位移。见 [串口审计](../../../outputs/edgevision-pocket/P1/C/20261224T021128.399254Z-9mer8r3r/serial-audit.json)。

**[?] 后续复测**　在同一安装方向与固件下补拍同步外部录像，标注台架物理正向和画面坐标，独立核对每次撤销后的停稳及回位。外部录像缺失，机械方向、物理限位与抗扰保持仍待核查。滚转、偏航以及保护、断连和重启的硬件验证仍待安排。灰度原图仅板端分析，保留 [归档与清理记录](../../../outputs/edgevision-pocket/P1/C/20261224T020654.540669Z-rretgzne/cleanup.log)。

## P1-C-002　静置期间部分画面无法匹配固定特征

**[BUG] 现象**　首次静置收到 250 帧，采集日志中取帧错误、格式无效、帧号间断和采样周期缺失均为 0。热身 11 帧后，239 帧仅 168 帧匹配有效。首个缺失为序号 118，单调时刻 590211577544 ns。序号 152–191 连续 40 帧缺失。派生表保留原序号、时间戳和 `valid=0`，位移为空。见 [采集日志](../../../outputs/edgevision-pocket/P1/C/20261224T021008.805260Z-k9q_l7cp/scene.log)、[逐帧位移](../../../outputs/edgevision-pocket/P1/C/20261224T021008.805260Z-k9q_l7cp/motion.csv)和 [匹配摘要](../../../outputs/edgevision-pocket/P1/C/20261224T021008.805260Z-k9q_l7cp/scene-summary.json)。

**[SPEC] 复测**　第二次静置同为 250 帧，热身后 239/239 帧有效，匹配缺失未复现。两次串口审计均无三轴非零指令。首尾共同窗口的姿态偏航变化分别为 −2.82°、−3.635°，相对偏航均为 +0.02°。第二次画面窗口中位数变化为 dx +0.029 px、dy −0.037 px。姿态变化来源继续沿 P1-B-003 跟踪。见 [首次对齐](../../../outputs/edgevision-pocket/P1/C/20261224T021008.805260Z-k9q_l7cp/alignment.json)、[第二次对齐](../../../outputs/edgevision-pocket/P1/C/20261224T021241.825287Z-_48htbjy/alignment.json)和 [第二次匹配摘要](../../../outputs/edgevision-pocket/P1/C/20261224T021241.825287Z-_48htbjy/scene-summary.json)。

**[?] 后续复测**　两次运行的采集器和匹配脚本哈希相同，串口脚本哈希不同。缺失原因待复现。用同一版本固定台架、照明与高对比参照物，同时记录曝光、模糊或遮挡等可观察条件。保持缺失标记并分别报告取帧与匹配覆盖率，另用同步外部录像核对静置窗口。板端灰度原图已随临时目录清理，现有复核以帧时间戳、位移、有效掩码和串口日志为限。见 [首次脚本哈希](../../../outputs/edgevision-pocket/P1/C/20261224T021008.805260Z-k9q_l7cp/bench.log)、[复测脚本哈希](../../../outputs/edgevision-pocket/P1/C/20261224T021241.825287Z-_48htbjy/bench.log)和 [清理记录](../../../outputs/edgevision-pocket/P1/C/20261224T020654.540669Z-rretgzne/cleanup.log)。
