# P1-B　定时保持与撤销记录

**2026-12-23 实测，12 月 24 日归档。** 600 秒通信与模拟撤销达标。消毒器回归仍有失败，暂不整阶段签收。[时序交互图](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/timing.html) · [状态迁移表与复算方法](../P1_B_RUNBOOK.md)

| 检查 | 实测 |
|---|---|
| [每秒写完数](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/seconds.csv) | 全部 600 秒均为 100 帧，跳过周期 0 |
| [有效回包](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/uart-summary.json) | 60,000 / 60,000，排空未新增回包。原始 1,560,000 B 重算 CRC 错 0 |
| [发送间隔](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/worst-window.csv) | 59,999 个间隔，P50 10.000036 ms，P95 10.012087 ms，P99 10.070620 ms，最大 10.165161 ms，超过 20 ms 为 0 次 |
| [模拟撤销](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/scenarios.csv) | 取消、反馈超过 30 ms 或保护回报后新增非零命令均为 0。未在实机发非零指令 |
| [复核](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/cross-check.json) | 每帧与回位后末帧相同。相对偏航 +0.14° 至 +0.26°，姿态偏航解绕后变化 −114.25°，原因待查 |

两路离线协作分别负责授权判断和统计。主会话独占设备，完成集成、故障注入与复核。[发送表](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/tx.csv)、[接收表](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/rx.csv)、[原始接收流](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/rx.bin)、[运行记录](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/hold.log)及[清理检查](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/cleanup.log)已归档。序号独立，不据此推算 RTT。板端临时目录复查时已不存在。

最终主机 [Release](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/none.log)、[ASan](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/address.log) 均 13/13，[TSan](../../../outputs/edgevision-pocket/P1/B/20261223T082848.138821Z-k1kf3cu6/thread.log) 0/13。X5 扩展伪终端回归 [Release](../../../outputs/edgevision-pocket/P1/B/20261223T082905.965834Z-ugmk9kiv/none.log) 和 [TSan](../../../outputs/edgevision-pocket/P1/B/20261223T082905.965834Z-ugmk9kiv/thread.log) 各 13/13，[ASan](../../../outputs/edgevision-pocket/P1/B/20261223T082905.965834Z-ugmk9kiv/address.log) 12/13。故障边界见[排障记录](../debug/P1_DEBUG_LESSONS.md)。实机保持使用相同 C++ 源码，附[最初测试脚本](../../../outputs/edgevision-pocket/P1/B/20261223T082004.754395Z-46fnoh5q/test_worker.py)。
