# P1-A　协议与伪终端测试

**2026-12-23　离线功能验收通过，主机 TSan 仍阻塞公共签收。** 本轮没有启动实际 UART 驱动。两路离线协作分别整理[协议样本](../../tests/fixtures/xf-packets.tsv)和[编解码器](../../src/gimbal/codec.cpp)。主会话实现[会话处理](../../src/gimbal/session.hpp)、[测试](../../tests/pty/test_xf.cpp)、双端构建和结果复核。

| 环境 | Release | ASan + 泄漏检查 | TSan |
|---|---|---|---|
| [主机容器](../../../outputs/edgevision-pocket/P1/A/20261223T081021.071773Z-dzxx930h/manifest.json) | [11/11](../../../outputs/edgevision-pocket/P1/A/20261223T081021.071773Z-dzxx930h/none.log) | [11/11](../../../outputs/edgevision-pocket/P1/A/20261223T081021.071773Z-dzxx930h/address.log) | [2/11，退出 8](../../../outputs/edgevision-pocket/P1/A/20261223T081021.071773Z-dzxx930h/thread.log) |
| [X5](../../../outputs/edgevision-pocket/P1/A/20261223T081229.503085Z-huf7u809/manifest.json) | [11/11](../../../outputs/edgevision-pocket/P1/A/20261223T081229.503085Z-huf7u809/none.log) | [11/11](../../../outputs/edgevision-pocket/P1/A/20261223T081229.503085Z-huf7u809/address.log) | [11/11](../../../outputs/edgevision-pocket/P1/A/20261223T081229.503085Z-huf7u809/thread.log) |

每组 4 项新测试与 7 项原回归，构建日志内附 13 个文件的摘要和 PTY_TX、PTY_RX 原始十六进制。两端文件摘要逐个核对。X5 [临时目录已清理](../../../outputs/edgevision-pocket/P1/A/20261223T081229.503085Z-huf7u809/cleanup.log)。

- 厂商示例 2 条 TX 和 1 条 RX，加历史回包 16 条。逐字段核对，TX 重新编码与原字节相同。相机扩展区按 3 个原始 32 位字检查。
- 17 条回包各覆盖 25 个分割点，共 425 个。17 条连续粘包前注入噪声与重叠帧头。损坏 CRC 和半包截断引出 2 次校验错误，均在下一完整包恢复。坏包不刷新接收时间。
- 模拟手动命令一次发送，验证计数 7 → 0、等待匹配状态、心跳清命令、保留偏航回中位、断连撤销。回传协议没有请求序号，无法据此证明无迟到应答。
- Linux openpty 使用原始 115200 8N1，检验完整 40 B 发送和 26 B 回包。实际读空触发 EAGAIN。写侧人为限制为每次最多 7 B 并注入一次 EAGAIN。对端关闭后验证部分写失败，未向新会话续写。没有测物理波特率或真实电机响应。
- 主机 TSan 有 8 项映射失败和 1 项 simulation 段错误，保留 P0-C-002，段错误尚未归因。X5 ASan CTest 用时 60.06 s，Release 0.14 s，耗时差待查。

按[构建步骤](../P0_RUNBOOK.md)使用新目录运行，新增用例自动进入 CTest。下一步为 P1-B 定时与撤销的模拟验证。上板前重新核验机械条件、模式和[触发位连续性](P0_YAW_RETURN.md)。未执行 600 秒稳定性试验。
