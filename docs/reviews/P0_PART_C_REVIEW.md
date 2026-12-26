# P0-C　双端构建与离线回放

**2026-12-23　工单最小构建通过，公共验收 BLOCKED。** [工单](../tasks/P0_HARDWARE.md)的两个 Release 入口已可用。[公共规则](../VALIDATION.md)要求的主机 TSan 常规运行失败，保留失败结论。主会话复核离线协作提交的 C++17 骨架和样本，并完成双端实测。

## 最终同版结果

| 环境 | Release | ASan + 泄漏检测 | 独立 TSan |
|---|---|---|---|
| [主机 Linux x86_64 容器](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/manifest.json)，G++ 12.2，CMake 3.25.1 | [7/7](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/none.log) | [7/7](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/address.log) | [0/7，退出 8](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/thread.log) |
| [X5 aarch64](../../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/manifest.json)，G++ 11.2，CMake 3.22.1 | [7/7](../../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/none.log) | [7/7](../../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/address.log) | [7/7](../../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/thread.log) |

[构建脚本](../../scripts/test_native.sh)保留编译器、CMake 参数、源码和样本 SHA-256、详细 CTest 与 CLI 退出码。两端仅回放普通文件，未给容器映射外设。X5 测试范围是同一离线程序，未覆盖 ISP 与真实控制线程并发。

## 行为复核

1. [单元测试](../../tests/test_replay.cpp)覆盖配置缺失、未知轴、标定不符、模拟输入及损坏样本。预检读取内存结构，[硬件登记表](../../configs/hardware/hardware.yaml)尚未接入运行时。工程中没有真实串口输出后端。
2. CLI 从[固定样本](../../tests/fixtures/uart-motion.log)读取 6 帧，来源为[历史点动日志](../../../outputs/x5-check/uart-motion.log)。首尾俯仰值 −21、−10，单位 0.01°。模拟时钟每步 10 ms，跨度 50 ms 仅用于确定性回放。
3. 观察态和缺配置场景的串口打开尝试与运动请求计数均为 0。X5 [打开文件跟踪](../../../outputs/edgevision-pocket/P0/C/20261223T075037.274417Z-1wpr5kru/open-audit.log)提供独立抽查。缺文件必须返回 2、标准输出为空且报错精确匹配，见[断言](../../tests/missing_file.cmake)。
4. 主机首轮 ASan 异常已在后两轮消失。历史 TSan [负例误绿](../../../outputs/edgevision-pocket/P0/C/20261223T065136.046762Z-lfv3_wq9/thread.log)由笼统的 WILL_FAIL 导致，已修正。主机新一轮 TSan 报 unexpected memory mapping，缺文件用例的进程崩溃也正确判失败。

## 主机 TSan 阻塞

[空 main 对照](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/tsan-control.log)在 5 次启动中有 4 次以相同映射错误退出 66。[环境记录](../../../outputs/edgevision-pocket/P0/C/20261223T065136.046762Z-lfv3_wq9/tsan-layout.log)显示 mmap_rnd_bits 为 32。容器不允许更改进程地址布局，未修改系统安全设置。现有证据支持运行时启动不兼容，不能据此排除其他程序错误。

[补充诊断](../../../outputs/edgevision-pocket/P0/C/20261223T065553.666687Z-fiv7e43g/tsan-diagnostic.log)仅对退出 66 且报特定映射错误的进程重试。共记录 48 次启动失败，7 项首次真正执行的结果符合预期。该诊断不计入上表。关闭 P0-C-002 需要在兼容的 Linux 主机工具链上无重试运行完整 thread 构建和 CTest，并保留完整日志。禁止通过放宽断言或忽略失败签收。

[复现步骤](../P0_RUNBOOK.md) · [调试记录](../debug/P0_DEBUG_LESSONS.md) · [实测表](../BENCHMARK_TEMPLATE.md)
