# EdgeVision Pocket 排障索引

按首次发现阶段归档，复发沿用编号。历史线索与本轮故障分开。表内链接面向本地开发，网站公开材料独立审核。

| 编号 | 问题 | 状态 | 下一次核查 | 教学状态 |
|---|---|---|---|---|
| [P0-A-001](P0_DEBUG_LESSONS.md) | 历史点动时俯仰姿态角与相对角变化方向相反 | 待定位，历史观察 | P1-C 同步核验方向 | 暂缓 |
| [P0-B-001](P0_DEBUG_LESSONS.md) | 存样张时帧号缺 2 和 502 | 调整后复测通过 | P2 连续负载复核 | 内部案例 |
| [P0-B-002](P0_DEBUG_LESSONS.md) | 零速请求期间偏航相对角跨度 68.57° | [相对回位通过](../reviews/P0_YAW_RETURN.md)，姿态变化待定位 | 同步外部参考 | 暂缓 |
| [P0-C-001](P0_DEBUG_LESSONS.md) | 主机 ASan 重复报错并产生超长日志 | 复测通过 | 构建回归保留输出上限 | 内部记录 |
| [P0-C-002](P0_DEBUG_LESSONS.md) | TSan 初始化失败被负例误判为通过 | 断言已修复，环境阻塞 | 无重试运行整套 CTest | 暂缓 |
| [P1-B-001](P1_DEBUG_LESSONS.md) | 进程启动失败后报缺少运行清单 | 测试器已修复，主机 TSan 未解决 | 保留退出码与原始字节 | 内部案例 |
| [P1-B-002](P1_DEBUG_LESSONS.md) | 取消与反馈超时的不同退出路径 | 受控注入通过 | P1-C 外部停稳证据 | 候审 |
| [P1-B-003](P1_DEBUG_LESSONS.md) | 姿态偏航跨界及持续变化 | 回绕算法已验证，航向变化待定位 | P1-C 固定参照同步录像 | 候审 |
| [P1-B-004](P1_DEBUG_LESSONS.md) | X5 ASan 伪终端测试退出超时（进程退出开销 ~5.45 s） | 已关闭（`fd8a1b7`，X5 三门禁 17/17） | — | 内部案例 |
| [P1-C-001](P1_DEBUG_LESSONS.md) | 俯仰指令、编码器与画面坐标的方向 | 台架双向各 5 次有一致观测，机械方向及停稳待核查 | 同步外部录像标注物理正向与撤销窗口 | 内部记录 |
| [P1-C-002](P1_DEBUG_LESSONS.md) | 静置期间部分画面无法匹配固定特征 | 首次 168/239，复测 239/239，原因待定位 | 固定版本和观察条件，同步核对匹配缺失 | 内部记录 |
| [P2-A-001](P2_DEBUG_LESSONS.md#p2-a-001) | SDK 释放接口返回 void，采集程序编译失败 | 修复后构建通过 | 按板端头文件核对返回类型 | 内部记录 |
| [P2-A-002](P2_DEBUG_LESSONS.md#p2-a-002) | VSE 未用通道 2 设置全零属性返回 −10 | 仅配置双路后短测通过 | 复核双路启停和归还计数 | 内部记录 |
| [P2-A-003](P2_DEBUG_LESSONS.md#p2-a-003) | 双路启动时各报一次 −43 | 新版定位到首帧前，等待约 41 ms | 核对 SDK 返回码定义 | 内部记录 |
| [P2-A-004](P2_DEBUG_LESSONS.md#p2-a-004) | 再次挂载相机返回 −217 | 2026-12-28 复现 `HB_CAM_SENSOR_POWERON_FAIL`，轮间等 1 s 后 12/12 通过 | C1 常驻管线规避频繁上下电 | 内部记录 |
| [P2-B-001](P2_DEBUG_LESSONS.md#p2-b-001) | 最后一次阻塞覆盖不足，初版重复归还字段无独立计数 | 增加窗口余量和 FrameLease 实测 | 复核十次窗口和逐帧释放 | 内部记录 |
| [P2-B-002](P2_DEBUG_LESSONS.md#p2-b-002) | 开流成功但 ISP 与 VSE 无输出 | 2026-12-28 补齐逆序 unbind/detach + 1 s 冷却后 12/12 通过（原卡死未复现） | C1 改常驻管线，持续观测 | 内部记录 |
| [P2-B-003](P2_DEBUG_LESSONS.md#p2-b-003) | 重启后早期 isp_init −10，驱动 −22 | 等待服务就绪并单独重启服务后恢复 | 核对 cam-service、两路有效帧与生命周期 | 内部记录 |
| [P2-A-005](P2_DEBUG_LESSONS.md#p2-a-005) | 两路同时倒置 | 旋转 180° 后实拍短测完成 | 绝对方向需以现场参照核对 | 内部记录 |
| [P2-B-004](P2_DEBUG_LESSONS.md#p2-b-004) | 暂停未恢复硬件 ISP | 独立 RAW 转换链路 10/10 | 硬件 ISP 单独跟踪 | 内部记录 |
| [P2-C-001](P2_DEBUG_LESSONS.md#p2-c-001) | NumPy 2.2.6 与旧 SDK 扩展 ABI 不兼容 | 使用系统 NumPy 1.26.4 推理通过 | 核对解释器和包版本 | 内部记录 |
| [P2-C-002](P2_DEBUG_LESSONS.md#p2-c-002) | 官方预处理结果的嵌套字典打印失败 | 参考推理与同图核对通过 | 按模型名和输入名检查张量 | 内部记录 |
| [TOOL-001](TOOL_DEBUG_LESSONS.md) | 同一时间戳导致第二次归档失败 | 已关闭，主机工具 | 固定时钟回归 | 内部案例 |
| [A3-UART-001](STAGE_AE_DEBUG_LESSONS.md#a3-uart-001xf-a5-偏航控制字节误用角度模式0x000x08导致点动无响应) | XF(A5) 偏航控制字节误用角度模式 `0x00/0x08` | 已关闭（`1d657c4`，偏航 10/10） | 外部录像待补 | 内部案例 |
| [E1-UART-001](STAGE_AE_DEBUG_LESSONS.md#e1-uart-001serialportread-8-ms-读超时短于-xf-a5-实际往返导致-valid_ratio0107) | `SerialPort.read()` `8 ms` 超时短于 XF(A5) RTT | 已关闭（`e74ceae`，复测 `99.89%`） | — | 内部案例 |
| [E2-LIFE-001](STAGE_AE_DEBUG_LESSONS.md#e2-life-001studio-standby--live-重复启停触发-lifecyclecsv-独占冲突) | Studio 重复启停触发 `lifecycle.csv` 独占冲突 | 已关闭（`d48bc90`，5 阶段冒烟过） | — | 内部案例 |
| [P7-B-FD-001](STAGE_AE_DEBUG_LESSONS.md#p7-b-fd-001hbdnnbpu-首次初始化惰性打开-7-个进程级单例句柄) | `hbDNN/BPU` 首次初始化惰性持有 7 个单例 FD | 已定位边界（R2/R3 `13→13`） | — | 内部记录 |
| [P7-PERF-001](STAGE_AE_DEBUG_LESSONS.md#p7-perf-001cortex-a55-cpu-与内存热点定位及-e3-ab-实测) | Cortex-A55 主线程/堆分配热点与 E3 A/B 实测 | 已关闭（主线程 `−37.5%`、RSS `−6.2%`） | — | 面试案例 |
| [E4-NEON-001](STAGE_AE_DEBUG_LESSONS.md#e4-neon-001arm64-neon-内联函数拼写错误与-schedutil-降频导致实况满速-postprocess_ms-差异) | NEON `vcgtq_f32` 修正与 `schedutil` `300 MHz` 实测解释 | 已关闭（`video_eval` `1.87–2.04 ms`） | — | 面试案例 |
| [E4-PROF-001](STAGE_AE_DEBUG_LESSONS.md#e4-prof-001record_bench-采样窗口踩到进程退出导致-cpu-记为-00) | `record_bench` 采样踩退出导致 CPU 误报 `0.0%` | 已修复并复测（`98.45%`） | — | 内部记录 |
| [E5-PERF-001](STAGE_AE_DEBUG_LESSONS.md#e5-perf-001horizonestimator-并发帧预算实测与-gcc-1112-stdoptional--o3-误报) | `HorizonEstimator` 并发帧预算与 GCC 11/12 `std::optional` 误报 | 已定位边界（控制 `248/248` 零超时） | 已在 E6 闭环 | 面试案例 |
| [E6-CACHE-001](STAGE_AE_DEBUG_LESSONS.md#e6-cache-001horizonestimator-列主序滑窗-l1d-抖动cam-service-前置与短窗-schedutil-降频) | 列主序滑窗 L1D 抖动、`cam-service` 前置与短窗 `schedutil` 降频 | 已关闭（`7.21→4.83 ms`、`−33.0%`） | 稳态 30 FPS 需看长窗口 | 面试案例 |
| [E6-GCC-001](STAGE_AE_DEBUG_LESSONS.md#e6-gcc-001清理-stdoptional-私有成员消除-gcc-1112-pr104982--werrormaybe-uninitialized) | 清理私有 `std::optional` 消除 GCC 11/12 `-Werror=maybe-uninitialized` | 已关闭（双端严格零抑制编译，`26/26`） | — | 内部案例 |

新条目按[记录规则](../DEBUG.md)编号，阶段笔记中保留原始相对路径。无新增事件时只在评审单注明。
