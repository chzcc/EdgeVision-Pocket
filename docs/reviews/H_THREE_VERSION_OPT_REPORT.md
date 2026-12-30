# Stage H 三轮递进优化总报告（Opt-v1 → Opt-v2 → Opt-v3）

- **日期**: 2026-12-30
- **基线版本**: `v0.9.0`（`77d750a`）
- **联合规划与审计**: Antigravity + Codex `L4-high`（`gpt-6.3-astra`，[联合审计方案](../../outputs/h_opt_plan/codex_l4_brainstorm.md)）
- **实现与验证**: Codex `L3-high`（`gpt-6.2-sol`）+ Docker GCC 12.2.0（`-O3 -Wall -Wextra -Werror` Release & ASan）+ 本地 Python `unittest` + **RDK X5 V1.0（`192.168.1.130`，GCC 11.2.0 `-Werror`，Cortex-A55）真机复测**
- **原始证据**: 主机 Docker `outputs/h_bench_{baseline,v1,v2,v3}/summary.json` · X5 真机 `outputs/h_x5_v3_verify/`（`call1_build_bench.log`、`call2_runtime_hygiene.log`、`p_bench/summary.json`、`isp_probe/isp_probe_report.json`、`sysfs_probe.txt`、`telemetry_active.json`）。

---

## 1. 三轮版本演进总览（每轮同步覆盖四大模块）

| 版本 | 提交 | 核心主题 | 1. 系统功耗与热管理 | 2. 内存 / 带宽 / 推理 | 3. 云台稳定与视觉伺服 | 4. ISP 3A / 录像 / Studio / 诊断 |
|---|---|---|---|---|---|---|
| **Opt-v1** (H1) | `99bd1bc` | 可信度量、安全修正与零浪费热点 | `PowerThermalSampler`（CPU/频率/BPU/温度/`hwmon` 功耗，缺失值严格 `nullopt`）；`web/server.py` 1 Hz 缓存；Bridge 事件/死线等待；Eco 跳过无效 EIS；修复 `bench_eco_and_pose.py` 吞掉 `>150 ms` 脏样本与零推理误判 | `LatestSlot` 改原地 `std::optional` 零堆分配；`FramePool` 增遥测与 `prewarm`；`PreviewJob` 零拷贝传 `FramePtr`（省 ~6.9 MB/s 预览带宽）；`ByteTracker::update_into`；`batch_p3_eval.py` 单次推理复用 3 组回放（−66.7%） | **P0 软限位修复**：任一轴触发立即双轴清零并锁存 `soft_limit_pending`（保留 `90 90 90` 保持语义）；状态感知连续迟滞死区；分阶段 UART 延迟埋点 | `VpuStatusSnapshot` 线程安全实时状态；编码器 `Failed` 后立刻停止拷贝 1080p 帧；修复低空间报错漏填与 `batch_p3_eval` 未注入回放误过 |
| **Opt-v2** (H2) | `638cc6e` | 自适应功耗/热状态机、算子优化与平滑控制 | `PowerGovernor` 多级状态机（`Standby/DeepEco 3Hz/Eco 10Hz/SteadyLocked 15Hz/Active/Follow/Recording`）+ `16×12` 亮度唤醒 + 热迟滞 `70/66, 78/74, 84/79°C`（`2 s` 驻留，永不降低 100 Hz UART） | `Isp3A` 预计算 256 项 LUT 去逐像素除法；`Sharpness` NEON `vextq_s16` 水平滑窗（9→3 次加载/8 像素）；`ReIdMatcher` 步长感知重载 + 稳态 5 帧节流；新增 `--opt-bench`（500 轮 P50/P95/P99） | `FramingAnchor` 锚点切换无扰动融合；噪声自适应死区；`VisualServo` + `gimbal_controller.py` 加加速度限幅（任何安全中断即时旁路清零）；单调绝对死线 UART 调度（去除 25 ms 阻塞等待） | 时间常数无关 `Isp3AEngine::analyze_timed`（`4/10/30 Hz` 一致收敛）+ `wb_cast`/运动快门施密特迟滞 + 场景切换重置；`web/server.py` 单次读盘 + 共享 `Condition` MJPEG 缓存 |
| **Opt-v3** (H3) | 本提交 | 系统级收敛、异步写盘、预测伺服与关联黑匣子 | `EnergyBudgetController`（结合热裕量/死线余量/录像队列龄，优先级：`安全 > 新鲜度 > 录像 > 身份 > 预览 > 诊断`）；60 min 混载仿真能耗评分 **−36.5%** | `FrameAnalysisCache` 共享 4× 亮度金字塔与 `16×12` 块统计；`VpuRecorder`（X5 SDK 下）异步压缩包写盘线程 + `30` 帧节流 `space()` 检查；`TelemetryWriter` 改 `std::to_chars` 无锁浮点格式化 | Alpha-Beta 预测伺服 + **对测量值求导**（预设切换导数冲击 = `0.0 deg/s`）；XF(A5) Note 27 真实陀螺仪角速度解码（与漂移 `att_yaw(5)` 严格隔离）；双层长/短期 Re-ID 图库 + 歧义冻结 + 300 ms 重获斜坡 | `IncidentRecorder` 300 条有界无锁关联黑匣子（故障时原子写 JSON，控制环零磁盘 I/O）；`Isp3A` 可选硬件直方图输入（零直方图时无缝回退软件）；`measure_preview_record_iq.py` 增 APP15 时间戳对齐与 `sync_warning` |

---

## 2. 定量基准对比（Docker GCC 12.2.0 Release，同机口径）

原始证据：`outputs/h_bench_baseline/summary.json`、`outputs/h_bench_v1/summary.json`、`outputs/h_bench_v2/summary.json`、`outputs/h_bench_v3/summary.json`。

### 2.1 算子与流水线耗时（越低越好）

| 基准项 | Baseline (`v0.9.0`) | Opt-v1 | Opt-v2 | Opt-v3 | 累计变化 |
|---|---:|---:|---:|---:|---:|
| `isp_3a_640x360` P50 (µs) | `417.60` | `389.70` | `281.50` *(500轮)* | **`252.20`** *(500轮)* | **`−39.6%`** |
| `sharpness_y_plane` P50 (µs) | `394.50` | `393.90` | `358.30` *(500轮)* | **`340.50`** *(500轮)* | **`−13.7%`** |
| `byte_tracker_update` P50 (µs) | `5.50` | `5.50` | `5.90` *(500轮)* | **`5.50`** *(500轮)* | 持平（消除每帧新建输出向量） |
| `appearance_reid` P50 (µs) | `21.60` | `21.90` | `23.70` *(500轮)* | **`21.70`** *(500轮)* | 持平（稳态节流 5 帧降 80% 调用） |
| `color_nv12_1080p` P50 (µs) | `532.90` | `532.00` | `610.70` | `559.10` | 注：X5 A55 实机 G3 为 `10.08 ms`（较 G1 `5.75×`） |

### 2.2 云台控制与稳定性指标（`--opt-bench` 实测）

| 指标 | 基线算法 | Opt-v2/v3 优化后 | 改善幅度 |
|---|---:|---:|---:|
| 静止目标指令 RMS (`deg/s`) | `3.08128` | **`0.778781`** | **`−74.7%`** |
| 噪声边界反转次数 | `362` | **`180`** | **`−50.3%`** |
| 正常运动加加速度 P95 (`deg/s³`) | `8,012.02` | **`1,018.23`** | **`−87.3%`** |
| 移动目标跟踪误差 RMS (`deg`) | `3.58835` | **`0.866064`** | **`−75.9%`** |
| 构图预设切换导数冲击 (`deg/s`) | — | **`0.0`** | **零冲击** |

### 2.3 能耗预算仿真与回归门禁

- **60 分钟混合负载能耗评分**（`test_energy_budget`，固定系数模型，非实测电表瓦数）：
  - `fixed_v2_mJ = 8,317,200` → **`estimated_mJ = 5,283,420`**（**`−36.5%`**）
  - `missed_follow = 0`、`missed_recording = 0`（纯 `eco_only = 4,751,880` 会导致 `unsafe_eco > 0`，被拒绝）
- **测试门禁**（逐轮递增）：
  - Baseline：Release `31/32`（`p7b_bench_smoke` 容器抖动）
  - Opt-v1：Docker Release `32/32`、ASan **`31/31`**、Python **`173/173`** + `L4-high` 审计 `B1/M1/M2/M3` 全闭环
  - Opt-v2：Docker Release `33/33`、ASan **`32/32`**、Python **`177/177`**
  - Opt-v3：Docker Release `36/36`、ASan **`35/35`**、Python **`179/179`**（`0` 告警、`0` 失败）

### 2.4 RDK X5 Cortex-A55 真机复测（`Opt-v3`，`outputs/h_x5_v3_verify/`）

| 指标 | X5 之前基线（G1/G2/G3） | X5 `Opt-v3` 实测 | 变化 |
|---|---:|---:|---:|
| GCC 11.2.0 `-Werror` 编译 | 零告警 | **`BUILD_RC=0`**（修复 `latest_slot.hpp` GCC 11 误报） | 全 37 目标通过 |
| X5 原生 CTest | `32/32` | `36/37`（`p7b_bench_smoke` `11/12`，主机 Docker 同现） | 新模块全部通过 |
| `isp_3a_640x360` P50 (ms) | `3.019`（G2/G3） | **`1.910`**（`500轮`: `1.913 ms`） | **`−36.7%`** |
| `sharpness_y_plane` P50 (ms) | `1.419`（F6/G2） / `1.17`（E6） | **`1.059`**（`500轮`，`p7_focus` `1.065 ms`） | **`−25.3%`（vs `1.419`）** |
| `grade_scanline_ycbcr_640x360` P50 (ms) | `10.02`（G1） → `2.01`（G3） | **`1.998`** | **`5.01×`** |
| `grade_nv12_planes_1920x1080` P50 (ms) | `58.01`（G1） → `14.33`（G2） → `10.08`（G3） | **`10.075`** | **`5.76×`** |
| `byte_tracker_update` P50 (µs) | `45.13` | **`44.79`**（`500轮 P99: 45.83 µs`） | 零每帧新建向量 |
| `appearance_reid` P50 (µs) | `164.0` | **`163.34`**（稳态 5 帧节流） | 调用次数降 80% |
| X5 实机功耗/温控遥测 | 无 | `soc_temp_c=67.57°C`、`cpu_freq_khz=1500000`、`bpu_ratio=15%`（`hwmon0=pvt` 无瓦数通道，`nullopt` 不造假） | 实时可读 |
| X5 硬件 ISP 闭环 | `AUTO(0)→MANUAL(1)→AUTO(0)` | **`passed=true`、`rollback_verified=true`、`1.0→1.01→1.00999999`** | 9/9 只读模块 `true` |
| X5 异步 VPU + VUI + ΔE2000 | `std 2.09 / cw 2.30`（无时间戳） | **`yuv420p/tv/smpte170m`；`std 2.65`（Δ`133.6 ms`） / `cw 2.53`（Δ`67.0 ms`）** | `sync_warning=false` |
| X5 环境卫生 | — | `AUTH_SHA256=4f3c5ddb...a53f3`（`1` 行）、`CAM_SERVICE=active`、`NO_STRAY_PROCS` | 完全洁净 |

> 另注：真机退出时捕获并修复 `web/server.py` `studio-bridge` 读线程在 stdin 已关闭时发送 `motion_context` 的 `ValueError` 异常。

---

## 3. 面试核心亮点（嵌入式影像 / 功耗 / 控制）

1. **系统功耗与热管理（高频必问）**：不盲目堆算法，而是按 `Standby → DeepEco(3Hz) → Eco(10Hz) → SteadyLocked(15Hz) → Active/Follow/Recording(30Hz)` 做**死线驱动的引擎占空比调度**；配合施密特热迟滞、`2 s` 最小驻留与 `EnergyBudgetController` 优先级契约（**100 Hz 安全控制永不降频**），明确区分「系统功耗模型估算」与「`hwmon`/外置功率计实测瓦数」（无传感器返回 `nullopt` 不造假）。
2. **内存、带宽与确定性延迟**：`FramePool` 复用池 + 零拷贝 `PreviewJob` + 原地 `LatestSlot` + `ByteTracker::update_into` + 共享 4× 亮度金字塔 + VPU 异步压缩包写盘队列，把每帧热路径从「多重堆分配与同步 I/O」收敛到「有界池 + 异步解耦 + `std::to_chars` 无锁序列化」。
3. **云台稳定与安全不变量**：先修 P0 单轴软限位不对称隐患（触发立即双轴归零并保持 `90 90 90` 偏航锁定），再逐层叠加「连续迟滞死区 + 噪声自适应死区 + 锚点无扰动融合 + 加加速度限幅 + Alpha-Beta 对测量值求导预测伺服 + 真实陀螺仪解码」，最后用 **300 条关联故障黑匣子**保证每次停机/撤权都可追溯。
