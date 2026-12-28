# EdgeVision-Pocket 工程与协作契约

> 开工前阅读 [docs/ROADMAP.md](docs/ROADMAP.md)、[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 与当前工单 `docs/workorders/*.md`。

## 1. 硬件拓扑与运动安全红线

| 节点 / 组件 | 规格与接口 | 当前状态与边界 |
| :--- | :--- | :--- |
| 主板 | RDK X5 V1.0（Ubuntu 22.04.5，Linux 6.1.83 aarch64，7.25 GiB） | 离线开发期未上电，严禁私自发起 SSH / 硬件探测 |
| 相机 | IMX415-FL2.8（CSI0，I²C `0x1A`，sensor index `11`，4-lane RAW10 30fps） | P2 硬件 ISP 复启无帧（`P2-B-002`）待 `A1` 修复；RAW10 备用链路仅作对照 |
| 云台 | 先飞 C-20T 三轴（UART1 `/dev/ttyS1`，115200 8N1，XF(A5) V1.0.4，固件 `0x26`，立装） | P1-B 100 Hz 保持已验；P1-C 仅俯仰台架 10/10，偏航/软限位/外拍待 `A3` |

不可妥协的安全红线：
1. **单设备单写者**：同一时刻仅允许一个会话操作 X5 相机、`/dev/ttyS1` 或板端构建；绝不并行运行多个实机任务。
2. **默认观察与显式授权**：开机、断连重连、故障恢复后默认回到 `observing`，禁止自动恢复运动；所有非零意图必须绑定当前 `epoch` 与严格递增单调时间戳。
3. **XF(A5) V1.0.4 轴序与反馈**：
   - `Tx::value` 顺序为 `[roll(0), pitch(1), yaw(2)]`（单位 `0.1 deg/s`），视觉外环 `roll` 恒为 `0`；
   - `Rx::data` 顺序为 `rate[pitch(0), roll(1), yaw(2)]`、`att[roll(3), pitch(4), yaw(5)]`、`joint[pitch(6), roll(7), yaw(8)]`；
   - 软限位仅读 `joint_pitch(6)` 与 `joint_yaw(8)`，**严禁将姿态偏航 `att_yaw(5)` 直接用于闭环**（600s 实测漂移 `−114.25°`）；
   - **禁止把数组下标直接传入控制器**，必须使用具名结构与单位。
4. **急停与撤销**：命令 3 会关闭电机，仅作急停，不作日常保持；`cancel()`、观测过期、漏 tick、软限位触发和故障锁存**必须绕过加速度平滑立即输出 `{0, 0}`**。断通信不能推定物理停稳。
5. **隐私与凭据**：严禁提交私钥、隐私实拍样图、视频、二进制模型（`.hbm`/`.onnx`/`.rknn`/`.bin`）。

## 2. 角色分工与目录归属

- **Antigravity 主会话（架构 / 规划 / 评审 / 派发）**：
  - 负责 `AGENTS.md`、`docs/ROADMAP.md`、`docs/COLLABORATION.md`、`docs/workorders/*.md`、`docs/reviews/*.md` 与最终验收。
  - 逐项审查 `git status`、`git diff` 与原始日志证据，不轻信口头总结。
- **Codex 执行器（按工单实现 / 离线验证 / 授权后独占板端执行）**：
  - 负责 `src/**`、`tests/**`、`scripts/**`（除派发策略外）、`CMakeLists.txt` 及 `../outputs/edgevision-pocket/**`。
  - **禁止修改** `AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`（除非工单显式授权）。
- **文档兼容性说明**：`docs/tasks/P0..P8` 保留为明细检查清单以兼容 `scripts/pocket_workflow.py check`（严格要求 P0-A..P8-C 共 27 条验收 ID），所有新执行工单统一置于 `docs/workorders/`。

## 3. Codex 5 档省 Token 调度矩阵

统一通过 `scripts/dispatch_codex.ps1` 派发，严禁绕过分档直接默认高档模型：

| 层级 | `-Tier` | 模型 / 推理强度 | 严格适用场景 | 禁用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **L0** | 本地脚本 | 0 Token | 编译、CTest、日志切片（`pocket_workflow.py`）、CRC/帧序核对、分位数与 CSV 汇总 | — |
| **L1** | `L1-low` / `L1-med` | `gpt-6.2-sol` / `low`（经 `codex-lb`；原 `gpt-6-luna` 当前 key 返回 403） | 脱敏日志摘要分类、格式整理、简单边界样例与文案初稿 | 并发、SDK 排障、运动安全、架构决策 |
| **L2** | `L2-med` | `gpt-6.1-sol` / `medium` | 备选常规编码、样板封装、局部重构 | 复杂竞态与疑难驱动排障 |
| **L3（主力）** | `L3-med` / `L3-high` | `gpt-6.2-sol` / `medium` `high` | `med`：跟踪迁移、普通 CMake、回放单测；`high`：核心 C++、RAII、板端集成与首轮定位 | 纯文本整理与手工算统计 |
| **L4（尖兵）** | `L4-med` / `L4-high` | `gpt-6.3-astra` / `medium` `high` | `med`：跨模块架构评审；`high`：运动安全终审、竞态/死锁、两轮未解的 SDK 疑难阻塞 | 一切常规编码、跑批与总结 |

## 4. 六条省 Token 铁律

1. **显式传档**：每次派发必传 `-Tier` 与 `-Mode`；只读审查一律 `-Mode readonly`（禁用扫全仓未提交变更的 `review`）。
2. **一单一点**：每份工单限定 2–5 个目标文件与明确验收断言；禁止投喂整仓、旧仓库全量代码或万行原始日志。
3. **先切片再诊断**：长日志先用 0-Token Python 脚本给出统计 + 首个异常前后 20 行；Codex 汇报尽量控制在 200 字内并附证据路径。
4. **会话隔离**：独立任务默认 `-Ephemeral`（`dispatch_codex.ps1` 已默认启用）；仅同一问题连续修补才用 `-ResumeLast`。
5. **先离线后上板**：纯 C++ 模块先过离线 Release + ASan/LSan（及 X5 上电后的 TSan），再独占上板验证。
6. **两轮熔断**：同一问题连续 2 轮返工未过，立刻收回主会话并评估升档 `L4-high`，禁止无限追加上下文。

## 5. 构建与测试基线

- 自有 C++17 代码强制 `-Wall -Wextra -Werror`（`C++17`，禁用扩展）。
- 离线验证走 Docker `edgevision-pocket-host:p0`（`bash scripts/test_native.sh host none|address /tmp/build-*`）及 `python -B -m unittest discover -s tests -p 'test_*.py' -v`、`python -B scripts/pocket_workflow.py check`。
- Docker x86_64 宿主 TSan 因高 ASLR 已知阻塞（`P0-C-002`），离线门禁以 Release + ASan/LSan 为准；X5 上电后补跑板端 Release + ASan + TSan。
