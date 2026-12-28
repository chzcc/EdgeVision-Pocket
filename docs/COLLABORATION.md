# 协作分工与省 Token 调度规范

> 与 [AGENTS.md](../AGENTS.md) 保持一致：Antigravity 负责架构规划与独立验收，Codex 按单实现并在授权后独占板端执行，固定统计一律交由 0-Token 本地脚本。

## 角色边界

| 角色 | 负责范围 | 禁止事项 |
| :--- | :--- | :--- |
| Antigravity 主会话 | `AGENTS.md`、`docs/ROADMAP.md`、`docs/workorders/*.md`、`docs/reviews/*.md`、风险拍板与原始证据复核 | 跳过原始 `git diff` / 日志审计直接签收 |
| Codex 执行器（经 `scripts/dispatch_codex.ps1`） | `src/**`、`tests/**`、`scripts/**`、`CMakeLists.txt`、`../outputs/edgevision-pocket/**` | 修改路线图/工单/评审单；未授权连接硬件或修改 `motion_authorized` |
| 本地脚本（0 Token） | 编译、CTest、日志切片（`scripts/pocket_workflow.py`）、CRC/帧序/分位数/CSV 汇总 | — |

## 5 档模型调度矩阵

| 层级 | `-Tier` | 模型 / 推理强度 | 适用任务 |
| :--- | :--- | :--- | :--- |
| L0 | 本地脚本 | 0 Token | 构建、测试、日志扫描切片、统计与校验 |
| L1 | `L1-low` / `L1-med` | `gpt-6.2-sol`（`low`；经 `codex-lb`，原 `gpt-6-luna` 当前 key 返回 403） | 脱敏日志摘要分类、格式整理、简单测试样例与文案初稿 |
| L2 | `L2-med` | `gpt-6.1-sol`（`medium`） | 常规样板封装、局部重构（备选档） |
| L3 | `L3-med` / `L3-high` | `gpt-6.2-sol`（`medium` / `high`） | 主力编码：`med` 做模块迁移/回放测试，`high` 做核心 C++/RAII/并发与板端定位 |
| L4 | `L4-med` / `L4-high` | `gpt-6.3-astra`（`medium` / `high`） | `med` 做跨模块架构评审，`high` 仅用于运动安全终审、竞态与两轮未解的 SDK 阻塞 |

## 六条省 Token 铁律

1. **显式传参**：统一通过 `scripts/dispatch_codex.ps1 -Tier ... -Mode readonly|execute` 派发，解决 PowerShell 5.1 UTF-8 管道乱码并防止默认误用高档模型；定向审查用 `-Mode readonly`（禁用扫描全仓的 `review`）。
2. **一单一点**：单份工单只限定 2–5 个目标文件与明确验收断言；禁止投喂整仓或无关旧仓库。
3. **先切片、后看病**：长日志先由 0-Token Python 脚本产出摘要和首个异常前后 20 行，模型按行号追原文，汇报 ≤ 200 字。
4. **会话隔离**：默认启用 `-Ephemeral`，仅针对同一问题的连续修补使用 `-ResumeLast`。
5. **先离线、后上板**：纯 C++ 逻辑先在离线容器通过 Release + ASan/LSan，再独占板卡运行。
6. **两轮熔断**：同一问题连续 2 轮返工未过立即收回主会话评估升档，禁止无限堆叠上下文。

[调试记录](DEBUG.md) · [学习站计划](site/PLAN.md) · [项目入口](../README.md)
