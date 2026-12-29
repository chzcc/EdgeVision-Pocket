# E7　Live Studio v4（Cinema Instrument Edition）视觉与渲染升级评审单

**2026-12-29　完成 `web/{index.html,styles.css,app.js}` 全面视觉与渲染升级（哑光黑曜石电影监视器风格、HiDPI 电影级 HUD 与暗室影视棚 `mockScene()`、三轴姿态与偏航弧形综合仪表、渐变面积 Sparkline 与 7 卡片均衡 Showcase 看板）；严格静态 CSP 审计零违规，Python `unittest` `90 tests, OK (skipped=11)`；真实浏览器桌面（`1440×900`）与移动端（`390×844`）四态视觉与溢出验收全通过（`0` 控制台错误、`0` CSP 违规、`0` 横向溢出）。**

> **协作说明**：本轮启动时 `codex-lb`（`127.0.0.1:2455`）上游返回 HTTP `503`（`No available accounts. Service is operating in degraded mode: all upstream accounts are unavailable`），故由 Antigravity 直接完成实施、静态安全自检与真实浏览器视觉验收。待 `codex-lb` 恢复后，可随时派发 Codex `L4-high` 对本次 commit 补做一次独立只读审计。

---

## 1. 核心视觉与渲染升级清单

| 板块 | 文件 | 升级内容 |
|---|---|---|
| 设计体系 | `web/styles.css` | 黑曜石画布（`#090c10`）+ 暗铝分层面板（顶部 1 px 高光倒角）+ 光学薄荷绿 `#b8f280` / 精密青 `#68dce8` / 琥珀警戒 `#f2b866` / 指示灯红 `#ff5a65`；`58px` 吸顶毛玻璃顶栏；云台安全态显式边框光晕（`ARMED` 琥珀、`FOLLOW` 薄荷绿、`RECENTERING` 青） |
| 监视器与 HUD | `web/index.html`、`web/app.js` | 统一 `fitCanvas(canvas, ctx, w, h)` HiDPI 渲染（`dpr ≤ 2` 逻辑坐标不变）；新增 `#guides` 构图参考开关；三分法网格 + 5% 安全框 + `EYE LINE 0.35` 中心光学准星；L 型电影四角追踪括号（锁定目标双层发光 + 暗玻璃标签 + 虚线伺服误差向量）；毛玻璃叠加状态胶囊与呼吸/闪烁 tally 灯（尊重 `prefers-reduced-motion`） |
| 暗室测试棚 `mockScene()` | `web/app.js` | 弧形背景幕布径向渐变 + 顶部体积光锥 + 声学吸音墙暖轮廓灯 + `IMX415 640×360` 光学测试标板 + 透视地面网格（`1m/2m/3m`）+ `mtr_yaw`/`mtr_pitch` 细腻微视差 + 带颈部/肩部轮廓高光与接触阴影的人物剪影 + 光学暗角 |
| 三轴综合仪表与控制盘 | `web/index.html`、`web/styles.css`、`web/app.js` | 新增 `#gimbal-dial`（左侧人工地平仪实时响应 `cam_roll`/`cam_pitch`，右侧偏航编码器弧形刻度盘 `−25°..+25°` 含安全/警戒/红线软限位与发光指针）；CNC 环形 `.dpad` 方向盘与分段滑槽样式 `<meter>` |
| 遥测与 Showcase | `web/styles.css`、`web/app.js` | HiDPI 渐变面积填充 Sparkline + 实时数值徽章（`#perf-live`/`#axis-live`）+ 端点发光圆点；移除 `.milestone:last-child` 孤立拉通使 7 张里程碑卡片均衡排列；30 min 长稳 SVG 图表升级 `<linearGradient>` 渐变面积、虚线网格、起止/峰值圆点与摘要胶囊；P0–P8 矩阵增加 `.badge-hw`/`.badge-off`/`.badge-pend` 语义标签与 `+ / −` 手风琴 |
| 待机屏 | `web/index.html`、`web/styles.css` | 深色毛玻璃待机覆盖层 + 纯 CSS 着色内联 SVG 光圈/云台徽标 + 单行居中引导文案（`max-width: 44ch`） |

---

## 2. CSP、安全契约与回归验证

| 检查项 | 结果 | 说明 |
|---|---|---|
| 静态 CSP 审计（`web/{index.html,styles.css,app.js}`） | **通过（0 违规）** | 零 `<style>`、零 `style=`、零 `.style.*`、零外部 `http(s)://` CDN URL（唯一 URL 字符串为 W3C SVG 命名空间 `http://www.w3.org/2000/svg`） |
| 后端与安全联锁 | **未修改** | `web/server.py`、`web/gimbal_controller.py`、`web/milestones_data.py` 与 `tests/test_studio_server.py` 零改动；保留全部 ID、快捷键、`blur`/`visibilitychange` 自动撤权、`epoch`/`sequence` 与 180° 点击映射 |
| Python 单元测试 | **`90 tests, OK (skipped=11)`** | 含 `tests/test_studio_server.py` 全部用例 |

---

## 3. 真实浏览器视觉验收（`http://127.0.0.1:8097/` mock 模式）

1. **桌面 `1440×900`**：
   - `LIVE` 锁定主角 `#7`：发光薄荷绿 L 型括号（`LOCKED #7 · 97%`）、候选框（`#12 · 89%`）、`DRY-RUN` 玻璃胶囊、虚线伺服误差向量、人工地平仪 + 偏航弧形仪表、CNC 方向盘及双路渐变 Sparkline 均渲染清晰。
   - `STANDBY` 待机态：SVG 光圈徽标与单行文案居中整齐，点击 `#standby-start` 正常恢复 `LIVE`。
   - `Stage Showcase`：7 张里程碑卡片、3 张渐变 SVG 长稳曲线、27 项 P0–P8 矩阵与 74 个语义徽章正常；`#acceptance-filter` 切至 `hardware` 与切回 `all` 正常。
2. **移动端 `390×844`**：
   - `#live` 与 `#showcase` 单列堆叠清晰，`html/body` 宽 `375 px`（扣 `15 px` 滚动条），面板宽 `351 px`，横向滚动零溢出；宽表限定在可横向滚动容器内。
3. **控制台与网络**：`0` JS 错误、`0` CSP 违规、`0` 失败请求（首轮 50 请求全 `200 OK`）。
4. **首轮目检微调并复验**：
   - 发现模拟人物头部与肩膀存在悬浮间隙 → 补齐颈部过渡并上移肩部比例；
   - 发现待机页文案末尾两字孤行换行 → 放宽 `.standby-card p` `max-width: 44ch`；
   - 硬刷新复验两张截图确认均已修复完美。

[返回路线图](../ROADMAP.md) · [E7 工单](../workorders/E7_STUDIO_VISUAL_UPGRADE.md)
