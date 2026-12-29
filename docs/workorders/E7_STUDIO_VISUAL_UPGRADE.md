# E7 工单：Live Studio v4（Cinema Instrument Edition）高级感与渲染升级

**目标**：在不修改后端 API、不破坏安全联锁与严格 CSP 的前提下，与 Codex 协作将 `web/`（Live Studio 实时控制台与阶段成果看板）全面升级为 **哑光黑曜石电影监视器风格（Cinema Instrument Edition）**，显著提升画面渲染精度、仪表盘质感、状态可读性与桌面/移动端布局完成度。

## 严格边界与红线

1. **仅允许修改**：`web/index.html`、`web/styles.css`、`web/app.js`。
2. **严禁修改**：`web/server.py`、`web/gimbal_controller.py`、`web/milestones_data.py`、`tests/test_studio_server.py`、`docs/site/**`、`docs/EdgeVision-Pocket-Phase0/**`、`scripts/pocket_workflow.py`、`tests/test_pocket_workflow.py`、`EdgeVision-RK/**`、`先飞云台/**`、`src/**`、`configs/hardware/hardware.yaml`。
3. **禁止在 Windows 沙盒中搜索编译器、Docker 或 SSH**。所有测试与浏览器视觉验收由 Antigravity 主会话负责。
4. **严格 CSP 零违规**（`web/server.py` 强制 `default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; object-src 'none'`）：
   - 严禁外部 CDN 字体、脚本、图片或链接（100% 离线可用）；
   - 严禁内联 `<style>` 标签、HTML `style="..."` 属性及 JS `element.style.*` 写入；所有动态状态仅通过 `classList`、`data-*` 属性、Canvas 2D 与 SVG 属性驱动。
5. **安全联锁与 DOM 契约 100% 兼容**：
   - 保留全部现有 DOM ID、ARIA 角色与文本契约（含 `EdgeVision Pocket Studio` 标题）；
   - 保留全部快捷键（`Esc`/`Space` 急停、`F` 180° 翻转、`S` 抓拍、`R` 回中、方向键点动）、`blur`/`pagehide`/`visibilitychange` 自动撤权、`epoch`/`sequence` 校验、400 ms 死人开关与 `#hud` 180° 点击选人坐标映射。

---

## 任务 1：哑光黑曜石电影监视器视觉体系（`web/styles.css`）

1. **色彩与材质 tokens**：
   - 深黑曜石画布 `--base: #090c10`，带极克制的径向暗室环境光；
   - 精密机加工暗铝面板 `--panel: #11161d` / `--surface: #161c25`，顶部 1 px 高光倒角 `inset 0 1px 0 rgba(255,255,255,0.05)` 与柔和投影，细线边框 `--line: rgba(148,163,184,0.16)`；
   - 荧光光学薄荷绿 `--green: #b8f280`（主强调/锁定态）、精密青 `--cyan: #68dce8`（候选框/次曲线）、电影指示灯红 `--red: #ff5a65`（仅限 `REC`、`E-STOP`、限位告警）、琥珀 `--amber: #f2b866`（`ARMED` 解锁警戒/软限位过渡区）；
   - 文字对比度保持 `>= 4.5:1`，主文字 `--ink: #edf1f5`，次文字 `--muted: #93a1b0`。
2. **排版与顶栏**：
   - 两套字体栈：几何无衬线 + `font-variant-numeric: tabular-nums` 等宽数字；
   - `56px` 紧凑吸顶毛玻璃顶栏（`backdrop-filter: blur(14px)`），清晰 tab 指示线与精简状态胶囊；
   - 主控制台桌面端比例升级为 `minmax(0, 2.5fr) minmax(320px, 1fr)`，突出 16:9 监视器主导层级。
3. **云台安全态显式信号**：
   - 在 `showTelemetry()` / `syncGimbal()` 中为 `.panel.gimbal` 同步设置 `dataset.gimbalState = state`（`OBSERVE` / `ARMED` / `FOLLOW` / `RECENTERING`）；
   - `ARMED` 时顶部边框与徽章呈现克制的琥珀色警示光晕，`FOLLOW` 时呈现薄荷绿锁定态光晕，`OBSERVE` 保持冷静中性；让解锁状态一目了然。

---

## 任务 2：HiDPI 电影监视器与 Canvas 2D 渲染全面升级（`web/index.html`、`web/app.js`）

1. **统一 HiDPI 画布辅助函数 `fitCanvas(canvas, logicalW, logicalH)`**：
   - 按 `dpr = Math.min(window.devicePixelRatio || 1, 2)` 设定 backing buffer 像素宽高（仅在尺寸或 dpr 变化时重新赋值，避免每帧清空重分配导致闪烁或开销）；
   - 通过 `ctx.setTransform(dpr, 0, 0, dpr, 0, 0)` 保持 `#scene`、`#hud` 逻辑坐标系严格为 `640×360`，确保所有点击命中与 180° 翻转映射 100% 精确；
   - 同步应用到 `#gimbal-dial`、`#perf-spark`、`#axis-spark`（`sparkline` 按实际 CSS 显示宽度匹配逻辑宽度以避免拉伸模糊）。
2. **构图参考开关**：
   - 在监视器 `.panel-bar` 的 `180° 翻转` 旁新增 `<label class="toggle"><input type="checkbox" id="guides" checked> 构图参考</label>`（仅控制参考线绘制，默认勾选）。
3. **专业电影级 HUD（`#hud`）**：
   - `#guides` 勾选时绘制极淡的三分法网格与 5% 安全框四角短标尺；
   - 校准眼线参考线（`y = 0.35`）带中心光学准星、两侧刻度与精简等宽标签；
   - 将普通 `strokeRect` 替换为电影 **L 型四角追踪括号（corner brackets）**：
     - 候选目标：精密青 `#68dce8` 四角括号 + 极淡内部填充；
     - 锁定主角：双层薄荷绿 `#b8f280` 发光括号（`shadowBlur = 10`）+ 暗玻璃微标签（`#ID · 95%`）；
     - 锚点准星环 + 平滑伺服误差向量箭头（从 `(0.50, 0.35)` 指向主角锚点）。
   - 毛玻璃叠加胶囊（`backdrop-filter: blur(10px)`）：`#view-mode` 前加小型呼吸灯圆点（CSS `::before`），`#rec-clock` 加闪烁红点（尊重 `prefers-reduced-motion`）。
4. **暗室影视棚级 `mockScene()`**：
   - 用具有景深与光影层次的影视测试棚替换平涂色块：
     - 弧形背景幕布径向渐变 + 顶部柔光体积光锥；
     - 透视地面网格与距离标记（`1m` / `2m` / `3m`）及地面微弱反光；
     - 受 `mtr_yaw` / `mtr_pitch` 驱动的细腻微视差（clamped 安全范围内，不影响 `#hud` 真实框坐标）；
     - 左侧精密测试标板（灰度梯尺/斜线靶标）与右侧暗色声学吸音板及暖色轮廓灯；
     - 自然比例的主持人剪影人物（方向光渐变、肩膀轮廓高光、 grounded 接触阴影、面部极简光影），并加柔和光学暗角 vignette。
5. **待机覆盖层（`#standby-card`）升级**：
   - 深色毛玻璃质感待机屏，内置纯线条 SVG 光圈/云台徽标（纯 CSS 类控制，零内联 `style`），简洁引导文案与高质感 `#standby-start` 主按钮。

---

## 任务 3：三轴姿态与偏航软限位综合仪表（`web/index.html`、`web/styles.css`、`web/app.js`）

1. 在 `.gimbal-body` 顶部新增 `<canvas id="gimbal-dial" width="280" height="124" aria-label="三轴姿态与偏航软限位仪表"></canvas>`：
   - 左侧：**人工地平仪（Artificial Horizon）**——天空/地面平滑渐变、随 `cam_roll` 旋转的横滚刻度环与地平线、随 `cam_pitch` 垂直平移的俯仰梯尺、中心固定机位基准符号；
   - 右侧：**偏航编码器弧形仪表（`−25° .. 0° .. +25°`）**——安全薄荷绿弧段、`±22°..±25°` 琥珀警戒段、两端红色软限位刻度、随 `mtr_yaw` 摆动的发光指针及中央等宽数值；无遥测时呈冷静待机态。
2. 保留 `<meter id="yaw-limit">` 与 `<meter id="pitch-limit">` 并精细化样式为分段感精密滑槽；`.dpad` 升级为 CNC 金属质感环形方向盘（悬停/按下发光反馈）；优化 `.arm-actions` 按钮层级（解锁/撤权、回中、视觉跟拍区分清晰）。

---

## 任务 4：遥测条与渐变面积 Sparkline（`web/index.html`、`web/styles.css`、`web/app.js`）

1. `.telemetry` 瓷砖增加细线网格质感、清晰键名/数值层级与微妙悬停高亮。
2. 在 `#perf-spark` 与 `#axis-spark` 的 `<figcaption>` 中增加右侧实时数值徽章 `<span class="spark-live" id="perf-live">—</span>` 与 `<span class="spark-live" id="axis-live">—</span>`。
3. `sparkline()` 升级为 HiDPI 渐变面积填充曲线（`createLinearGradient`）、虚线水平参考线与最新采样点发光圆点，空样本区间保持断线不误连。

---

## 任务 5：Stage Showcase 成果看板质感升级（`web/styles.css`、`web/app.js`）

1. 移除 `.milestone:last-child { grid-column: 1 / -1; }`，使 7 张里程碑卡片在桌面端采用均衡网格（`repeat(auto-fit, minmax(290px, 1fr))`）无孤立拉通缺口。
2. `chart()` SVG 30 分钟长稳曲线（`SoC 温度`、`进程 RSS`、`文件描述符`）升级为：
   - `<defs><linearGradient>` 半透明渐变填充面积；
   - 虚线网格线、起点/峰值/末值关键圆点标记；
   - `<figcaption>` 右侧显示简洁范围/末值摘要（如 `57.3 → 82.5 °C`）。
3. P0–P8 验收矩阵的“结论”列前加入克制语义状态标签（`.badge-hw` 实机、`.badge-off` 离线/仿真、`.badge-pend` 待测/阻塞，依据 `entry.filters` 渲染，零多余装饰）。
4. 工程追问 `<details>` 手风琴与 `.boundaries` 边界卡片微调间距、圆角与展开指示符。
5. 全视口响应式适配（`1440px`、`1024px`、`768px`、`390px`）零横向溢出；尊重 `prefers-reduced-motion: reduce`。

---

## 完成标准

- 仅修改 `web/index.html`、`web/styles.css`、`web/app.js`。
- 零 inline `style` / `<style>` / `element.style.*` / 外部 CDN 资源。
- 全部现有 ID、快捷键、安全撤权与 `180°` 点击映射保持不变。
- 输出简明修改清单与每项 CSP/安全核查说明，供 Antigravity 执行 `L4-high` 审计、`unittest` 及真实浏览器桌面/移动端截图验收。
