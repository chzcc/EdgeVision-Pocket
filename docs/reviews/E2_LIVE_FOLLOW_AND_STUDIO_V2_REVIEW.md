# E2　EdgeVision Pocket Studio v2 评审单

**2026-12-28　待机↔实时一键启停、`VisualServo` 视觉伺服三态互锁与成果看板升级全部通过（`89/89` 单测、`L4-high` 5 项深层安全修复闭环、X5 实机 5 阶段 `STANDBY → LIVE → STOP → RE-START → STOP` 全过）。**

## 1. 新增能力

| 能力 | 实现位置 | 说明 |
|---|---|---|
| 一键待机↔实时启停（`--standby`） | `web/server.py`, `web/index.html`, `web/app.js` | 支持 `--mode x5|mock --standby`；待机时不占相机/串口，网页点击 **`开启实时画面`** 原子拉起（`OBSERVE` 零运动），失败全回滚；停止时先撤权→停录→关桥→放串口 |
| `VisualServo` 视觉伺服三态闭环 | `CMakeLists.txt`, `src/app/studio_bridge.cpp`, `web/gimbal_controller.py` | 链接 `pocket_servo`，使用标称内参（`nominal_imx415_fl28_640x360`, `nominal: true`）输出角误差与规划速度；`OBSERVE / ARMED / FOLLOW` 三态安全互锁，上限 `±6.0 °/s`，仅消费服务端新鲜规划速度，强制 `epoch` + 递增 `sequence` + `400 ms` 死人开关 + 编码器软限位 |
| 控制台与成果看板细节 | `web/index.html`, `web/styles.css`, `web/app.js`, `web/milestones_data.py` | HUD 眼线准星/锚点/误差箭头、60 点 FPS/BPU/角度 Sparkline、最近 6 张抓拍胶片条、录像计时与 `GET /api/recordings` 列表、快捷键条、**P0–P8 全 27 项可筛选矩阵** + **4 题工程取舍/面试追问手风琴** |

## 2. `L4-high` 只读审计与 5 项闭环修复

1. **X5 重复启停 `lifecycle.csv` 冲突**：改为每次 `start_live()` 分配独立 `session-<N>` 运行目录，并强制 `≥ 1.0 s` 复启冷却（已在 X5 实机 Phase 4 复启验证通过）。
2. **阻塞串口读越过死人开关 deadline**：为 `SerialPort.read()` 增加 `read_budget_s`，活动运动时将读超时钳制在剩余 deadline 内。
3. **换人时残留旧 `FOLLOW` 授权**：`cancel_follow(stamp)` 无论当前是否处于 `FOLLOW` 均更新 `follow_barrier_ns`；`POST /api/gimbal/follow` 在 `subject_lock` 下校验 `stamp > subject_barrier`。
4. **软限位撤权延迟到下一 tick**：收到串口反馈帧后立即检查 `mtr_yaw`/`mtr_pitch` 越界与外向速度，瞬时撤权并唤醒归零。
5. **停机错误显式透传**：`Bridge.close()` 返回退出码，`stop_live()` 在确保释放资源后返回 `clean_shutdown` 与 `stop_error`。

## 3. 验证结果

| 项目 | 实测结果 | 证据 |
|---|---|---|
| 文档与链路校验 | `local_links: 666`, `acceptance_ids: 27`, `errors: []` | `scripts/pocket_workflow.py check` |
| Python 单测 | **`89/89`**（`78 OK`, `11 skipped`，含 `37` 项 Studio 测试） | `tests/test_studio_server.py` |
| JS 语法检查 | `node --check web/app.js` 零错误 | Codex L3-high 汇报 |
| X5 Release 编译 | `pocket_studio_bridge` `359K`（已链接 `libpocket_servo.a` + `libjpeg`） | `CMakeLists.txt` |
| X5 5 阶段实机冒烟（只读 `OBSERVE`） | P1 `STANDBY`（`/dev/ttyS1` FREE, `jog/follow → 403`）；P2 `LIVE #1`（`30.37 FPS`, `bpu_ms=9.92`, `FrameLease 306/306`, `servo.nominal=true`, `valid_ratio=0.9980`, `p95=10.25 ms`, `JPEG 33,285 B`, `nonzero_cmds=0`, `jog/follow → 403`, `matrix=27`）；P3 `STOP #1`（`clean_shutdown=true`, FREE）；P4 `RE-START #2`（`30.87 FPS`, `valid_ratio=0.9950`, `nonzero_cmds=0`）；P5 `STOP #2`（`clean_shutdown=true`, FREE） | [smoke_e2.json](../../../outputs/edgevision-pocket/E2/20261228T073708Z-studio-v2-smoke/smoke_e2.json) · [server.log](../../../outputs/edgevision-pocket/E2/20261228T073708Z-studio-v2-smoke/server.log) |
| X5 清理与 SSH 还原 | `TTYS1:FREE`, `RESIDUAL:0`, `CAM_SERVICE:active`, `TMP_AVAIL_MIB:6976`, 基线 SSH SHA-256 精确还原 | 本次复测终端输出 |

> 注：X5 冒烟脚本中一条键名断言写为 `"interview"` 而实际字段为 `"questions"`（已本地核验 `len(MILESTONES["questions"]) == 4`），全部 5 阶段硬件行为与 `assert` 均通过且 `SERVER_EXIT_RC=0`。

## 4. 启动方式（推荐 `--standby` 一键开启）

- **离线 Mock 演示（Windows / Linux 零依赖）**：
  ```text
  python -B web/server.py --mode mock --standby --port 8080
  ```
- **RDK X5 实机待机模式（打开网页后点击“开启实时画面”）**：
  ```text
  # X5 端
  python3 -u web/server.py --mode x5 --standby --port 8080 --bridge ./build/pocket_studio_bridge --record-dir ./records
  # 电脑端
  ssh -L 8080:127.0.0.1:8080 sunrise@192.168.1.130
  ```
  浏览器打开 `http://localhost:8080/`。

> 安全边界：本轮 X5 冒烟全程保持 `OBSERVE`（`nonzero_cmds=0`）；实机 `FOLLOW` 闭环已通过离线单测与安全审计，**首次在真实台架解锁跟拍前请确保净空、有人值守并可随时断电**。

[返回路线图](../ROADMAP.md) · [E2 工单](../workorders/E2_LIVE_FOLLOW_AND_STUDIO_V2.md) · [E1 评审](E1_POCKET_STUDIO_REVIEW.md)
