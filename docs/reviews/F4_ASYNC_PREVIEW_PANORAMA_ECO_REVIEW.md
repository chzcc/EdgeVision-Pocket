# F4 评审单：异步零抖动 `PreviewWorker`、Eco `4 Hz` JPEG 节流、受控全景/延时摇移与抗断连启动器

- **任务单**：[F4_ASYNC_PREVIEW_PANORAMA_ECO.md](../workorders/F4_ASYNC_PREVIEW_PANORAMA_ECO.md)
- **执行模型**：Codex `L3-high`（`gpt-6.2-sol high`）· **只读审计**：Codex `L4-high`（`gpt-6.3-astra high`）
- **状态**：代码、审计修复（1 BLOCKER + 4 MAJOR 闭环）、本地 **`119` 单测**、RDK X5 严格 `-Werror` 编译与异步 `PreviewWorker` 实机只读冒烟**全部通过**。

---

## 一、核心交付

1. **异步零抖动 `PreviewWorker` + Eco `4 Hz` JPEG 节流**（[studio_bridge.cpp](../../src/app/studio_bridge.cpp)）：
   - 将 JPEG 编码、`fs::rename` 与 EIS 裁剪彻底移出 `30 Hz` 视觉/遥测主循环；双槽预分配缓冲、最新帧覆盖（遥测暴露 `camera.preview_drops`），首帧同步发布确保 `Bridge.wait_ready()` 时 `live.jpg` 已就绪。
   - 空闲 `eco_10hz` 下同步将预览降频至 `250 ms`（`4 Hz`），唤醒后立即恢复 `100 ms`（`10 Hz`）；严格保留 B1 先 flush 遥测再提交稳态预览的规则。
2. **安全受控全景与延时摇移预设（`PRESET` 状态）**：
   - [gimbal_controller.py](../../web/gimbal_controller.py) 新增 `PRESET` 状态：仅限 `ARMED` + 匹配 `epoch` + 递增 `sequence` + `400 ms` 死人开关启动；航点严格限制在 **`±50°` Yaw / `±25°` Pitch**、最大速度 **`6.0 °/s`**、加速度 **`22 °/s²`**；急停/撤权/超限/串口故障瞬时归零。
   - 支持 **3 张全景**（`-30° / 0° / +30°`）、**5 张全景**（`-45° / -22.5° / 0° / +22.5° / +45°`）与 **延时摇移**（`±35°` 恒速定间隔抓拍）。
   - [server.py](../../web/server.py) 增加 `POST /api/gimbal/preset` 与后台抓拍队列（生成 `manifest.json` 与 `shot_NNN.jpg`），并新增 `instance_id` 供重连后前端自动重置 `epoch` 与运动意图。
3. **离线全景条带拼接工具**（[stitch_panorama.py](../../scripts/field/stitch_panorama.py)）：纯标准库校验清单、拦截路径穿越，可选 Pillow / OpenCV 拼接，支持 `--dry-run` 与原子落盘。
4. **抗抖动启动器**（[launch_studio.ps1](../../scripts/launch_studio.ps1)）：新增可选 `-AutoReconnect`（默认关闭），仅在 X5 模式且 SSH 退出码为 `255` 时有界退避重试（默认 `3 s × 5`）。

---

## 二、Codex `L4-high` 只读审计闭环

初审结论 **`FAIL`（`1 BLOCKER / 4 MAJOR / 3 MINOR`）**，已修复全部阻塞与高优先级项：
- **B1**（UART 写出前未复核时效）：在 [gimbal_controller.py](../../web/gimbal_controller.py) 新增 `_pre_write_valid()`，非零写出前重新读取单调时钟核验状态、`epoch`、反馈年龄、`deadline_ns`、`preset_run_deadline_ns`、漏 tick 及 `live_ready()`，任一失效立即撤权并写出零速帧（补齐回归测试 `test_pre_write_recheck_blocks_expired_nonzero_uart_write`）。
- **M1**（重连新服务 `epoch` 归零导致旧页面丢弃遥测）：在 [server.py](../../web/server.py) `status()`/`telemetry()` 增加 `instance_id`；[app.js](../../web/app.js) 检测 `instance_id` 变化时立即清理本地意图并重置 `view.epoch = -1`（补齐 `test_studio_instance_id_changes_across_instances`）。
- **M3**（停止实时画面丢弃队列中末张抓拍）：在 `stop_live()` 关闭桥接前增加有界（`<= 2.0 s`）排空循环，后台保存线程在排空期允许读取 `bridge.jpeg()`。
- **M4**（`force_publish` 绕过 `100 ms` 预览节流）：移除 `force_publish` 对 JPEG 间隔的绕过，保留立即遥测 flush。
- **待后续完善（N1–N2）**：M2 严格帧时间戳配对缓存、JPEG 内部编码缓冲完全池化、`PRESET` 心跳请求超时微调及拼接编码实图测试可在下一轮实机全景验收时补齐。

---

## 三、验证与 RDK X5 实机数据

| 验证项 | 结果 |
|---|---|
| 本地 Python 单测（`python -B -m unittest discover -s tests -p 'test_*.py' -v`） | **`119 tests OK (skipped=11)`**（`5.468s`） |
| X5 严格编译（`pocket_studio_bridge`，`-O3 -Wall -Wextra -Werror`） | **退出码 `0`（零警告）** |
| X5 在线 `PreviewWorker` 30 次 100 ms 只读采样（`OBSERVE`） | **`fresh = 30/30` · `ready = 30/30` · `valid_ratio = 1.0`** · **`frame_age_ms`: `30.3 / 36.55 / 69.8 ms`**（较同步发布 `82.0–233.3 ms` 峰值显著收紧）· **`preview_drops = 2`**（证实异步最新帧覆盖不阻塞主循环）· `30.10 FPS` · `bpu_ms = 21.20 ms` · `RSS = 18,340 KiB` · `FD = 76` · `64.49°C` · `p95_ms = 10.38 ms` · `nonzero_cmds = 0` · `clean_shutdown = true` |
| 安全与 SSH 基线 | `cam-service.service = active` · `/dev/ttyS1 = FREE` · `~/.ssh/authorized_keys` 单行基线 `4f3c5ddb...` |
