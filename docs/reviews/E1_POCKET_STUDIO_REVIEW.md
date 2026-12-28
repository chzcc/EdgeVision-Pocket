# E1　EdgeVision Pocket Studio 评审单

**2026-12-28　零依赖实时控制台与阶段成果看板通过（离线 `74/74`、`L4-high` 7 项安全加固闭环、X5 实机只读 `OBSERVE` 冒烟通过）。**

## 1. 交付架构

| 组件 | 路径 | 职责 |
|---|---|---|
| 前端界面 | `web/index.html`, `web/styles.css`, `web/app.js` | 双标签零外链 Web UI：`实时控制台`（MJPEG/Canvas 预览、180° 翻转、HUD 框/眼线构图/点选主角、软限位标尺、两步解锁+死人开关+急停撤权、录像/抓拍）与 `阶段成果看板`（Stage A–D/P7-C 卡片、30 min 温控与 RSS/FD 曲线、RK3588→X5 对照、诚实边界） |
| HTTP 服务 | `web/server.py` | 标准库 `ThreadingHTTPServer`，仅绑定 `127.0.0.1`；含同源/`Sec-Fetch-Site` 检查与 JSON 异常收敛 |
| 云台控制器 | `web/gimbal_controller.py` | Mock 与真 `/dev/ttyS1` 100 Hz XF(A5) V1.0.4 worker（40 字节 big-endian CRC16、`roll` 恒 `0x90`/`0`、`OBSERVE` 恒 `90 90 00`、不翻转 `go_zero`、禁用 `cmd=3` 关电机） |
| 成果数据 | `web/milestones_data.py` | 脱敏引用 `docs/BENCHMARK_TEMPLATE.md` 与 `docs/reviews/*.md`（含 P7-C 60 点遥测曲线） |
| X5 媒体桥 | `src/app/studio_bridge.cpp` | C++17 `-Wall -Wextra -Werror` 复用 `X5Camera`、`BpuYoloDetector`、`ByteTracker`、`SubjectSelector`、`FramingAnchor`、`Sharpness`、`VpuRecorder` + `libjpeg-turbo` |
| 单测 | `tests/test_studio_server.py` | 22 项 HTTP、安全性、XF-A5 字节布局、死人开关、软限位与录像接口回归 |

## 2. 安全审计与实机修复闭环

1. **`L4-high` 只读审计（7 项发现全部闭环）**：
   - `P0` 非零 `jog` 强制校验 `epoch` 与递增 `sequence`，拒绝陈旧授权（`409`）；
   - `P0` `jog()` 续命前先核验死人开关过期，`_run()` 在 deadline 处主动唤醒归零；
   - `P0` `E-STOP` 保持本地即时撤权归零，并显式返回 `cancel_acknowledged` / `cancel_error`；
   - `P1` 真串口 `open + flock + TIOCEXCL` 后复验 `fuser` 仅归属本进程 PID；
   - `P1` `POST` 增加 `Sec-Fetch-Site` 校验，未捕获异常收敛为 JSON `500`；
   - `P1` `studio_bridge.cpp` 以 `record_mutex_` + `recording_gen_` 隔离录像会话，防在途帧串入下一段；
   - `P1` 信号标志改为无锁 `std::atomic<bool>`，补齐 `#include <mutex>`。
2. **X5 实机首测抓出的真实硬件缺陷（已修复并复测通过）**：
   - `SerialPort.read()` 初始超时 `0.008 s` 略短于 XF(A5) 实际 `8–10 ms` 往返，首测出现 `valid_ratio=0.107` / `unexpected UART bytes before hold`；
   - 调整为 `0.025 s`（仍严格 `< FEEDBACK_NS=30 ms`，与 `scripts/p1c/axis_probe.py` 口径一致）后，复测 **`valid_ratio=0.9989`**、`ready=true`、`epoch=0` 零断连。

## 3. 验证结果

| 项目 | 实测结果 | 证据 |
|---|---|---|
| 文档与链路校验 | `local_links: 659`, `acceptance_ids: 27`, `errors: []` | `scripts/pocket_workflow.py check` |
| Python 单测 | **`74/74`**（`63 OK`, `11 skipped`，含 `22` 项 Studio 测试） | `tests/test_studio_server.py` |
| X5 Release 编译 | `pocket_studio_bridge` `349K`（`libjpeg-turbo8-dev`, `-Wall -Wextra -Werror` 零告警） | `CMakeLists.txt` |
| X5 实机只读 `OBSERVE` 冒烟 | `SMOKE_RC=0`, `SERVER_EXIT_RC=0`, `capture_fps=30.1505`, `bpu_ms=9.653 ms`, `sharpness=475.19 (sharp)`, `FrameLease 484/484`, `FD=73`, `RSS=18,284 KiB`, `temp_c=71.19°C`, `snapshot=34,069 B` 合法 JPEG, `valid_ratio=0.9989`, `p95_ms=10.21 ms`, `nonzero_cmds=0`, `mtr_yaw=+0.17°`, `OBSERVE jog → HTTP 403` | [smoke.json](../../../outputs/edgevision-pocket/E1/20261228T064854Z-studio-smoke/smoke.json) · [server.log](../../../outputs/edgevision-pocket/E1/20261228T064854Z-studio-smoke/server.log) |
| X5 清理与 SSH 还原 | `TTYS1:FREE`, `RESIDUAL:0`, `CAM_SERVICE:active`, `TMP_AVAIL_MIB:6971`, 基线 SSH SHA-256 精确还原 | 本次复测终端输出 |

## 4. 启动方式

- **离线 Mock 演示（Windows / Linux 零依赖）**：
  ```text
  python -B web/server.py --mode mock --port 8080
  ```
  浏览器打开 `http://localhost:8080/`。

- **RDK X5 实机模式（仅绑定板端 `127.0.0.1`，经 SSH 端口转发访问）**：
  ```text
  # X5 端编译并启动（首次或更新源码后编译）
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPOCKET_PLATFORM=x5 -DPOCKET_ENABLE_X5_SDK=ON -DBUILD_TESTING=OFF
  cmake --build build --target pocket_studio_bridge -j4
  python3 -u web/server.py --mode x5 --port 8080 --bridge ./build/pocket_studio_bridge --record-dir ./records

  # 笔记本端建立端口转发后打开 http://localhost:8080/
  ssh -L 8080:127.0.0.1:8080 sunrise@192.168.1.130
  ```

> 安全提醒：实机 `ARMED` 解锁后才允许按住 D-Pad 点动，松开或超时 `400 ms` 自动归零；`Space` / `Esc` 触发 `E-STOP` 立即撤权回 `OBSERVE`。本次冒烟全程保持 `OBSERVE`（`nonzero_cmds=0`），未在实机上验证网页端主动点动。

[返回路线图](../ROADMAP.md) · [E1 工单](../workorders/E1_POCKET_STUDIO_WEB_APP.md) · [P7-C 评审](P7C_30MIN_SOAK_REVIEW.md)
