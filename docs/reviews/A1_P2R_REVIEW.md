# X5 上板预检（17/17 三门禁）与 A1（P2-R）硬件 ISP 恢复评审

> **2026-12-28 · RDK X5 V1.0 实机（全程零 `/dev/ttyS1` 访问、零云台运动、未重启板卡）**

## 1. X5 原生预检与 17/17 三门禁

证据目录：[preflight/20261228T020540Z-x5](../../../outputs/edgevision-pocket/preflight/20261228T020540Z-x5/summary.json)

- **环境状态**：`cam-service.service: active`、`/dev/ttyS1: free`（`media-ctl` 报 `/dev/media0` 不存在属 X5 HBN/VP 管线正常行为）。
- **门禁结果**：

| 构建配置 | 退出码 | CTest 结果 | 关键实测 |
| :--- | ---: | :--- | :--- |
| `x5 none`（Release） | `0` | **17/17** | `fault_rounds=60/60 forbidden_nonzero=0 unauthorized_revival=0`、`mode_switches=30/30`、`18/18 replays`、`FL2.8 worst RMS=1.63758e-07 px`、`LatestSlot` 帧龄 P95 `126.667 ms` vs FIFO-4 `226.667 ms`（超期率 `0%` vs `99.67%`） |
| `x5 thread`（Full TSan） | `0` | **17/17** | **0 数据竞争**（含 `LatestSlot` / `BoundedQueue` 多线程压力） |
| `x5 address`（ASan/LSan） | `8` | **16/17** | 0 ASan/LSan 报错；唯一失败项 `uart_worker` 属 **`P1-B-004`**：X5 上 ASan/LSan 进程退出开销本身约 **5.45 s**（如 `bad_sample` `5.45 s`、`replay_cli` `5.44 s`、`missing_file` `5.47 s`），超过 `test_worker.py` 中硬编码的 `task.wait(timeout=2)` |

## 2. A1（P2-R）硬件 ISP 恢复与对比

证据目录：[P2/B/20261228T021132Z-a1](../../../outputs/edgevision-pocket/P2/B/20261228T021132Z-a1/settle-local.json)

- **代码改动**：在 `scripts/p2/source.c` 补齐显式逆序解绑 `hbn_vflow_unbind_vnode`（`isp→vse` 再 `vin→isp`）与 `hbn_camera_detach_from_vin`；同步更新 `scripts/p2/test_lifecycle.sh`、`scripts/p2/audit_lifecycle.py`、`scripts/p2/README.md`。
- **实测结果**：
  1. **厂商样例连续启停**：**10/10** 通过（[vendor.log](../../../outputs/edgevision-pocket/P2/B/20261228T021132Z-a1/vendor.log)）。
  2. **修复后紧连复测（`recheck`）**：第 9 轮在 `flow_start` 前出现 `attach_camera=-217`（`HB_CAM_SENSOR_POWERON_FAIL`，复现历史 `P2-A-004`），原 `P2-B-002` 未复现。
  3. **进程间留 1 s 稳定窗口（`settle`）**：**12/12 通过**（含 `fail-vin`、`SIGTERM` 及 **10/10 常规轮次**，见 [settle-local.json](../../../outputs/edgevision-pocket/P2/B/20261228T021132Z-a1/settle-local.json)）：
     - `detection` 与 `preview` 各 `1,490` 有效帧 / `1,490` 借出 / `1,490` 归还 / `0` 未归还 / `0` 重复归还 / `0` 释放错误；
     - 首帧就绪约 `93 ms`（detection）/ `95–105 ms`（preview），`-43` 仅见于每轮首帧前 1 次；
     - 每轮 `isp / isp_mi / isp_fe / vse` 中断均稳定递增（如 `isp +769~775`、`isp_mi +639~772`、`isp_fe +155`、`vse +154`）。
  4. **600 s 硬件 ISP 连续采集（`verify_stress`）**：**18,010 对帧**，未匹配 `0`，双路收帧时间差 P50/P95/P99 `1.162 / 1.255 / 1.293 ms`（最大 `3.943 ms`），退出 `0`（[verify_stress.log](../../../outputs/edgevision-pocket/P2/B/20261228T021132Z-a1/verify_stress.log)）。
  5. **60 s 硬件 ISP + BPU YOLO11n 实况（`live`）**：`1,950` 对帧、`0` 缺号、`1,764` 帧推理、**`29.40 FPS`**、`best_score=0.843`，BPU P50/P95 **`16.85 / 17.44 ms`**，采集进程 CPU 大幅降至 **`~10–12%`**（对照软件 RAW10 备用链路 `119–123%`）；实拍首帧确认**画面仍倒置**（后续 Stage C1 在硬件或几何层统一修正）。
- **已记录未越界改动的小缺口**：
  - `scripts/p2/audit_capture.py` 未纳入 A1 允许修改范围，仍按旧事件表报错（`"failed, incomplete or out-of-order lifecycle"`），`live_result` 复核已由更新后的 `audit_lifecycle.py` 与 `verify_live.log`（`errors: []`、`1,950` 对帧）独立交叉确认。
  - 原 `P2-B-002`（2026-12-25 ISP 卡死态）本轮未复现，**不能宣称已定位其唯一根因**，但补齐逆序解绑 + `detach` + 1 s 进程间冷却后硬件 ISP 已稳定恢复为主线。

## 3. 安全与清理核查

- 全程未打开或写入 `/dev/ttyS1`，无任何云台运动；未执行 `reboot`、未改 `/boot` 或 `cam-service.service`。
- X5 残留进程为 `0`；临时公钥 `ev-pocket-session-temp` 已移除，`~/.ssh/authorized_keys` SHA-256 恢复为基线 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`；本地临时私钥已删除。

## 4. 下一步

1. 在 `test_worker.py` 按平台/消毒器调整 `task.wait()` 退出等待上限以正式关闭 `P1-B-004`；同步更新 `scripts/p2/audit_capture.py` 识别新生命周期事件。
2. 推进 **A3（P1-C 收尾）**（需用户确认台架固定、线束余量、独立断电与值守外拍后开启非零点动）。
3. 推进 **C1（C++17 单进程收敛：`VIN → 硬件 ISP → VSE → libdnn YOLO11n → VPU 硬编`）**，并在硬件/几何变换层统一处理 180° 方向。
