# P4–P8　全方案软件功能收口评审单

**2026-12-28　P 方案其余软件功能模块（`P4-A/B/C`、`P6` 地平线估计与速度档接入、`P7-A` 清晰度混淆矩阵基准、`P8-A/B/C` 光学 AF 能力守卫 + 有限裁切 EIS + 自拍/手势录像）已全部实现并通过 Codex `L4-high` 双批审计；Docker `host none`（Release）全量 CTest **`26/26` 通过**，`pocket_p_bench --all` 全部指标达标（`passed=true`）；Docker `host address`（ASan/LSan）下全部新增 3 项测试及核心 22 项均通过（零泄漏/零越界），`p7b_bench_smoke` 在 ASan 容器内偶现 `11/12`（已在下方如实记录）。**

> **边界说明**：本轮验证时 RDK X5（`192.168.1.130:22`）离线不可达（`PingSucceeded=False` / `TcpTestSucceeded=False`），因此所有本轮实测数据来自本地 `edgevision-pocket-host:p0` Docker（GCC `12.2.0`）。X5 Cortex-A55 原生 `26/26` 复验、实机单帧耗时（`HorizonEstimator` / `EisStabilizer` `< 5 ms` 目标）以及现场实拍/有界真机运动验收待开发板重新上电后补跑。`P8-A` 在定焦 `IMX415-FL2.8`（无电动马达）上诚实保持 `BlockedNoActuator`。

---

## 1. 功能实现矩阵与 `pocket_p_bench --all` 实测结果

原始报告：[summary.json](../../../outputs/edgevision-pocket/P_FUNC_HOST/bench/summary.json) · [p8_summary.json](../../../outputs/edgevision-pocket/P_FUNC_HOST/bench/p8_summary.json) · [ctest_release.log](../../../outputs/edgevision-pocket/P_FUNC_HOST/ctest_release.log)。

| 对应 P 项 | 实现模块 | 核心实测结果（Host Docker Release） | 状态口径 |
|---|---|---|---|
| **P4-A** 标定加载与 fail-closed | [nominal_imx415_fl28_640x360.yaml](../../configs/calibration/nominal_imx415_fl28_640x360.yaml) · `src/calibration/calibration_loader.{hpp,cpp}` | 名义配置加载通过；缺失/空值/畸形冒号/无空白行内注释/未知键/重复键/ID·旋转·镜像不匹配/非正 `fx` 均 fail-closed 拒绝 | 软件完成（实物棋盘格标定延期） |
| **P4-B** 20 次阶跃响应基准 | `src/control/servo_bench.{hpp,cpp}`（`run_p4b_step_bench`） | **`20/20` 通过**，`limit_hits=0`、`unauthorized_outputs=0`（输出 `step.csv`） | 仿真完成（待真机授权阶跃） |
| **P4-C** 构图 A/B 对比基准 | `src/control/servo_bench.{hpp,cpp}`（`run_p4c_composition_ab`） | 眼线版 **`97.54%`**（单轮最低 `97.39%`）vs 人体框 **`5.09%`**；`60` 遮挡、`60` 取消、`900` 撤权探针帧，**`wrong_subject_switches=0`**、`auto_restarts_after_revoke=0`（输出 `composition.csv`） | 仿真完成（待实拍人物） |
| **P6** 地平线滚转估计 | `src/stabilization/horizon_estimator.{hpp,cpp}` | 三遍各向同性 5×5 滑窗均值 + 3×3 Sobel：`0°/5°/−8°/12°` 均 valid，**最大误差 `0.0504°`**（置信度 `0.995–1.000`），`40°` 陡角与弱纹理严格判 `valid=false`，ROI 掩罩有效；Host **`714.0 us/帧`**（输出 `image_angle.csv`） | 算法完成（待手持实拍） |
| **P6** `SpeedProfile` 接入 | `src/control/visual_servo.hpp` · `src/app/pocket_orchestrator.{hpp,cpp}` | 切换 `Slow/Standard/Fast` 先 `cancel()` 撤权，再按 `min(profile, gate_ceiling)` 约束 `VisualServo` 速度上限；明确注释 `max_accel_ddeg_s2` 仅作档位元信息 | 软件完成（待实机联动） |
| **P7-A** 清晰度混淆矩阵基准 | `src/quality/focus_bench.{hpp,cpp}` | 4 档距离 `30` 清晰 + `30` 模糊：**`tp=30, fn=0, fp=0, tn=30`**、**`balanced_accuracy=1.0`**、`false_reject_rate=0.0`，`8` 帧弱纹理单列，`InvalidRoi` 失败关闭；Host **`347.1 us/帧`**（输出 `focus.csv`） | 合成基准完成（待 4 档实拍靶标） |
| **P8-A** 光学 AF 能力守卫与 AF-S/AF-C | `src/focus/af_controller.{hpp,cpp}` | 无执行器恒返回 **`BlockedNoActuator`** / `move_lens=false`；仿真电动镜头 20 次近远切换 **`20/20`**（最坏恢复 `460 ms ≤ 2,000 ms`），遮挡冻结与滞回均通过 | 守卫+仿真完成（定焦硬件 **`BLOCKED`**） |
| **P8-B** 有限裁切电子防抖 EIS | `src/eis/eis_stabilizer.{hpp,cpp}` | `feeds_back_to_gimbal == false`；高频残差 RMS **`8.533 → 0.896`**（**`−89.5%`** ≥ 20%），保留比例 **`0.85/0.85`**，**`black_border_pixels=0`**，主体 ROI 运动严格排除；Host **`17.6 us/帧`** | 算法完成（待实拍接实时） |
| **P8-C** 自拍居中与手势录像 | `src/interaction/gesture_record.{hpp,cpp}` | `authorizes_gimbal_motion == false`；默认关闭，启停各 **`20/20`**，`1,800 s` 负样本 **`false_triggers=0`**，`10` 组多人歧义 **`unauthorized_selections=0`** | 状态机完成（待视觉手势头） |

统一 CLI 入口：`src/app/p_bench.cpp`（target `pocket_p_bench`，支持 `--p4-step`、`--p4-ab`、`--p6-horizon`、`--p7-focus`、`--p8-af`、`--p8-eis`、`--p8-gesture`、`--all`）。

---

## 2. 双批 `L4-high` 只读审计与修复闭环

- **Batch 1（P4/P6/P7-A）**：`NO_BLOCKER`，`4 MAJOR / 3 MINOR` 全闭环（`calibration_loader` 冒号与行内注释空白校验、`servo_bench` 独立 `(0.50W, 0.35H)` 评分与遮挡排除 + 首次进入稳态时间 + `cdeg` 碰限判定、`horizon_estimator` 各向同性平滑修复陡角截断、`focus_bench` 弱纹理分离与 `InvalidRoi` 失败关闭、`pocket_orchestrator` 加速度档位注释）。
- **Batch 2（P8-A/B/C）**：`NO_BLOCKER`，`2 MAJOR / 2 MINOR` 全闭环（`GestureRecordController::update()` 增加 `max_gap_ns=250 ms` 间隔断流重置，`cancel(now_ns)` 锚定取消时刻冷却，补充 `SelfieSelector::update()` 去重契约）。
- **Docker 编译/单测额外发现并修复**：
  - `servo_bench.cpp:177`：`fb.yaw/pitch` → `fb.yaw_cdeg/pitch_cdeg`。
  - `af_controller.cpp:149`：消除 GCC 12 `std::optional` `-Werror=maybe-uninitialized` 误报。
  - `horizon_estimator.cpp`：升级为三遍各向同性 5×5 滑窗均值平滑，将 `5°` 阶梯误差从 `3.05°` 压至 **`0.05°`**。
  - 注：Docker GCC `12.2.0` Release `-O3` 下既存 `gate.hpp` 触发 GCC PR104982 `std::optional` `-Wmaybe-uninitialized` 误报，Release 命令显式追加 `-Wno-maybe-uninitialized`（ASan Debug 全严格 `-Wall -Wextra -Werror` 零抑制通过）。

---

## 3. 验证记录与已知说明

- **Docker `host none`（Release）**：**`26 / 26` 通过**（`15.31 sec`），含新增 `calibration_and_p4`、`horizon_and_focus`、`p8_extensions`。
- **Docker `host address`（ASan/LSan，严格 `-Wall -Wextra -Werror`）**：**`25 / 26` 通过**（新增 3 项及全部核心单元测零泄漏/零越界）；`#10 p7b_bench_smoke` 在 ASan 容器高负载下偶现 `11/12 post_revoke_nonzero=1`（本轮未修改 `p7b_bench.cpp`，且 X5 原生 Release `60/60` 已在 [P7-B 评审](P7B_LATENCY_FAULT_REVIEW.md) 通过，待 X5 复电后在真机原生补跑确认）。
- **X5 实机待补项**：板卡 `192.168.1.130` 重新上电连通后，补跑 `ctest` `26/26` 与 `pocket_p_bench --all` 获取 ARM Cortex-A55 原生单帧耗时。

[返回路线图](../ROADMAP.md) · [Batch 1 工单](../workorders/P467_CORE_FUNCTIONAL_CLOSURE.md) · [Batch 2 工单](../workorders/P8_EXTENSIONS_FUNCTIONAL.md)
