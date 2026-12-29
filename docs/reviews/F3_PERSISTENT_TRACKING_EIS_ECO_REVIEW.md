# F3+F4-Eco 评审单：持久人像跟踪（Coasting + Re-ID + 边界保持）、EIS 电子防抖、自适应节能与手势录控

- **任务单**：[F3_PERSISTENT_TRACKING_EIS_ECO.md](../workorders/F3_PERSISTENT_TRACKING_EIS_ECO.md)
- **执行模型**：Codex `L3-high`（`gpt-6.2-sol high`）· **只读审计**：Codex `L4-high`（`gpt-6.3-astra high`）
- **状态**：代码、审计修复（2 BLOCKER + 5 MAJOR + 1 MINOR）、RDK X5 严格 `-Werror` 编译、原生 CTest **`27/27`** 与实机只读冒烟**全部通过**；待有人值守实机复测 `FOLLOW` 持续跟踪与边界保持手感。

---

## 一、定位并修复的 5 项「跟踪断锁」根因

1. **`SubjectSelector` 零容忍丢失 → `2.0 s` Coasting 容错缓冲**：
   - [subject_selector.hpp](../../src/tracking/subject_selector.hpp)、[subject_selector.cpp](../../src/tracking/subject_selector.cpp) 新增 `UpdateStatus::Coasting` 与 `loss_grace_ns`（默认 `0` 保持原有单元测试语义，`studio_bridge` 设为 `2.0 s`）。
   - 短暂遮挡/漏检期间保持 `Locked` 与原 `epoch_` 不变，输出 `servo.status = "searching"` 且速度**严格为零**（绝不盲动）。
2. **检测阈值截断 → Pose 阈值 `0.22` + ByteTrack 调优**：
   - [yolo_pose_postprocess.cpp](../../src/inference/yolo_pose_postprocess.cpp) / [bpu_yolo_pose.cpp](../../src/inference/bpu_yolo_pose.cpp) 支持构造阈值参数，`studio_bridge` 传入 `0.22f` 让低分恢复框进入 ByteTrack 二阶段匹配（`track_high=0.45`, `track_low=0.15`, `new_track=0.55`, `match=0.88`, `low_match=0.40`, `track_buffer=60`, `max_time_lost=2 s`）。
3. **无外观重识别 → 轻量 NV12 `AppearanceReId`（64 维 Y/U/V 直方图）**：
   - 新增 [appearance_reid.hpp](../../src/tracking/appearance_reid.hpp)、[appearance_reid.cpp](../../src/tracking/appearance_reid.cpp)（2×2 子采样、零堆分配、Bhattacharyya 相似度 + 唯一性 margin + 尺寸/中心门限）。
   - 配合 `SubjectSelector::rebind_track(...)`，支持遮挡换 ID 后**同 `epoch` 无缝重绑**；从 Coasting 恢复时**无论 ID 是否变化均强制验证外观一致性**，防旁人抢锁。
4. **软限位过窄且触边撤权 → `±65° / ±35°` 边界保持（Boundary-Hold）**：
   - 核对 [云台相机套装规格表.pdf](../../../先飞云台/云台相机套装规格表.pdf)（C-20T 机械行程 Yaw `±160°`、Pitch `-105°..+145°`），将 [gimbal_controller.py](../../web/gimbal_controller.py) 软限位安全放宽至 **`±65° / ±35°`**（硬撤权 `±70° / ±40°`），`FOLLOW` 触边仅将向外速度钳为 **`0 °/s`** 不断锁，反向回框与另一轴照常追踪；手动 `ARMED` 点动仍硬停在 `±65° / ±35°`。
5. **跟拍速度偏低与 GIL 抖动敏感 → `6 / 10 / 14 °/s` + `20–30 ms` 容错**：
   - 3 档跟拍手感提升至 `cinema: 6°/s`、`standard: 10°/s`、`sport: 14°/s`；单拍 `20–30 ms` Python GC/GIL 抖动仅当拍归零不杀会话，`≥ 30 ms` 仍硬撤权 `missed UART tick`。

---

## 二、F3 电子防抖与 F4 自适应节能/手势录控

- **EIS 电子防抖（可选，默认关）**：[studio_bridge.cpp](../../src/app/studio_bridge.cpp) 接入 `eis::EisStabilizer`（严格 `feeds_back_to_gimbal == false`，排除主角区域），仅对预览 `live.jpg` 执行稳像裁剪并下发归一化 `eis.crop` 供前端正反向映射叠框与点击坐标。
- **自适应节能 `eco_10hz`（默认开）**：空闲无人 `≥ 2 s` 自动切换 BPU `10 Hz` 推理，同时保持 **`30 Hz` 新鲜遥测**；任意首帧原始人体检测立即唤醒 `30 Hz`。
- **Pose 手势录控（可选，默认关）**：接入 `interaction::GestureRecordController`（严格 `authorizes_gimbal_motion == false`，单人检测、`600 ms` 确认、`1.5 s` 冷却、抬手释放防连跳锁存），停止录像动作延后至零速遥测 flush 之后执行，不阻塞撤权。

---

## 三、Codex `L4-high` 只读审计闭环

初审结论 **`FAIL`（`2 BLOCKER / 5 MAJOR / 1 MINOR`）**，已全部修复闭环并复测：
- **B1**（Coasting 同 ID 绕过 Re-ID）：改为从 Coasting 恢复时**无论 ID 是否变化**均强制执行 `reid_.match(...)` 外观验证，不匹配绝不更新外观库或恢复非零速度。
- **B2**（手势停止录像阻塞零速遥测发布）：改为 `pending_gesture_toggle_`，在 `telemetry()` flush 零速之后再执行 `flush_pending_gesture()`。
- **M1**（宽限期检查顺序）：将 `has_lost_since_` 超时检查提前到目标查找之前，防止超时首帧出现原 ID 越界恢复。
- **M2**（`FOLLOW` 跨线程重绑并发）：`_follow_plan()` 在检测到 `latest is not bridge.latest` 竞态时自动重读最新快照验证一次。
- **M3**（EIS 裁剪与 HUD/点击坐标偏移）：遥测下发 `eis.crop`，[app.js](../../web/app.js) 封装 `rawToDisplay`/`displayToRaw` 精确映射叠框、关键点与点击锁定坐标。
- **M4**（后处理返回拷贝）：`YoloPosePostProcess` 新增零稳态分配 `decode_into(tensors, out)` 接口。
- **M5**（持续举手反复切换录像）：新增 `gesture_wait_release_` 锁存，每次触发后需放下手再重新计时。
- **N1**（Eco 唤醒延迟）：使用原始人体检测 `!pose_detections_.empty()` 立即唤醒 `30 Hz`，不再等待 confirmed track 2 帧延迟。

*(注：在 X5 首次严格 `-Werror` 编译中另修复 `yolo_pose_postprocess.hpp:40` 的 `YoloPoseResult::` 限定名与 `pocket_orchestrator.cpp:83` 缺失的 `UpdateStatus::Coasting` 分支。)*

---

## 四、验证与 RDK X5 实机数据

| 验证项 | 命令 / 场景 | 结果 |
|---|---|---|
| 本地 Python 单测 | `python -B -m unittest discover -s tests -p 'test_*.py' -v` | **`111 tests OK (skipped=11)`** |
| X5 严格编译 | `-DPOCKET_PLATFORM=x5 -DPOCKET_ENABLE_X5_SDK=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release`（`-Werror`） | **退出码 `0`（项目 C++ 零警告）** |
| X5 原生 CTest | `ctest --test-dir ~/EdgeVision-Pocket/build --output-on-failure` | **`27/27 Passed`（`17.13 sec`）** |
| X5 `PHASE_A`（`active_30hz`） | `eco_mode=False`, 8.43 s 只读窗 | `fresh=29/30`（单次峰值 `233.3 ms`）· `ready=30/30` · `p50=62.05 ms` · `30.33 FPS` · `bpu_ms_p50=18.23 ms` · `CPU=16.37%` · `RSS=17,320 KiB` · `65.57°C` · `valid_ratio=0.99813` · `p95_ms=10.37 ms` |
| X5 `PHASE_B`（`eco_mode=True`） | 8.42 s 只读窗（镜头前有人保持 `active_30hz`） | `fresh=30/30` · `ready=30/30` · `frame_age_ms 42.4 / 47.65 / 82.8 ms` · `30.06 FPS` · `bpu_ms_p50=21.01 ms` · `CPU=16.38%` · `RSS=18,204 KiB` · `68.35°C` · `valid_ratio=0.99941` · `p95_ms=10.35 ms` · `yaw_limit=65.0` · `pitch_limit=35.0` |
| X5 `PHASE_C`（EIS + 手势开关） | `OBSERVE` 开关验证 | `eis.enabled=true, retain_w=0.85, crop={0.075,0.075,0.85,0.85}` · `gesture.enabled=true, cue=idle` · `armed=false, nonzero_cmds=0` · `clean_shutdown=true` |
| 安全与 SSH 基线 | `cam-service.service` / `/dev/ttyS1` / `~/.ssh/authorized_keys` | `active` / `FREE` / `1` 行 `4f3c5ddb...` |

> **说明**：`PHASE_B` 实测期间镜头前有人入画，`eco_mode=true` 按预期保持 `active_30hz` 未误降频；空景下 `eco_10hz` 实际功耗/温度降幅待空景复测。`PHASE_A` 单次 `233.3 ms` 峰值待长窗复查（`PHASE_B` 为 `30/30`、`max=82.8 ms`）。
