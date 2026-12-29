# F2 评审单：YOLOv11n-Pose 人脸/头部居中跟拍、100 Hz 平滑滤波与零拷贝 NEON 优化

- **任务单**：[F2_POSE_FACE_FRAMING_AND_PERF.md](../workorders/F2_POSE_FACE_FRAMING_AND_PERF.md)
- **执行模型**：Codex `L3-high`（`gpt-6.2-sol high`）· **只读审计**：Codex `L4-high`（`gpt-6.3-astra high`）
- **状态**：代码、审计修复、RDK X5 严格 `-Werror` 编译、原生 CTest 与只读实机 Pose 冒烟**全部通过**；待有人值守实拍人体时验证真实 `face_points` / `eye_midpoint` 锚点及真机 `FOLLOW` 手感。

---

## 一、核心功能与性能优化交付

1. **人脸/头部优先检测（`YOLOv11n-Pose` BPU）**：
   - 新增 [yolo_pose_postprocess.hpp](../../src/inference/yolo_pose_postprocess.hpp)、[yolo_pose_postprocess.cpp](../../src/inference/yolo_pose_postprocess.cpp) 与 [bpu_yolo_pose.hpp](../../src/inference/bpu_yolo_pose.hpp)、[bpu_yolo_pose.cpp](../../src/inference/bpu_yolo_pose.cpp)，接入板载 `/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/yolo11n_pose_bayese_640x640_nv12.bin`（`3.74 MB`，输出张量 `3.90 MB` 较检测模型 `4.84 MB` 降低 `19.4%`）。
   - 适配 X5 `cls` 张量 `(1, H, W, 1)` 的 `HB_DNN_LAYOUT_NCHW` 密集布局；17 个 COCO 关键点置信度执行 `sigmoid(raw_logit)` 解码并还原 `640×360` 坐标与 180° 翻转；复用预分配 scratch 缓冲并仅对候选框检查 finiteness，保留 `--detector-mode detect` 兼容旧模型。
2. **4 级人脸/头部锚点 + One-Euro 滤波 + 头顶防裁切（Headroom Guard）**：
   - [framing_anchor.hpp](../../src/composition/framing_anchor.hpp)、[framing_anchor.cpp](../../src/composition/framing_anchor.cpp) 新增 `AnchorMode::FaceHeadPriority`：`EyeMidpoint`（双眼中心，权重 `1.0`）→ `FacePartial`（侧脸五官加权，权重 `0.9`）→ `ShoulderFallback`（背身肩部记忆回退，权重 `0.5`）→ `HeadSafeBbox`（框上部 `y1 + 0.22 * h`，权重 `0.45`）。
   - 内置 `OneEuroFilter2D`（`min_cutoff=1.2 Hz, beta=0.04, d_cutoff=1.0 Hz`，`>500 ms` 或非单调重置）与 `headroom_adjusted_reference_px`（头顶 `y1 < 0.08 * H` 时温和下移参考线以保护头顶留白）。
   - [studio_bridge.cpp](../../src/app/studio_bridge.cpp) 接入 `SelfieSelector`（`auto_lock` 默认 `false`，`authorizes_gimbal_motion == false`，仅自动构图预览、绝不越权运动），新增 `set_framing`（`center` / `left_third` / `right_third`）与 `set_auto_lock` 命令，并在遥测输出 `framing.source`、`framing.reference_x/y`、`framing.face_points`。
3. **云台跟拍平滑与软限位减速缓冲**：
   - [gimbal_controller.py](../../web/gimbal_controller.py) 新增 3 档跟拍手感（`cinema: 4°/s, 18°/s²`、`standard: 6°/s, 28°/s²`、`sport: 8°/s, 45°/s²`，受 C++ 规划器 `±6°/s` 安全上限钳制）、X5 `100 Hz` `follow_slew` 加速度斜率限制（**撤权/急停/超限/丢目标瞬时归零，零斜坡延迟**），以及距 `±25°`/`±15°` 软限位 `4°` 内的线性减速缓冲。
   - [server.py](../../web/server.py)、[index.html](../../web/index.html)、[styles.css](../../web/styles.css)、[app.js](../../web/app.js) 增加构图预设、自动人像居中与跟拍手感控件，叠加眼睛/鼻子关键点与锚点来源标识，并透传 `--detector-mode`。
4. **性能、内存与功耗优化**：
   - [yolo_postprocess.cpp](../../src/inference/yolo_postprocess.cpp) 新增 `copy_nv12_640x360_rotated180_into_letterbox_640x640`（ARM64 NEON），直接将 raw ISP 帧旋转并写入 BPU `640×640` letterbox 输入缓冲，消除 `345 KB` `upright_` 中间缓冲与二次拷贝。
   - [studio_bridge.cpp](../../src/app/studio_bridge.cpp) 对 `JpegPublisher::encode` 的 YCbCr 扫描线打包启用 ARM64 NEON（与标量逐字节一致），并保留 B1 解耦的 `30 Hz` 遥测 / `10 Hz` JPEG 时序。

---

## 二、Codex `L4-high` 只读审计结论与闭环

- 初审结论：**`PASS_WITH_FIXES`**（`0 BLOCKER / 3 MAJOR / 4 MINOR`）。
- 已全部闭环修复：
  - **MAJOR 1**（`web/server.py`）：为 `/api/framing/preset`、`/api/subject/auto_lock`、`/api/gimbal/profile` 增加 LIVE 会话时间屏障检查；`FOLLOW` 期间修改构图或手感强制校验当前 `epoch`（`web/app.js` 同步传入 `epoch`）。
  - **MAJOR 2**（`src/app/studio_bridge.cpp`）：将 `servo_config().mode` 回调为 `ServoMode::ProportionalDeadzone`，避免观察/限速阶段规划速度与真实下发速度不一致导致前馈启动过冲。
  - **MAJOR 3**（`web/server.py`）：增加 `--detector-mode {pose,detect}` 参数并透传给 `pocket_studio_bridge`，保证旧检测模型 `--model` 仍可用。
  - **MINOR 1–4**：区分「自动构图 · 请点选主角后跟拍」文案；用户显式 `cancel` 时同步关闭 `auto_lock_`；`FOLLOW` 提示与敏捷档标签如实显示有效上限 `±4 / ±6 °/s`；`parse()` 协议字符串限制为安全 ASCII 字符集。

---

## 三、验证与 RDK X5 实机数据

| 验证项 | 命令 / 场景 | 结果 |
|---|---|---|
| 本地 Python 单测 | `python -B -m unittest discover -s tests -p 'test_*.py' -v` | **`107 tests OK (skipped=11)`** |
| X5 严格编译 | `-DPOCKET_PLATFORM=x5 -DPOCKET_ENABLE_X5_SDK=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release`（`-Werror`） | **退出码 `0`（项目 C++ 零警告）** |
| X5 原生 CTest | `ctest --test-dir ~/EdgeVision-Pocket/build --output-on-failure` | **`27/27 Passed`（`17.14 sec`）**，含 `#9 composition_quality`、`#25 yolo_pose_postprocess` |
| X5 离线 Pose BPU | `hrt_model_exec perf --model_file ...yolo11n_pose_bayese_640x640_nv12.bin --frame_count 50` | **`57.96 FPS`**（`min 8.83 ms` / `avg 17.20 ms`） |
| X5 在线 Pose 冒烟 | `OBSERVE` 只读 30 次 100 ms 采样 + 8.43 s `/proc/<pid>/stat` | `fresh=30/30` · `ready=30/30` · **`frame_age_ms` `21.7 / 59.75 / 93.0 ms`** · **`30.62 FPS`** · **`bpu_ms_p50=20.91 ms`** · **`CPU=15.9%`** · **`RSS=17,908 KiB`**（较 E3 `18,236 KiB` 降 `328 KiB`）· `FD=76` · **`temp=65.32°C`** · `FrameLease 362/362` · `valid_ratio=0.9983` · `p95_ms=10.38 ms` · `nonzero_cmds=0` · `clean_shutdown=true` |
| 安全与 SSH 基线 | `cam-service.service` / `/dev/ttyS1` / `~/.ssh/authorized_keys` | `active` / `FREE` / `1` 行 `4f3c5ddb...` |

> **实测口径说明**：本次 8.43 s 在线冒烟镜头前无人（`framing_sources: ["invalid"]`，`face_points_seen: 0`），且板载 `schedutil` 在稳态下会自动降频（故 `CPU=15.9%` 与 `bpu_ms_p50=20.91 ms` 为短窗实测值，待 30 s 固定场景与有人实拍复核）。真实人脸关键点与 `FOLLOW` 运动手感将在有人值守 B1 复测中一并验收。
