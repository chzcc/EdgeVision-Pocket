# 工单 C1：C++17 单进程硬件 ISP + BPU YOLO11n 收敛

> 状态：✅ 已完成（见 [C1 评审](../reviews/C1_CPP_MEDIA_BPU_REVIEW.md)：`hbDNN 1.24.5` 单进程 C++17 收敛，30 图 64/64 IoU `0.999997`，60 s `29.97 FPS`，`FrameLease 3600/3600`，FD `73→73`，`L4-high` `NO_BLOCKER` 并完成加固复验）　·　阶段：Stage C　·　前置：A1 硬件 ISP 恢复（12/12 + 600s 零缺号）与 `P1-B-004` 复验

## 1. 目标

将原本分离的 C 采集程序（`scripts/p2/source.c`）与 Python BPU 桥接（`scripts/p2/detect.py`）收敛为 **单进程 C++17 管线**：

```text
X5Camera (hw ISP VIN→ISP→VSE, RAII FrameLease)
  → LatestSlot (零积压，旧帧自动覆盖)
  → BpuYoloDetector (libdnn/hbUCP C++ RAII + NV12 640×360→640×640 补边)
  → YoloPostProcess (6 路 NHWC float32, DFL softmax, person NMS)
  → ByteTracker
```

同步核查 IMX415 / ISP / VSE 的**硬件 180° 翻转**能力（只读勘察为主，确认是否有无风险的官方 API）。

## 2. 涉及文件与边界

- **跨平台必编（CTest #18，`POCKET_ENABLE_X5_SDK=OFF` 时也必须编译并通过）**：
  - `src/inference/yolo_postprocess.hpp`
  - `src/inference/yolo_postprocess.cpp`
  - `tests/inference/test_yolo_postprocess.cpp`
- **受 `option(POCKET_ENABLE_X5_SDK "Enable RDK X5 HBN/DNN C++ targets" OFF)` 门控（仅 X5 上开启）**：
  - `src/media/x5_camera.hpp`
  - `src/media/x5_camera.cpp`
  - `src/inference/bpu_yolo.hpp`
  - `src/inference/bpu_yolo.cpp`
  - `src/app/vision_bench.cpp`（构建可执行文件 `pocket_vision_bench`）
- **构建与测试入口**：
  - `CMakeLists.txt`
  - `scripts/test_native.sh`（将新增跨平台文件加入 `sha256sum`）
- **原始证据输出**：`../outputs/edgevision-pocket/C1/<UTC-run-id>/`
- **禁止修改**：`AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`、`EdgeVision-RK/**`、`先飞云台/**`。
- **硬件安全红线**：
  - **严禁打开 `/dev/ttyS1` 或发送任何云台运动指令**；
  - 严禁 `reboot`、修改 `/boot` 或永久更改 `cam-service.service`；
  - 单写者串行操作 X5；严禁复制/打印/提交 SSH 私钥、`CODEX_LB_API_KEY` 或板卡密码。

## 3. 执行步骤

### 3.1 板端 SDK 与翻转能力勘察（先探再写）

1. 在 X5 确认 `systemctl is-active cam-service.service` 为 `active`、`/dev/ttyS1` 空闲。
2. 探测实际 BPU C/C++ 头文件与库（例如 `/usr/include/dnn/`、`/usr/include/hobot/`、`/app/cdev_demo/`、`/usr/lib/libdnn*` 等），确认匹配模型 `/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/yolo11n_detect_bayese_640x640_nv12.bin`（`HBRT 3.15.55.0` / `DNN 1.24.5`）的 API 是 `hbDNN` 还是 `hbUCP`，记录头文件版本、关键符号与动态库路径至 `sdk_probe.txt`。
3. 只读核查 IMX415（`imx415-30fps-4lane`）/ ISP / VSE 是否支持硬件 180° 翻转（例如 sensor 参数、ISP/VSE 旋转属性、官方 sample 是否包含 flip/rotate 接口），输出 `flip_probe.txt`。仅在官方明确支持且不破坏 A1 稳定性的前提下做最小验证；否则保留“坐标/软件层修正”方案并说明原因。

### 3.2 跨平台后处理（`YoloPostProcess`）

1. 匹配模型 `yolo11n_detect_bayese_640x640_nv12.bin` 契约：
   - 输入 NV12 `640×360`，上下对称补边 `±140` 行至 `640×640`（`Y=125`，`UV=128`）；
   - 6 路 NHWC `float32` 输出：stride 8 `output0 [1,80,80,80]` / `480 [1,80,80,64]`，stride 16 `494 [1,40,40,80]` / `502 [1,40,40,64]`，stride 32 `516 [1,20,20,80]` / `524 [1,20,20,64]`；
   - `class_id == 0`（person），`conf >= 0.35`，16-bin DFL softmax，NMS `IoU >= 0.45`；
   - 框坐标还原至 `640×360` 并裁剪到 `[0, 640] × [0, 360]`。
2. 对非法维度、空指针、`NaN`/`Inf` 权重与异常输出**失败关闭**（返回错误/空并置错误状态，不越界）。
3. 提供纯 C++17 `letterbox_nv12_640x360_to_640x640(...)` 工具函数与 `rotate_detections_180(...)`（仅在无硬件翻转时供调用方显式选择）。
4. `tests/inference/test_yolo_postprocess.cpp` 覆盖：letterbox 补边值、已知 logits/DFL 数值解算、class 过滤、阈值边界、NMS 压制、坐标裁剪、非有限值/错维度拒绝、180° 映射与 `ByteTracker` 兼容转换；注册为 CTest #18。

### 3.3 X5 C++17 采集与推理模块

1. **`X5Camera`（`src/media/x5_camera.{hpp,cpp}`）**：
   - RAII 封装硬件 ISP `VIN→ISP→VSE` 双路（`640×360` 检测 + `1280×720` 预览），默认常驻管线，避免反复上下电传感器；
   - 严格沿用 A1 验证过的逆序销毁顺序：`hbn_vflow_stop` → 逆序 `hbn_vflow_unbind_vnode`（`isp→vse` 再 `vin→isp`）→ `hbn_camera_detach_from_vin` → 节点关闭 → `camera_close` → `flow_close` → `memory_close`；
   - 提供 move-only RAII `FrameLease`，确保每帧有且仅归还一次，暴露 `borrowed` / `returned` / `outstanding` / `duplicate_returns` / `max_held` 计数与 `lifecycle.csv`；
   - 仅当外部显式重开时保留 1 s 进程间冷却保护提示/记录。
2. **`BpuYoloDetector`（`src/inference/bpu_yolo.{hpp,cpp}`）**：
   - RAII 封装板端实际探测到的 C/C++ BPU API（`hbDNN` 或 `hbUCP`），析构及错误路径完整释放 model/task/tensor 内存；
   - 正确处理 `hbSysFlushMem` / cache clean（写入输入 NV12 后）与 invalidate（读取输出 float32 前）；
   - 通过张量名称或 shape 严格校验 6 路输出与输入分辨率，拒绝错模型或异常布局。
3. **`pocket_vision_bench`（`src/app/vision_bench.cpp`）**：
   - `--parity` 模式：读取 30 张固定测试图（或既有 P2 采样 / 现场抓拍 30 帧 NV12 并同步运行官方 `scripts/p2/detect.py` 同图参考），输出 C++ vs Python 逐图匹配表与 `parity.json`（匹配率、IoU 分布、未匹配数、最大分数差）；
   - `--live <seconds>` 模式：运行单进程 `X5Camera → LatestSlot → BpuYoloDetector → ByteTracker` 持续 `60 s`，响应 `SIGINT`/`SIGTERM` 优雅退出；记录 `summary.json`、`detections.jsonl`、`lifecycle.csv`、分阶段耗时（capture / letterbox / infer / postprocess / track / total 的 P50/P95/P99/max ms）、CPU%、RSS MB、`FrameLease` 计数、进程起止 `/proc/self/fd` 数量与样本帧（`first.nv12` / `last.nv12`，若启用硬件翻转则附朝向核验结论）。
4. 自有 C++17 代码保持 `-Wall -Wextra -Werror`；第三方 SDK 头文件通过 `-isystem` 隔离（不得全局降级告警）。

## 4. 验收门槛

1. **离线 Docker（`POCKET_ENABLE_X5_SDK=OFF`）**：`host none` 与 `host address` 均 **18/18 通过**（零告警、零 ASan/LSan 报错）。
2. **X5 30 图对齐（Parity）**：C++ `BpuYoloDetector + YoloPostProcess` vs 官方 Python 参考，匹配框 **IoU ≥ 0.98**、**未匹配 0**（若存在量化/舍入差异须如实落盘并说明最大值与原因）。
3. **X5 60 s 单进程实测**：
   - 有效推理帧率 **≥ 25 FPS**；
   - `borrowed == returned`、`outstanding == 0`、`duplicate_returns == 0`；
   - `/proc/self/fd` 结束值相对于稳态启动值 **0 泄漏**；
   - `lifecycle.csv` 全部逆序销毁完成且无失败退出（`exit_rc == 0`）。
4. **翻转结论清晰**：`flip_probe.txt` 给出明确证据与推荐方案（硬件翻转已启用 / 不支持或有风险 → 几何层修正）。
5. **板端卫生**：任务结束时 X5 无残留自建进程与 `/tmp` 临时构建目录，原 `authorized_keys` 与 `cam-service.service` 状态完好。
