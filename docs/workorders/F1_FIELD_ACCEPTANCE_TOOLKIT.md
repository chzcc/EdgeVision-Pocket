# F1 工单：B2（`P7-A` 四档物距实拍清晰度）与 B3（`P3-A/B/C` 实景跟踪评测）现场验收工具链

**目标**：为即将开展的现场实拍验收（`P7-A` 四档物距清晰度与 `P3-A/B/C` 6 类实景跟踪）构建零运动风险、可复现、严格 fail-closed 的采集与离线评测工具链。

## 严格边界与红线

1. **仅允许创建/修改**：
   - `src/app/p7a_capture.cpp`
   - `CMakeLists.txt`（仅在 `if(POCKET_ENABLE_X5_SDK)` 下新增 `pocket_p7a_capture` target）
   - `scripts/field/eval_p7a_focus.py`
   - `scripts/field/batch_p3_eval.py`
   - `tests/test_field_tools.py`
2. **严禁修改**：`docs/site/**`、`docs/EdgeVision-Pocket-Phase0/**`、`scripts/pocket_workflow.py`、`tests/test_pocket_workflow.py`、`web/**`、`configs/hardware/hardware.yaml`、`EdgeVision-RK/**`、`先飞云台/**`。
3. **严禁在 Windows 沙盒中搜索编译器、Docker 或 SSH**。
4. **安全约束**：`p7a_capture.cpp` 只使用 `X5Camera`（零串口打开、零运动指令）；C++17 严格零警告（`-O3 -Wall -Wextra -Werror`）；Python 工具仅使用标准库（不依赖 NumPy）。

---

## 任务 1：`src/app/p7a_capture.cpp` 与 `CMakeLists.txt`

先只读核对 `src/media/x5_camera.hpp`、`src/quality/sharpness.hpp` 与 `src/app/vision_bench.cpp` 中的 `X5Camera` 构造、借还与 `SharpnessEvaluator` 接口签名，再实现：

1. **CLI 参数**：
   - `--distance <0.5|1|2|3>`（必填，严格匹配 4 档物距之一，拒绝其他值）
   - `--label <sharp|blur|low_texture>`（必填）
   - `--frames <N>`（可选，默认 `30`，范围 `1..300`）
   - `--out <new_dir>`（必填，必须为不存在的新目录，失败即退出）
   - 严格拒绝未知参数、重复参数或尾随垃圾字符。
2. **采集与测量流程**（零串口、零运动）：
   - 初始化 `X5Camera((out / "lifecycle.csv").string(), {1920, 1080})`（与 `pocket_app` / `vision_bench` 一致）。
   - 丢弃前 5 帧热身（确保 ISP 3A 稳定），然后从 `X5Camera::Stream::detection`（`640×360` Y 平面）采集 `N` 帧有效租约。
   - 使用 `SharpnessEvaluator` 对整帧 Y 平面（或中心 `60%` ROI — 与 `focus_bench` 对齐，先核对 `sharpness.hpp` API）计算 `laplacian_var`、`tenengrad`、`low_texture` 与单帧 `cpu_us`（`std::chrono::steady_clock`）。
   - 将第 1 帧有效采集的 Y 平面保存为 `sample.pgm`（`P5\n<w> <h>\n255\n` + 紧凑逐行 Y 字节，注意按 `stride` 去除行填充）。
   - 输出 `samples.csv`，表头：`frame_id,pts_ns,distance_m,label,laplacian_var,tenengrad,low_texture,cpu_us`。
   - 统计 `FrameLease` 借还平衡（`borrowed == returned && outstanding == 0 && duplicate_returns == 0`）与 `fd_start`/`fd_end`（`/proc/self/fd`），写入 `summary.json`。
3. **CMakeLists.txt**：在 `if(POCKET_ENABLE_X5_SDK)` 内新增：
   ```cmake
   add_executable(pocket_p7a_capture src/app/p7a_capture.cpp src/media/x5_camera.cpp)
   target_link_libraries(pocket_p7a_capture PRIVATE pocket_imaging pocket_x5_sensors
       "${x5_cam}" "${x5_vpf}" "${x5_hbmem}")
   ```
   （若 `x5_camera.cpp` 需要其他库，请对照 `pocket_vision_bench` 补齐链接。）

---

## 任务 2：`scripts/field/eval_p7a_focus.py`

纯 Python 标准库 CLI：`--input-dir <root> --out <dir>`：
1. 递归扫描 `<root>` 下所有 `samples.csv`（至少 1 个，否则非零退出）。
2. 严格校验表头 `frame_id,pts_ns,distance_m,label,laplacian_var,tenengrad,low_texture,cpu_us` 与每行有限数值（`math.isfinite`）、合法 `label`（`sharp`/`blur`/`low_texture`）与合法物距（`0.5`/`1`/`2`/`3`）。
3. 将 `low_texture` 样本单独计数分离，不混入 `sharp`/`blur` 混淆矩阵；若缺少 `sharp` 或 `blur` 样本则 fail-closed 非零退出。
4. 在 `sharp` 与 `blur` 的 `laplacian_var` 候选阈值（所有样本均值/中点）中搜索最大化 `balanced_accuracy`（平局时最大化 `tn` / 最小化 `false_reject_rate`）的最佳阈值。
5. 输出 `<out>/focus.csv`（含 `predicted` 与 `correct` 列）与 `<out>/summary.json`，包含：
   - `threshold`, `tp`, `fn`, `fp`, `tn`, `balanced_accuracy`, `false_reject_rate`, `low_texture_count`, `total_samples`, `avg_cpu_us`
   - `distances_covered`（有序列表）与 `distance_shortfall`（缺失档位）
   - `sample_requirement_met`（`sharp >= 30 and blur >= 30 and len(distances_covered) == 4`）
   - `per_distance_stats`（每档物距的 `sharp_count`, `blur_count`, `low_texture_count`, `balanced_accuracy`, `sharp_median_var`, `blur_median_var`）

---

## 任务 3：`scripts/field/batch_p3_eval.py`

纯 Python 标准库 CLI：`--clips-dir <dir> --video-eval <bin> --out <dir> [--dry-run]`：
1. 要求 `<clips-dir>/clips.csv` 存在，表头至少含：`clip_id,category,split,path,fps,select_frame`（可选 `width,height` 默认 `640,360`）。
2. 6 类合法 `category`：`single`, `standup`, `turn`, `crossing`, `occlusion`, `exit`；合法 `split`：`train`, `eval`。
3. 严格检查：
   - 不允许重复 `clip_id` 或同一 `path` 同时出现在 `train` 和 `eval`（fail-closed 非零退出）；
   - 统计 `categories_present` / `missing_categories` / `eval_categories_missing`（6 类均需至少 1 段 `eval`）；
   - 在非 `--dry-run` 模式下，校验视频文件与 `--video-eval` 可执行文件存在。
4. 对每个 `eval` 片段生成 3 种 `P3-B` 节奏评测命令（`normal`, `skip2`, `stall300`）：
   - 通过 `ffmpeg -nostdin -i <clip> -vf scale=<w>:<h> -pix_fmt nv12 -f rawvideo -` 管道喂给 `pocket_video_eval`（先只读检查 `src/app/video_eval.cpp` 确认真实 CLI 参数名称，不要猜测参数！）；
   - `--dry-run` 模式不执行 `ffmpeg`/`video_eval`，而是写出完整计划 JSON 到 `<out>/p3_plan.json` 并返回退出码 `0`；
   - 实际运行模式汇总每条片段/节奏的 `events.json` 到 `<out>/tracks_summary.csv` 与 `<out>/p3_summary.json`（含 `false_authorizations`, `expired_overrides`, `revivals_after_revoke`, `occlusion_recoveries`, `crossings`）。

---

## 任务 4：`tests/test_field_tools.py`

纯 Python 标准库 `unittest` 测试：
1. `eval_p7a_focus.py`：
   - 完美可分 4 档（每档 10 sharp + 10 blur）+ 5 `low_texture` → `balanced_accuracy == 1.0`, `false_reject_rate == 0.0`, `low_texture_count == 5`, `sample_requirement_met == True`；
   - 样本不足（仅 2 档、少于 30）→ `sample_requirement_met == False` 且 `distance_shortfall` 正确；
   - 异常输入（缺 CSV、坏表头、`NaN`、缺 `blur`）→ fail-closed 非零退出。
2. `batch_p3_eval.py`：
   - 完整 6 类 `train`/`eval` 清单在 `--dry-run` 下生成 6×3=18 条命令（`p3_plan.json`），零重复；
   - `train`/`eval` 路径重叠或重复 `clip_id` → fail-closed 非零退出；
   - 缺少必填列或非法 `category` → fail-closed 非零退出。

## 完成标准
- 仅修改上述指定文件；完成后输出简明改动清单与 `python -B -m unittest tests/test_field_tools.py -v` 预期说明供 Antigravity 执行验证与 X5 编译。
