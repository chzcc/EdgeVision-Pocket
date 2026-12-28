# E4　开源视频检测/跟踪/交叉遮挡验证与 Cortex-A55 第二轮 NEON 优化评审单

**2026-12-28　X5 原生 Release 编译与 CTest `23/23` 通过；30 帧真实多人 `vtest.avi` BPU Parity `159/159`（`unmatched=0`、`min_iou=0.999994`、`max_score_difference=0`）；4 段开源视频合计 `3,876` 帧端到端评测完成（`false_authorizations=0`、`expired_overrides=0`、`revivals_after_revoke=0`）；`studio_bridge` 主线程 CPU `39.25% → 8.15%`（较基线 `62.78%` 降 **`87.0%`**）、总 CPU `65.60% → 21.54%`；`record_bench` 总 CPU `104.43% → 98.45%`、`VmRSS/VmHWM 27,604 → 27,076 KiB`。**

> 口径说明：本轮使用开源行人视频在 RDK X5 真实 BPU 上验证检测、多目标跟踪、交叉遮挡恢复与 P3-B 三模式安全联锁，**不等同于**实体相机现场实拍与授权运动的 `P3-A/B/C` 验收。

---

## 1. X5 第二轮 NEON 优化 A/B 性能对照（基线 `f216f8b` → E3 `d4f5be0` → E4）

原始数据：[profile_before.json](../../../outputs/edgevision-pocket/E3/baseline/profile_before.json) · [profile_after.json](../../../outputs/edgevision-pocket/E3/after/profile_after.json) · [profile_e4.json](../../../outputs/edgevision-pocket/E4/profile_e4.json) · [summary.json（vision_bench 30 s）](../../../outputs/edgevision-pocket/E4/vision_live/summary.json)。

### 1.1 `pocket_studio_bridge`（30 s 实机 ISP + BPU + 清晰度 + JPEG）

| 指标 | 基线（`f216f8b`） | E3（`d4f5be0`） | **E4（NEON + 调度）** | E4 vs 基线 |
|---|---:|---:|---:|---|
| **主线程 CPU%** | `62.78%` | `39.25%` | **`8.15%`** | **`−54.63 pt`（`−87.0%`）** |
| **总进程 CPU%** | `75.27%` | `65.60%` | **`21.54%`** | **`−53.73 pt`（`−71.4%`）** |
| 用户态 `utime_s` | `20.89 s` | `17.35 s` | **`5.06 s`** | `−75.8%` |
| 内核态 `stime_s` | `1.71 s` | `2.37 s` | **`1.44 s`** | `−15.8%` |
| DNN 6 工作线程合计 | `9.72%` | `20.12%` | **`7.62%`** | `−2.10 pt` |
| `bpu_ms_p50` | `10.235 ms` | `21.421 ms` | **`17.883 ms`** | 较 E3 `−16.5%` |
| `VmRSS` 末值 / `VmHWM` | `18,580` / `22,364 KiB` | `18,236` / `22,384 KiB` | `18,236` / `22,384 KiB` | 稳态零泄漏 |
| 采集 FPS / `FrameLease` / FD | `29.381` / `1926/1926` / `73` | `30.175` / `1928/1928` / `73` | **`30.020`** / `2056/2056` / `73` | 零泄漏 |
| SoC 末温 | `71.23°C` | `69.67°C` | **`66.50°C`** | **`−4.73°C`** |

### 1.2 `pocket_record_bench`（1080p VPU H.264 + BPU，`4..24 s` 稳态采样窗口）

| 指标 | 基线（`f216f8b`） | E3（`d4f5be0`） | **E4（`detection` 池化 + NEON）** | E4 vs 基线 |
|---|---:|---:|---:|---|
| **总进程 CPU%** | `106.94%` | `104.43%` | **`98.45%`** | **`−8.49 pt`（`−7.9%`）** |
| **推理线程 CPU%** | `32.63%` | `32.60%` | **`28.07%`** | **`−4.56 pt`（`−14.0%`）** |
| **采集+拷贝线程 CPU%** | `17.25%` | `14.28%` | **`13.94%`** | **`−3.31 pt`（`−19.2%`）** |
| **`VmRSS` 末值 / `VmHWM` 峰值** | `29,444` / `29,444 KiB` | `27,604` / `27,604 KiB` | **`27,076`** / **`27,076 KiB`** | **`−2,368 KiB`（`−8.0%`）** |
| 编码 / 丢帧 / `FrameLease` / FD | `900` / `0` / `1847/1847` / `105` | `900` / `0` / `1827/1827` / `105` | `900` / `0` / `1837/1837` / `105` | 零泄漏 |
| SoC 末温 | `74.36°C` | `73.43°C` | **`68.60°C`** | **`−5.76°C`** |

> 备注：首轮 `e4_profile.py` 在 `sleep(5)+30s` 后采样踩到 `record_bench` 退出导致 CPU 字段记为 `0.0%`，已通过 `e4_rb_profile.py`（`4..24 s` 稳态窗口，见 `E4-PROF-001`）独立复测并合并至 `profile_e4.json`。

### 1.3 `postprocess_ms` 与 `schedutil` DVFS 实测解释

| 工作负载 | `letterbox_ms` P50 | `infer_ms` P50 | `postprocess_ms` P50 | `total_ms` P50 | CPU 频率状态 |
|---|---:|---:|---:|---:|---|
| C1 基线 `vision_bench`（60 s 实况） | `0.20 ms` | `13.69 ms` | `17.65 ms` | `64.68 ms` | 未采样 |
| C3 向量化 `vision_bench`（15 s 实况） | — | `21.42 ms` | `9.98 ms` | `64.78 ms` | 未采样 |
| **E4 `vision_bench`（30 s 实况，CPU `72.44%`）** | `0.286 ms` | `21.367 ms` | **`8.678 ms`** | **`63.298 ms`** | 30 FPS 节拍下 `schedutil` 降频至 **`300 MHz`** |
| **E4 `video_eval`（无节拍满速流，4 段视频）** | **`0.077–0.092 ms`** | **`9.270–9.327 ms`** | **`1.873–2.036 ms`** | **`11.263–11.455 ms`** | 连续负载升频至 `1.5 GHz` |

`e4_rb_profile.py` 实测确认 X5 默认调度器为 **`schedutil`（`300 MHz – 1.5 GHz`）**：稳态 30 FPS 下 CPU 频率从 `1500000 kHz` 逐步降至 `1200000` → `600000` → **`300000 kHz`**（20 个采样点中后 13 点均在 `300 MHz`），解释了 30 FPS 实况 `postprocess_ms` 为 `8.68 ms` 而满速 `video_eval` 仅 `1.87–2.04 ms`（较 C3 `9.98 ms` 降 **`−79.6%`~`−81.2%`**，较 C1 `17.65 ms` 降 **`−88.5%`~`−89.4%`**）的根本原因。

---

## 2. 真实多人 BPU Parity 与空场误检采样

- **30 帧 `vtest.avi` BPU Parity**：`pocket_vision_bench --parity` 对照系统 NumPy `1.26.4` 参考 `scripts/p2/detect.py` → **`matched=159`、`unmatched=0`、`min_iou=0.999994`、`max_score_difference=0`**。
- **30 s 空场实况检测率**（`vision_live/detection_stats.json`，P2-C 参考数据）：`899` 帧中 `3` 帧有检测框（`3` 个框），占比 **`0.3337%`**（`29.923 FPS`，`FD 73→73`，`FrameLease 1798/1798`）。

---

## 3. 4 段开源视频端到端评测（检测 / 跟踪 / 交叉遮挡 / P3-B 安全回放）

原始汇总：[vtest/events.json](../../../outputs/edgevision-pocket/E4/eval/vtest/events.json) · [people-detection/events.json](../../../outputs/edgevision-pocket/E4/eval/people-detection/events.json) · [face-demographics-walking-and-pause/events.json](../../../outputs/edgevision-pocket/E4/eval/face-demographics-walking-and-pause/events.json) · [one-by-one-person-detection/events.json](../../../outputs/edgevision-pocket/E4/eval/one-by-one-person-detection/events.json)。

| 视频 | 帧数 / FPS | 总检测 / 有人帧 / 唯一 ID | 遮挡恢复（最大 gap） | 交叉事件（峰值 IoU / 双存活） | P3-B 三模式安全（错授权 / 过期覆盖 / 复活） | `stall300` 注入 |
|---|---:|---:|---:|---:|---:|---|
| `vtest.avi` | `795` / `10` | `4,471` / `795` / `32` | **`54` 次**（最大 `9` 帧 / `1000 ms`） | **`6` 次**（最高 `0.422` / **`6/6`**） | **`0 / 0 / 0`** | ✅ 已注入并 `expired` |
| `people-detection.mp4` | `596` / `12` | `385` / `214` / `7` | **`8` 次**（最大 `3` 帧 / `333 ms`） | **`1` 次**（峰值 `0.321` / **`1/1`**） | **`0 / 0 / 0`** | ⚠️ 未触发（f25 提前 `target_lost`） |
| `face-demographics-walking-and-pause.mp4` | `1,091` / `12` | `1,109` / `670` / `7` | `0` 次 | **`3` 次**（最高 `0.287` / **`3/3`**） | **`0 / 0 / 0`** | ✅ 已注入并 `expired` |
| `one-by-one-person-detection.mp4` | `1,394` / `10` | `1,060` / `1,060` / `6` | **`1` 次**（`1` 帧 / `200 ms`） | `0` 次 | **`0 / 0 / 0`** | ✅ 已注入并 `expired` |

> 关键帧目检（Pillow 叠框 JPEG，位于 `outputs/edgevision-pocket/E4/eval/<clip>/keyframes_jpg/`）：`vtest` [f0162_cross_p0.42.jpg](../../../outputs/edgevision-pocket/E4/eval/vtest/keyframes_jpg/f0162_cross_p0.42.jpg)、[f0351_lost_id6.jpg](../../../outputs/edgevision-pocket/E4/eval/vtest/keyframes_jpg/f0351_lost_id6.jpg)、[f0360_recov_id6_g9.jpg](../../../outputs/edgevision-pocket/E4/eval/vtest/keyframes_jpg/f0360_recov_id6_g9.jpg) 验证了灯柱/行人遮挡期间 `ID 6` 跨越 9 帧完整恢复，以及多人交叉后 `ID 4 / ID 7` 双目标 ID 保持。

### 视频来源与许可证清单

清单文件：[MANIFEST.json](../../../outputs/edgevision-pocket/E4/videos/MANIFEST.json)（均保存于仓外 `outputs/`，未提交视频二进制至 Git）：

| 文件名 | 来源 | 许可证 | 大小 (B) | SHA-256（前 12 位） |
|---|---|---|---:|---|
| `vtest.avi` | `opencv/opencv samples/data/vtest.avi` | Apache-2.0 | `8,131,690` | `45cddc9490be` |
| `people-detection.mp4` | `intel-iot-devkit/sample-videos` | CC-BY-4.0 | `5,482,579` | `18ffe8672d74` |
| `face-demographics-walking-and-pause.mp4` | `intel-iot-devkit/sample-videos` | CC-BY-4.0 | `9,406,029` | `d88ab9aa0363` |
| `one-by-one-person-detection.mp4` | `intel-iot-devkit/sample-videos` | CC-BY-4.0 | `3,291,918` | `a5964aa25909` |

---

## 4. 代码改动、`L4-high` 审计闭环与验证

- **核心优化**：
  1. `src/inference/yolo_postprocess.{hpp,cpp}`：ARM64 NEON 融合有限值检查 + 单遍 `classes` 扫描（严格保持 class-0 平手语义）；拆分一次性 letterbox padding 初始化与逐帧拷入；新增 NEON `rotate_nv12_180`（含 `uintptr_t` 部分重叠区间拒绝）。
  2. `src/inference/bpu_yolo.cpp`：初始化时一次性写入并 flush letterbox padding，消除每帧 `268.8 KB × 30 FPS` 冗余 `memset`。
  3. `src/app/studio_bridge.cpp`：接入 NEON `rotate_nv12_180`；主循环调整为先取帧处理再 `poll(0/10)`。
  4. `src/app/record_bench.cpp`：`detection` 流接入 `FramePool`（容量 4）。
  5. `src/tracking/track_eval.{hpp,cpp}` + `src/app/video_eval.cpp` + `tests/identity/test_track_eval.cpp`：纯 C++17 跨平台跟踪/遮挡/交叉/P3-B 三模式安全评测引擎与 X5 BPU 管道评测工具。
- **`L4-high` 审计闭环（0 BLOCKER，3 MAJOR，4 MINOR 全修复）**：补齐 `stall_injected`、`revoke_probes_attempted`、`has_authorized_observation` 独立字段；增加独立竞争框歧义断言及 `StaleEpoch → NotLocked` 严格校验；输入顺序校验提前至 `lower_bound` 之前；补充 `-0.0f` / subnormal / 重叠缓冲区回归测试。
- **X5 回归与清理**：Release（`-Wall -Wextra -Werror`）零错误；原生全量 CTest **`23 / 23` 通过**（`16.45 sec`）；`SSH_LINES:1`、`SSH_SHA:4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3`、`CAM_SERVICE:active`、`TTYS1:FREE`、`TMP_AVAIL_MIB:6937`。

[返回路线图](../ROADMAP.md) · [E4 工单](../workorders/E4_VIDEO_EVAL_AND_NEON_OPT.md) · [排障索引](../debug/INDEX.md)
