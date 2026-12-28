# E3　Cortex-A55 CPU 与内存性能优化评审单

**2026-12-28　全量 X5 CTest `22/22` 通过，同口径 30 s 实机 A/B 复测通过：`studio_bridge` 主线程 CPU `62.78% → 39.25%`（`−37.5%`）、总 CPU `75.27% → 65.60%`；`record_bench` 峰值/稳态内存 `29,444 → 27,604 KiB`（`−6.2%`）、采集拷贝线程 `17.25% → 14.28%`（`−17.2%`）。**

## 1. X5 同口径 30 s 优化前后 A/B 对照

### 1.1 `pocket_studio_bridge`（实时 ISP + BPU + 清晰度 + JPEG）

| 指标 | 优化前（`f216f8b`） | 优化后（`E3`） | 变化 |
|---|---:|---:|---|
| **主线程 CPU%** | `62.78%` | **`39.25%`** | **`−23.53 pt`（`−37.5%`）** |
| **总进程 CPU%** | `75.27%` | **`65.60%`** | **`−9.67 pt`（`−12.8%`）** |
| 用户态 `utime_s` | `20.89 s` | **`17.35 s`** | `−3.54 s`（`−16.9%`） |
| 内核态 `stime_s` | `1.71 s` | `2.37 s` | `+0.66 s` |
| DNN 6 工作线程合计 | `~9.72%` | `~20.12%` | 见下方备注 |
| `VmRSS` 末值 / `VmHWM` | `18,580` / `22,364 KiB` | **`18,236`** / `22,384 KiB` | `VmRSS −344 KiB` |
| `live.nv12` 冗余写入 | `true`（~3.5 MB/s） | **`false`** | 默认关闭（保留 `--write-nv12`） |
| `live.jpg` 完整性 | `33,201 B` | **`30,743 B`**（`JPG_OK=True`） | `FF D8 ... FF D9` |
| 采集 FPS / `FrameLease` / FD | `29.38` / `1926/1926` / `73` | **`30.18`** / `1928/1928` / `73` | 零泄漏 |
| SoC 末温 | `71.23°C` | **`69.67°C`** | **`−1.56°C`** |

> 备注：主线程释放后，BPU/DNN 工作线程在同 30 s 窗口内 CPU 占比由 `~9.72%` 升至 `~20.12%`、`bpu_ms_p50` 由 `10.24` 变为 `21.42 ms`（反映了进程内调度竞争和更大有效吞吐），整机仍保持 `30.18 FPS` 且总 CPU 与温度同步下降。

### 1.2 `pocket_record_bench`（实时 ISP + BPU + 1080p VPU H.264）

| 指标 | 优化前（`f216f8b`） | 优化后（`E3`） | 变化 |
|---|---:|---:|---|
| **采集+拷贝线程 CPU%** | `17.25%` | **`14.28%`** | **`−2.97 pt`（`−17.2%`）** |
| **总进程 CPU%** | `106.94%` | **`104.43%`** | `−2.51 pt` |
| **`VmRSS` 末值** | `29,444 KiB` | **`27,604 KiB`** | **`−1,840 KiB`（`−6.2%`）** |
| **`VmHWM` 峰值** | `29,444 KiB` | **`27,604 KiB`** | **`−1,840 KiB`（`−6.2%`）** |
| SoC 末温 | `74.36°C` | **`73.43°C`** | **`−0.93°C`** |
| 采集 / BPU / 编码 / 丢帧 | `924 / 923 / 900 / 0` | `914 / 913 / 900 / 0` | `FrameLease 1827/1827`, `FD=105` |

原始数据：[profile_before.json](../../../outputs/edgevision-pocket/E3/baseline/profile_before.json) · [profile_after.json](../../../outputs/edgevision-pocket/E3/after/profile_after.json)。

## 2. 优化内容与 `L4-high` 审计闭环

1. **`src/quality/sharpness.cpp`**：分离边框与内部像素无分支循环，采用 **128 位精确整数中心矩方差**（`L4-high` 抓出 `641×641 Y=255` 均匀 ROI 浮点抵消误差 `3.047e-6`，修复后精确为 `0.0`）。
2. **`src/common/frame_pool.hpp` + `tests/common/test_frame_pool.cpp`**：固定容量复用缓冲池（`weak_ptr<State>` 防池先析构 UAF，超额分配归还直释，明确注释调用方有界队列契约）。
3. **`src/app/studio_bridge.cpp`**：`FramePool` 复用、`JpegPublisher` 持久压缩器（2 像素共享 `(u,v)`）、默认停写 `live.nv12`（可选 `--write-nv12`）、清晰度降频至 10 Hz（`L4-high` 要求下 `subject_lost` 提前上报时强制刷新 JPEG 与清晰度保持帧号一致）、`uint16_t` UV 成对翻转、`poll(15ms)`。
4. **`src/app/record_bench.cpp`**：`1920×1080` NV12 `FramePool`（容量 8）+ 连续 `memcpy` 快路径。
5. **`src/inference/yolo_postprocess.cpp`**：`stride == yolo_width` 单次连续 `memcpy` 快路径 + `candidates.reserve(64)`。

## 3. 回归验证

- **X5 原生全量 CTest（Release，`-Wall -Wextra -Werror`）**：**`22 / 22` 通过**（`16.25 sec`，含 `frame_pool`、`composition_quality`、`yolo_postprocess`、`record_and_snapshot`、`pocket_orchestrator`、`p7b_bench_smoke`）。
- **X5 清理与 SSH 还原**：`TTYS1:FREE`、`CAM_SERVICE:active`、`TMP_AVAIL_MIB:6940`、基线 SSH SHA-256 精确还原，本地临时私钥已删除。
- **排障归档**：已新增 [STAGE_AE_DEBUG_LESSONS.md](../debug/STAGE_AE_DEBUG_LESSONS.md) 并登记到 [debug/INDEX.md](../debug/INDEX.md)（共 5 条新记录）。

[返回路线图](../ROADMAP.md) · [E3 工单](../workorders/E3_PERF_MEM_OPT.md) · [排障索引](../debug/INDEX.md)
