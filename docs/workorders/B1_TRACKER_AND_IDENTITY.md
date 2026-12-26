# 工单 B1：迁入升级 `ByteTracker` + `LatestSlot` + `epoch` 主角选择器

> 状态：✅ 离线完成（Docker Release & ASan/LSan 14/14，18/18 合成回放 0 误授权 / 0 复活，提交 `f99f3f4`；待 X5 上电补跑板端 TSan）　·　推荐档位：`L3-med`　·　对应清单：[P3 主角跟踪](../tasks/P3_TRACKING.md)

## 1. 背景与来源声明

从 `EdgeVision-RK` 迁入以下纯 C++17 模块并针对**运动云台相机 + 物理控制安全**升级（只读参考 `E:\WorkFile\RK3588\EdgeVision-RK`，严禁修改 RK 仓库）：
- `EdgeVision-RK/src/inference/detection.hpp` → `src/tracking/detection.hpp`（迁入 `namespace pocket::tracking`）
- `EdgeVision-RK/src/tracking/byte_tracker.{hpp,cpp}` → `src/tracking/byte_tracker.{hpp,cpp}`（**升级**：新增基于单调时钟 `now_ns` 的轨迹过期上限 `max_time_lost_ns` 与时间字段，保留 `frame` 匹配逻辑，修复跳帧/300ms 卡顿仅靠更新次数误保活）
- `EdgeVision-RK/src/common/bounded_queue.hpp` → `src/common/bounded_queue.hpp`（迁入 `namespace pocket::common`，供录像与后续 D2 FIFO-4 对照）

每个迁入文件顶部注释须明确标注来源路径及 Pocket 升级差异。

## 2. 严格文件边界

- **允许新建/修改**：
  - `src/common/bounded_queue.hpp`
  - `src/common/latest_slot.hpp`
  - `src/tracking/detection.hpp`
  - `src/tracking/byte_tracker.hpp`
  - `src/tracking/byte_tracker.cpp`
  - `src/tracking/subject_selector.hpp`
  - `src/tracking/subject_selector.cpp`
  - `tests/identity/test_tracker_identity.cpp`
  - `CMakeLists.txt`
  - `scripts/test_native.sh`（将新增头文件/源码/测试加入 `sha256sum` 检查列表）
- **禁止修改**：`AGENTS.md`、`docs/**`、`src/control/**`、`src/gimbal/**`、`configs/**`。

## 3. 核心设计要求（跨平台纯 C++17，无 Linux 私有依赖）

### 3.1 `pocket::common::LatestSlot<T>`（`src/common/latest_slot.hpp`）
- 线程安全单槽覆写容器，服务于低延迟视觉伺服通路：
  - `bool publish(T item)`：已 `stop()` 则返回 `false`；若槽内已有未消费旧值则直接覆写并自增 `superseded_count()`；在锁外析构被覆盖的旧值（避免持锁执行释放回调）。
  - `bool take(T& out)`：阻塞等待新值或 `stop()`；取出后槽变空；已停止且为空返回 `false`。
  - `std::optional<T> try_take()`：非阻塞取出。
  - `void stop()`：置停止标志、**丢弃未消费旧值**（与 `BoundedQueue::stop()` 排空语义区分，防止取消/停机后旧帧复活！），锁外析构并 `notify_all()`。
  - 提供 `superseded_count()` 与 `published_count()`。

### 3.2 `pocket::tracking::ByteTracker`（`src/tracking/byte_tracker.{hpp,cpp}`）
- 升级接口：`std::vector<TrackedObject> update(const std::vector<Detection>& detections, std::uint64_t now_ns);`（也可保留单调时间递增检查，若 `now_ns` 回退抛或忽略并安全处理，建议明确处理回退）。
- `ByteTrackConfig` 新增 `std::uint64_t max_time_lost_ns = 1'000'000'000;`（1s）。
- 仅在 `last_seen == frame_` 时返回已确认轨迹；丢失轨迹同时检查帧数 `track_buffer` 与真实时间 `now_ns - last_seen_ns <= max_time_lost_ns`，任一超限即淘汰（记入 `removed_`）。
- 防护 `iou()` 除零（并集面积 `<= 0` 时返回 `0.0`）以及宽高 `<= 0` 的异常检测框。

### 3.3 `pocket::tracking::SubjectSelector`（`src/tracking/subject_selector.{hpp,cpp}`）
- **坐标反解 `FrameTransform`**：
  - 字段：`src_w`, `src_h`, `dst_w`, `dst_h`, `pad_x`, `pad_y`, `scale`, `rotate_180`, `mirror_x`。
  - 函数 `std::optional<Point2f> map_preview_to_source(Point2f preview_pt, const FrameTransform& tf)`：按预览 → 去镜像/去 180° 旋转 → 去 padding → 除以 `scale` 精确还原到检测源图坐标；参数非法（如 `scale <= 0` 或落在 padding 黑边/越界）返回 `std::nullopt`。
- **强绑定与状态**：
  - 状态：`Observing` / `Locked` / `Hold`。
  - 选择结果 `SelectStatus`：`Selected` / `NoTarget` / `AmbiguousOverlap` / `OutOfBounds` / `InvalidInput`。
  - 更新结果 `UpdateStatus`：`Ok` / `NotLocked` / `StaleSession` / `StaleEpoch` / `StaleTimestamp` / `Expired` / `AmbiguousCrossing` / `TargetLost`。
- **选人与防误切硬规则**：
  1. `reset_session(std::uint64_t session_id)`：切换会话，递增 `epoch_`，清除绑定。
  2. `select(Point2f preview_pt, const FrameTransform& tf, const std::vector<TrackedObject>& tracks, std::uint64_t now_ns)`：
     - 还原到源图坐标；若无候选框包含该点返回 `NoTarget`；
     - **若命中 `>= 2` 个候选框重叠区域，返回 `AmbiguousOverlap` 且不进入 `Locked`**（禁止盲选最高分！）；
     - 命中唯一候选时，递增 `epoch_`，绑定 `(session_id_, epoch_, track_id)`、记录 `last_seen_ns = now_ns`、进入 `Locked` 并返回 `Selected` 与新 `epoch`。
  3. `cancel()`：递增 `epoch_`，清除目标绑定并回到 `Observing`。
  4. `update(std::uint64_t session_id, std::uint64_t epoch, std::uint64_t obs_ns, std::uint64_t now_ns, const std::vector<TrackedObject>& tracks)`：
     - 必须校验 `session_id == session_id_`、`epoch == epoch_`、`state == Locked`；否则拒绝且不刷新时间（防 `Cancel A → Select B → Late A` 即使 `track_id` 相同且帧龄仅 40ms 也必须返回 `StaleEpoch`！）；
     - 必须校验 `obs_ns > last_obs_ns_`（拒绝乱序与重复帧续命）且 `now_ns >= obs_ns`（时钟非法拒绝）；
     - 观测超龄：`now_ns - obs_ns > max_observation_age_ns`（默认 `150'000'000` ns）→ 立即撤权进入 `Hold`（递增 `epoch_`，清除目标，返回 `Expired`）；
     - 目标缺失：未在当前帧 `tracks` 中找到绑定 `track_id` → 撤权进入 `Hold`（返回 `TargetLost`）；再次出现后不得自动复活，须人工重新 `select()`；
     - 两人交叉歧义：当前帧存在其他轨迹（`other.track_id != locked_id` 且 `other.score >= min_ambiguity_score`）与目标框 `IoU >= ambiguity_iou_thresh`（默认 `0.45f`）→ 立即撤权进入 `Hold`（返回 `AmbiguousCrossing`），**绝不自动切换给旁人**；
     - 全部通过才刷新 `last_obs_ns_ = obs_ns`，并返回合法 `Observation`（含 `session_id`, `epoch`, `obs_ns`, `track_id`, `box`）。
  5. 提供 `current_observation()` 只读查询接口：**重复读取绝不刷新时间戳或延长有效期**。

## 4. 离线单元测试与集成

- 新建 `tests/identity/test_tracker_identity.cpp`（纯 C++17，注册为 CTest `tracker_identity`）：
  1. `FrameTransform` 点选反解测试（正常、letterbox 补边、padding 区域外拒选、`rotate_180`、`mirror_x`、组合变换）；
  2. `NoTarget` / `AmbiguousOverlap` / 唯一命中测试；
  3. **关键安全回归**：`Select A → Cancel → Select B (reused track_id!) → Late A (age 40ms)` 必须返回 `StaleEpoch` 且不覆盖 B；误授权 = 0、取消后复活 = 0；
  4. **6 类合成回放场景**（单人、起立、转身、两人交叉、完全遮挡、离场）× **3 种节奏**（30fps 正常、隔帧 15fps、插入 300ms 停顿），断言：交叉不误换人、300ms 停顿触发 `Expired`、离场/遮挡触发 `TargetLost`、恢复后无自动复活；
  5. 重复帧 / 乱序帧不续命，重复读取不续命；
  6. `LatestSlot` 多线程覆盖与 `stop()` 唤醒/丢弃旧值测试；`BoundedQueue` 基本推拉与 `DropOldest` 计次测试。
- 在 `CMakeLists.txt` 中将 `byte_tracker.cpp`、`subject_selector.cpp` 编入 `pocket_core` 或独立静态库 `pocket_tracking`，链接 `Threads::Threads` 并在主机/板端均可构建运行。
- 编译要求：`-Wall -Wextra -Werror`，`Release` + `ASan/LSan` 全绿（由主会话在 Docker 执行验证）。
