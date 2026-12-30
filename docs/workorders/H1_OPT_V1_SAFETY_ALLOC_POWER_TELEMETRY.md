# Stage H1 (Opt-v1): Measurement Integrity, Safety Fixes, Allocation Elimination & Power Telemetry

- **Status**: DISPATCHED
- **Baseline**: `77d750a` (`v0.9.0`, `main`)
- **Tier**: `L3-high` (`execute`) → `L4-high` (`readonly` audit)
- **Strict Boundaries**:
  - Do NOT touch, edit, or stage `docs/site/**`, `docs/EdgeVision-Pocket-Phase0/**`, `scripts/pocket_workflow.py`, `tests/test_pocket_workflow.py`, `configs/hardware/hardware.yaml`, or `outputs/`.
  - Zero warning suppressions under strict GCC `-O3 -Wall -Wextra -Werror`.
  - Keep full backward compatibility for existing public APIs/CLI flags.

## 1. System Power & Thermal (`V1-P`)

1. **`PowerThermalSampler` (`src/system/power_thermal_sampler.{hpp,cpp}` + `tests/system/test_power_thermal_sampler.cpp`)**:
   - Pure C++17 read-only sampler supporting configurable root path (default `""` for Linux `/proc` & `/sys`, injectable temp directory for deterministic unit tests!).
   - Reads and computes deltas cleanly:
     - CPU utilization (`cpu` line from `/proc/stat` delta, `std::optional<double>` in `[0, 100]`)
     - CPU frequency (`cpufreq/policy0/scaling_cur_freq` or `cpu0/cpufreq/scaling_cur_freq`, `std::optional<std::uint64_t>` kHz)
     - BPU ratio (`/sys/devices/system/bpu/bpu0/ratio`, `std::optional<double>` in `[0, 100]`)
     - Max SoC temperature across `/sys/class/thermal/thermal_zone*/temp` (millidegrees `/ 1000.0`, `std::optional<double>` °C)
     - Electrical power from `/sys/class/hwmon/hwmon*/power*_input` (microwatts `/ 1e6`, `std::optional<double>` W) — **strictly `std::nullopt` if absent or malformed, NEVER fabricated `0.0`!**
   - Malformed/unreadable single file must never throw or corrupt other fields.
   - Register `test_power_thermal_sampler` in `CMakeLists.txt` (both `BUILD_TESTING` and link `pocket_system` static library or direct source).
2. **1 Hz Cached System Stats in `web/server.py`**:
   - Cache `/proc` / FD / thermal / disk reads for `1.0 s` TTL inside `web/server.py` (check `552-572` range) instead of re-reading on every HTTP status poll.
3. **Bridge Event/Deadline Wait & Eco EIS Skip (`src/app/studio_bridge.cpp`)**:
   - Replace tight fixed `10 ms` sleep/poll with wakeup/deadline-bounded wait using a `condition_variable` or shorter-work-avoiding timeout bounded by the next telemetry deadline (never starve stdin commands or shutdown `interrupted`).
   - On Eco-skipped frames (`!infer_this_frame`), skip `update_eis()` when `!eis_enabled_` (or already idle with no stabilized consumer); keep existing behavior when EIS is actively enabled and recording/following.
4. **Fix `scripts/field/bench_eco_and_pose.py` (`tests/test_field_tools.py`)**:
   - Retain stale `>150 ms` samples in latency statistics (do NOT drop them before computing P50/P95/max!), and count `stale_samples`.
   - Require `infer_frames` delta > 0 AND `jpeg_frames` delta > 0 (plus non-empty elapsed duration) for `eco_verified=true` — frozen inference/JPEG counters must NEVER pass Eco verification.
   - Add regression tests in `tests/test_field_tools.py` proving frozen counters fail `eco_verified` and a `151 ms` sample appears in latency stats.

## 2. Memory, Bandwidth & Inference (`V1-M`)

1. **Zero-Alloc `LatestSlot<T>` (`src/common/latest_slot.hpp`)**:
   - Replace `std::make_unique<T>` on every `publish()` with in-place `std::optional<T>` storage + move/swap (zero heap allocations in steady-state `publish()`/`take()`!). Keep thread-safety and public method signatures identical.
2. **`FramePool` Telemetry & Optional Prewarm (`src/common/frame_pool.hpp`, `tests/common/test_frame_pool.cpp`)**:
   - Add `struct FramePoolStats { std::uint64_t outstanding = 0; std::uint64_t peak_outstanding = 0; std::uint64_t pool_misses = 0; std::uint64_t overflow_allocs = 0; };` and `FramePoolStats stats() const;`.
   - Add optional `bool prewarm = false` constructor param (default `false` so existing callers behave identically) that pre-allocates `capacity` backing buffers up front.
   - Keep frame lifetime strictly valid even after `FramePool` destruction (existing contract).
   - Extend `tests/common/test_frame_pool.cpp` to verify `outstanding`, `peak_outstanding`, `pool_misses`, `overflow_allocs`, prewarm zero-miss path, and post-pool-destruction safety.
3. **Zero-Copy `PreviewJob` in `src/app/studio_bridge.cpp`**:
   - Change `PreviewJob` to store `FramePtr frame;` instead of copying `345,600` bytes of NV12 (`slot.nv12 = ...`) under `mutex_`.
   - Keep the separate `stabilized` reusable buffer inside `PreviewJob` for EIS crop/resize output.
   - Preserve latest-only semantics (previous `FramePtr` released cleanly outside critical section when overwritten or finished).
4. **Zero-Alloc `ByteTracker::update_into` (`src/tracking/byte_tracker.{hpp,cpp}`, `src/app/studio_bridge.cpp`, `src/app/p_bench.cpp`)**:
   - Add `void update_into(const std::vector<Detection>& detections, std::uint64_t ts_ns, std::vector<TrackedObject>& out);` reusing `out` capacity (`out.clear()` instead of constructing a fresh vector per frame).
   - Keep existing `std::vector<TrackedObject> update(...)` calling `update_into` for backward compatibility.
   - Switch `studio_bridge.cpp` and `p_bench.cpp` hot loops to `update_into`.
5. **Single-Pass `scripts/field/batch_p3_eval.py` (`tests/test_field_tools.py`)**:
   - Run each clip through `pocket_video_eval` **once** (not 3 separate BPU passes!), explicitly passing `--detector-mode pose`, and read all 3 replay modes (`normal`, `skip2`, `stall300`) from the single `summary.json` artifact (`−66.7%` offline BPU passes). Update tests in `tests/test_field_tools.py`.

## 3. Gimbal Stability & Visual Servo (`V1-C`)

1. **P0 Soft-Limit Immediate-Zero Contract (`web/gimbal_controller.py`, `tests/test_studio_server.py`, `tests/test_gimbal_controller.py`)**:
   - Retain smooth approach tapering *strictly inside* the permitted envelope.
   - The moment **either** axis triggers its soft-limit guard, immediately output `(0.0, 0.0)` on **both** axes, reset shaping state, and preserve the XF `90 90 90` yaw-hold (in `FOLLOW`/`ARMED`/`PRESET`) vs `90 90 00` observe/recenter distinction!
   - Update `tests/test_studio_server.py` (around line 1330 where independent-axis output was previously accepted) and add regression tests for `+pitch`, `-pitch`, `+yaw`, `-yaw`, diagonal motion, and hitting a soft limit while shaping nonzero rates.
2. **State-Aware Continuous Hysteresis Deadzone (`src/control/visual_servo.cpp`, `tests/servo/test_visual_servo.cpp`)**:
   - When `smooth_deadzone` is enabled:
     - Inactive → enters Active when `magnitude >= outer_deadzone_deg`.
     - Active → stays Active until `magnitude <= inner_deadzone_deg`.
     - When Active, compute continuous ramp scale `std::max(0.0, (magnitude - inner_deadzone_deg) / magnitude)` (so output drops smoothly to zero at `inner_deadzone_deg` instead of jumping/cutting off prematurely at `outer_deadzone_deg`!).
     -Wait: check existing `tests/servo/test_visual_servo.cpp` so no existing contract breaks — verify step behavior at `inner` and `outer` boundaries and confirm zero output when inactive or `<= inner_deadzone_deg`.
   - Add regression tests verifying hysteresis hold between `inner` and `outer` and fewer command reversals on noisy threshold-crossing traces.
3. **Per-Stage UART Timing Instrumentation (`web/gimbal_controller.py`)**:
   - Record rolling per-tick scheduling & write metrics (`scheduled_tick_ns`, `worker_wakeup_ns`, `decision_ns`, `write_begin_ns`, `write_end_ns`, `feedback_received_ns` for latest tick + rolling lateness window) and expose `lateness_p50_ms`, `lateness_p95_ms`, `lateness_p99_ms`, `lateness_max_ms` in `snapshot()`.

## 4. Other Modules — Live Recorder State (`V1-O`)

1. **`VpuStatusSnapshot` (`src/record/vpu_recorder.{hpp,cpp}`, `src/app/studio_bridge.cpp`, `tests/record/test_record_and_snapshot.cpp`)**:
   - Add `enum class VpuState { Idle, Starting, Recording, Draining, Stopped, Failed };` and `struct VpuStatusSnapshot { VpuState state = VpuState::Idle; std::uint64_t encoded = 0; std::uint64_t dropped = 0; std::uint64_t last_pts_us = 0; std::size_t queue_depth = 0; std::string error; };`.
   - Add `VpuStatusSnapshot status() const;` on `VpuRecorder` (thread-safe snapshot without stalling worker!).
   - In `studio_bridge.cpp`:
     - Check the return value of `recorder_.offer(preview)` and stop copying 1080p frames if `recorder_.status().state == VpuState::Failed`.
     - Expose live `state`, `dropped`, `queue_depth`, and `error` inside telemetry `record` JSON object.
   - Add unit test in `tests/record/test_record_and_snapshot.cpp` covering state transitions and failure reporting.

## Verification
- Strict GCC `-O3 -Wall -Wextra -Werror` compliance; zero suppressions.
- List all modified/created files concisely in the final summary.
