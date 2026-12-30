# Stage H2 (Opt-v2): Adaptive Power/Thermal Governor, Hot-Kernel Opts, Jerk-Limited Control & Time-Aware 3A

- **Status**: DRAFT (dispatch after H1 commit)
- **Tier**: `L3-high` (`execute`) → `L4-high` (`readonly` audit)
- **Strict Boundaries**:
  - Do NOT touch, edit, or stage `docs/site/**`, `docs/EdgeVision-Pocket-Phase0/**`, `scripts/pocket_workflow.py`, `tests/test_pocket_workflow.py`, `configs/hardware/hardware.yaml`, or `outputs/`.
  - Zero warning suppressions under strict GCC `-O3 -Wall -Wextra -Werror`.
  - Keep full backward compatibility for existing public APIs/CLI flags.

## 1. Power & Thermal (`V2-P`)

1. **`PowerGovernor` (`src/system/power_governor.{hpp,cpp}` + `tests/system/test_power_governor.cpp`)**:
   - Monotonic deadline-driven multi-tier state machine:
     - `Standby` (0 Hz BPU / 0 Hz JPEG / 0 Hz 3A)
     - `DeepEco` (3 Hz BPU / 2 Hz JPEG / 1 Hz 3A — entered after 10 s empty scene with no lock/recording/preset)
     - `Eco` (10 Hz BPU / 4 Hz JPEG / 2 Hz 3A — entered after 2 s empty scene)
     - `SteadyLocked` (15 Hz BPU / 10 Hz JPEG / 5 Hz 3A — when locked subject stays inside deadzone for > 1.5 s without active recording)
     - `Active` (30 Hz BPU / 10 Hz JPEG / 10 Hz 3A)
     - `Follow` (30 Hz BPU / 10 Hz JPEG / 10 Hz 3A — never degraded to DeepEco)
     - `Recording` (30 Hz BPU / 10 Hz JPEG / 5 Hz 3A — never interrupted by Eco)
   - Cheap subsampled Y-plane motion wakeup helper (`bool frame_motion_wakeup(const uint8_t* y, int w, int h, int stride, ...)`): samples 16×12 grid points comparing mean luma difference against previous sample to wake from `DeepEco` immediately when a subject enters!
   - `ThermalState` (`Normal → Warm → Hot → Critical`) with Schmitt hysteresis (default enter/exit: Warm 70/66°C, Hot 78/74°C, Critical 84/79°C) and minimum dwell time (2 s) preventing oscillation on noisy thermal traces; progressive degradation trims diagnostics → JPEG → optional EIS/sharpness → observing BPU rate, **NEVER reducing 100 Hz UART safety cadence!**
   - Unit test `tests/system/test_power_governor.cpp` verifying state transitions, motion wakeup, thermal hysteresis against noisy sine/jitter trace, dwell enforcement, and recording/follow protection. Register in `CMakeLists.txt`.
2. **Integrate `PowerGovernor` + `PowerThermalSampler` into `src/app/studio_bridge.cpp`**:
   - Sample `PowerThermalSampler` at 1 Hz (zero-overhead cached reading between ticks), feed `PowerGovernor::update(...)`, gate BPU/JPEG/3A cadences via monotonic deadlines, and emit `power_tier`, `thermal_state`, `soc_temp_c`, `cpu_freq_khz`, `bpu_ratio`, `target_bpu_hz` in telemetry JSON (missing sensors emitted as `null`).

## 2. Memory, Bandwidth & Inference (`V2-M`)

1. **Fast `Isp3AEngine` (`src/quality/isp_3a.cpp`)**:
   - Precompute 256-entry `y_luma_lut` (limited & full) and `x_grid` lookup vector to eliminate per-pixel float division (`y * 15 / height`, `x * 15 / width`, `(code - 16) / 219.0f`) inside the hot loop.
   - Maintain numerical parity with existing `tests/quality/test_color_and_3a.cpp`.
2. **Fast `SharpnessEvaluator` (`src/quality/sharpness.cpp`)**:
   - Under `#if defined(__ARM_NEON) || defined(__aarch64__)`, reduce overlapping neighborhood loads inside the 8-pixel inner loop using horizontal `vextq_s16` sliding loads (from 9 unaligned loads per 8 pixels to 3 sliding updates per 8 pixels), preserving 100% bit-exact output!
   - Also hoist/streamline scalar inner-loop address calculation so x86_64 GCC 12 benefits too.
3. **Fast `HorizonEstimator` (`src/stabilization/horizon_estimator.cpp`)**:
   - Replace per-pixel `std::hypot`/`std::sqrt` with squared-gradient magnitude early rejection (`gx*gx + gy*gy < thresh_sq`) before `std::sqrt`/`std::atan2`, skipping low-gradient background pixels while keeping `max_error_deg <= 0.051°`.
4. **Throttled `ReIdMatcher::observe` + Stride-Aware NV12 Overload (`src/tracking/appearance_reid.{hpp,cpp}`, `src/app/studio_bridge.cpp`)**:
   - Add stride-aware `extract_nv12_appearance(..., int stride, ...)` / `observe_strided` / `match_strided` overloads (preserving existing packed overloads).
   - In `studio_bridge.cpp`, throttle `reid_.observe(...)` EMA gallery updates to every 5th frame when stably locked and non-ambiguous (always update immediately on first lock or after reacquisition!).
5. **Add `--opt-bench` to `src/app/p_bench.cpp`**:
   - Run 500 measured iterations for short kernels (`sharpness_y_plane`, `horizon_estimator`, `isp_3a_640x360`, `byte_tracker_update`, `appearance_reid`, `color_grade_scanline`) and emit `p50_us`, `p95_us`, `p99_us`, `max_us` plus `servo_opt` metrics (stationary command RMS, reversals, jerk P95).

## 3. Gimbal Stability & Visual Servo (`V2-C`)

1. **Adaptive Deadzone & Bumpless Anchor Blending (`src/composition/framing_anchor.{hpp,cpp}`, `src/control/visual_servo.{hpp,cpp}`)**:
   - Add rolling anchor-source transition bumpless blending (optional config `enable_source_blend = false` default so existing exact-match tests stay unchanged, enabled in `studio_bridge.cpp` with `blend_tau_s = 0.08f`!) so `EyeMidpoint ↔ FacePartial ↔ ShoulderFallback ↔ HeadSafeBbox` transitions never inject a step kick.
   - Add optional adaptive noise deadzone (`enable_adaptive_deadzone = false` default, enabled in `studio_bridge.cpp`): rolling EMA of `|Δerror|` expands `inner_deadzone_deg` by up to `+1.5°` under noisy keypoint jitter (clamped strictly within safe limits).
2. **Jerk-Limited Motion Shaping (`src/control/visual_servo.{hpp,cpp}`, `web/gimbal_controller.py`)**:
   - Add explicit `accel_yaw_deg_s2_` / `accel_pitch_deg_s2_` state with optional `max_accel_deg_s2` and `max_jerk_deg_s3` shaping on normal `Active` output (`enable_jerk_limit = false` default in `ServoConfig` to preserve existing exact unit tests, enabled in `studio_bridge.cpp` and `web/gimbal_controller.py`!).
   - **CRITICAL SAFETY ORDERING**: ANY hold, cancellation, epoch change, stale observation, or soft-limit trigger MUST bypass shaping immediately, output `{0, 0}`, and clear velocity & acceleration shaping state!
3. **Absolute Monotonic Deadline UART Scheduling (`web/gimbal_controller.py`, `tests/test_gimbal_controller.py`)**:
   - Replace `next_tick` relative-to-actual-tick with absolute monotonic deadline (`due += period`, no catch-up burst if delayed by >1 period; count skipped ticks explicitly).
   - Remove the 25 ms blocking RX wait inside the 10 ms tick loop — use nonblocking/bounded (≤2 ms) receive accumulation with independent 30 ms feedback freshness check.
   - Add unit tests verifying absolute deadline pacing, skipped-tick accounting without burst, and immediate-zero under injected delays.

## 4. Other Modules (`V2-O`)

1. **Time-Aware `Isp3AEngine` (`src/quality/isp_3a.{hpp,cpp}`, `tests/quality/test_color_and_3a.cpp`)**:
   - Add `analyze_timed(..., uint64_t now_ns, ...)` (keeping `analyze(...)` forwarding cleanly with default `dt=1/30s` or `0` fallback!) using `α(Δt) = 1 - exp(-Δt/τ)` for BOTH EV and AWB smoothing so settling times match at 4 / 10 / 30 Hz within ±10%!
   - Add `wb_cast` Schmitt hysteresis (`±4.5` enter / `±2.5` exit), motion-shutter hysteresis (enter `threshold`, exit `0.8 * threshold`), AWB min-neutral-sample confidence gate (default `16`), and scene-cut fast reset (`|Δluma_p50| > 0.25`).
   - Add tests verifying 4/10/30 Hz settling consistency and zero cast oscillation on noisy neutral input.
2. **Single-Read Shared-Condition MJPEG Cache (`web/server.py`, `tests/test_studio_server.py`)**:
   - Cache each newly published JPEG once (stat/mtime check in a single loader) into an immutable `(seq, ts_ns, data)` entry and wake subscribed `/api/stream.mjpg` clients via a shared `threading.Condition` instead of independent 100 ms disk reads per viewer!
   - Add unit test verifying multiple concurrent readers share one cached read per frame sequence.

## Verification
- Strict GCC `-O3 -Wall -Wextra -Werror` compliance; zero suppressions.
- List all modified/created files concisely in the final summary.
