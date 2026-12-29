# Workorder F5 — Zero-Return Hardware-Protocol Fix, Anti-Jitter Smooth Deadzone, Long-Horizon Persistent Tracking, F4 Minor Closure, No-Gimbal Bench & Pose Video Eval

## 0. Hard Constraints & Boundaries (READ FIRST)
1. **Repository root**: `E:\WorkFile\RK3588\EdgeVision-Pocket`.
2. **100% Offline Execution**: Both the RDK X5 board (`192.168.1.130`) and the C-20T gimbal are **powered OFF**. Do **NOT** run SSH, SCP, or any on-board commands, and do **NOT** touch `/dev/ttyS1`.
3. **NEVER touch, edit, delete, or stage**:
   - `docs/site/**`
   - `docs/EdgeVision-Pocket-Phase0/**`
   - `scripts/pocket_workflow.py`
   - `tests/test_pocket_workflow.py`
   - `configs/hardware/hardware.yaml` (`motion_authorized: false` MUST stay untouched)
   - `docs/tasks/P0..P8`
   - `../EdgeVision-RK/**` or `../先飞云台/**`
4. **Environment & Verification**:
   - Do **NOT** search Windows drives for C++ compilers, Docker, WSL, or SSH. Native C++ build/CTest will run later once RDK X5 is powered back on.
   - Ensure all C++ changes compile cleanly under GCC 11.2.0 aarch64 with `-O3 -Wall -Wextra -Werror` (`-std=c++17`), zero unused parameters/variables, zero sign-compare warnings, zero missing switch cases, zero uninitialized fields.
   - Locally run ONLY: `python -B -m unittest discover -s tests -p "test_*.py" -v` (all Python tests must pass 100%, zero failures).
5. **Safety Invariants (Non-Negotiable)**:
   - `OBSERVE`, `RECENTERING`, `disarm()`, `estop`, `quiesce()`, UART error fallback, and shutdown MUST strictly emit `(0.0, 0.0)` with `ctrl_hex == "90 90 00"` (`lock_yaw=False`).
   - `SelfieSelector` and `GestureRecordController` remain `authorizes_gimbal_motion == false`; `EisStabilizer` remains `feeds_back_to_gimbal == false`.
   - UART safety (`unsafe UART feedback` / `UART feedback stale >= 30 ms`) MUST NEVER be relaxed.
   - `--no-gimbal` MUST guarantee `SerialPort()` is never instantiated (`/dev/ttyS1` never opened) and all gimbal motion endpoints return HTTP `403`.

---

## 1. Package A (P0) — Fix C-20T "到位回原点 + 重复抖动" Hardware-Protocol Bug
**File**: `web/gimbal_controller.py`

### Root Cause
`request_frame(yaw_dps=0.0, pitch_dps=0.0)` sets byte 10 (`yaw_ctrl`) to `0x90 if yaw or pitch else 0` (`90 90 00`).
On 先飞 C-20T (XF(A5) V1.0.4), `yaw_ctrl = 0x00` commands **Yaw Follow / Return-to-Zero** (`mtr_yaw -> 0°`), whereas `yaw_ctrl = 0x90` with `yaw = 0` (`90 90 90`) **locks/holds current yaw angle at 0.0 °/s**.
Consequently, whenever `FOLLOW` enters the deadzone (`(0.0, 0.0)`), or `ARMED` releases a jog, or `PRESET` settles at a waypoint, sending `90 90 00` drives yaw back toward `0°`, pushing the tracked subject out of the deadzone and creating an infinite "到位 → 回原点 → 抖动" loop.

### Exact Changes
1. Update `request_frame`:
   ```python
   def request_frame(yaw_dps=0.0, pitch_dps=0.0, *, lock_yaw=False):
       yaw = round(max(-MAX_RATE, min(MAX_RATE, yaw_dps)) * 10)
       pitch = round(max(-MAX_RATE, min(MAX_RATE, pitch_dps)) * 10)
       yaw_ctrl = 0x90 if (lock_yaw or yaw or pitch) else 0x00
       body = (b"\xa9\x5b\x00\x00" + struct.pack("<BhBhBh", 0x90, 0, 0x90, pitch, yaw_ctrl, yaw) + bytes(25))
       return body + crc16(body)
   ```
2. Update `SerialPort.write(self, frame)`:
   - Treat both zero-rate frames (`request_frame()` and `request_frame(lock_yaw=True)`) as zero-rate hold frames:
     ```python
     if unexpected and frame not in (request_frame(), request_frame(lock_yaw=True)):
         raise OSError("unexpected UART bytes before request")
     ```
3. Update `GimbalController`:
   - In `tick()`: compute `lock_yaw = self.state in ("ARMED", "FOLLOW", "PRESET")` AFTER `_command()`, `jitter_hold`, and `_pre_write_valid()` (so if `_pre_write_valid()` or `_command()` revokes to `OBSERVE`, `self.state` is `"OBSERVE"` and `lock_yaw` is automatically `False` -> `90 90 00`!). Build packet with `packet = request_frame(*self.output, lock_yaw=lock_yaw)`.
   - In `jog()` (when `not any(rates)`), `follow()` (when `entering`), and `preset()` (when `entering`): set `self.ctrl_hex = "90 90 90"` (matching active yaw-hold state).
   - Keep `_revoke()` (`OBSERVE` / `RECENTERING` / `disarm` / `estop` / `quiesce`) strictly setting `self.ctrl_hex = "90 90 00"`, and keep error/exit `self.port.write(request_frame())` strictly `lock_yaw=False` (`90 90 00`).

---

## 2. Package B (P0) — Smooth Deadzone Ramp & Wider Anti-Jitter Thresholds
**Files**: `src/control/visual_servo.hpp`, `src/control/visual_servo.cpp`, `src/app/studio_bridge.cpp`

### Root Cause
Currently `VisualServo` uses `inner_deadzone_deg = 0.8°`, `outer_deadzone_deg = 1.8°`, `kp_yaw = 2.2`, `kp_pitch = 2.0`, and outputs `kp * angle` directly upon crossing `outer_deadzone_deg`, creating a discontinuous step jump (`0 -> 4.0+ °/s`) right at the deadzone boundary and micro-hunting around breathing/pose noise.

### Exact Changes
1. `src/control/visual_servo.hpp`:
   - Add `bool smooth_deadzone{false};` to `ServoConfig` (default `false` so all existing P4/P6 unit tests retain exact behavior).
2. `src/control/visual_servo.cpp`:
   - Inside `VisualServo::compute()`, after checking `if (!active_)`, apply radial deadzone subtraction when `c.smooth_deadzone` is enabled:
     ```cpp
     double err_yaw = error->yaw_deg;
     double err_pitch = error->pitch_deg;
     if (c.smooth_deadzone && magnitude > 0.0) {
         const double eff = std::max(0.0, magnitude - c.inner_deadzone_deg) / magnitude;
         err_yaw *= eff;
         err_pitch *= eff;
     }
     ```
   - Pass `err_yaw` and `err_pitch` to `rate(...)` instead of `error->yaw_deg` / `error->pitch_deg` (keeping `output.yaw_err_deg` and `output.pitch_err_deg` reporting raw angular error).
3. `src/app/studio_bridge.cpp`:
   - In `servo_config()`:
     - `config.inner_deadzone_deg = 2.2;`
     - `config.outer_deadzone_deg = 4.2;`
     - `config.kp_yaw = 1.6;`
     - `config.kp_pitch = 1.5;`
     - `config.smooth_deadzone = true;`
   - In `anchor_config()`:
     - Check `src/composition/framing_anchor.hpp` for exact field names on `AnchorConfig` and set `min_cutoff_hz = 0.8f;` and `beta = 0.025f;` (or the exact matching fields).

---

## 3. Package C (P0) — Long-Horizon Persistent Tracking ("长期有效，不能一会就断触")
**Files**: `src/tracking/subject_selector.hpp`, `src/tracking/subject_selector.cpp`, `src/tracking/appearance_reid.hpp`, `src/tracking/appearance_reid.cpp`, `src/app/studio_bridge.cpp`, `web/gimbal_controller.py`, `web/app.js`

### Exact Changes
1. `src/tracking/subject_selector.{hpp,cpp}`:
   - Add `std::uint64_t crossing_grace_ns = 0;` to `SelectorConfig` (default `0` preserves all existing unit tests).
   - Add private fields `bool has_crossing_since_{false}; std::uint64_t crossing_since_ns_{0};`, reset both in `revoke()` and `observe()`.
   - In `update()`: when `ambiguous(*target, tracks, config_)` is true:
     - If `config_.crossing_grace_ns == 0`: immediately `return hold(UpdateStatus::AmbiguousCrossing);`.
     - Else:
       - If `!has_crossing_since_`: set `has_crossing_since_ = true; crossing_since_ns_ = now_ns;`.
       - If `now_ns < crossing_since_ns_ || now_ns - crossing_since_ns_ > config_.crossing_grace_ns`: `return hold(UpdateStatus::AmbiguousCrossing);`.
       - Clear `observation_.reset(); last_obs_ns_ = obs_ns;` and `return {UpdateStatus::Coasting, std::nullopt};`.
   - Ensure `has_lost_since_` / `has_crossing_since_` interaction is clean: if the target disappears while `has_crossing_since_` was set, clear `has_crossing_since_` and `crossing_since_ns_` when entering normal loss-coasting, and `observe()` clears both flags.
2. `src/tracking/appearance_reid.{hpp,cpp}`:
   - Add `float single_person_min_similarity = -1.0f;` to `ReIdConfig` (default `< 0` preserves existing behavior).
   - In `ReIdMatcher::match()`:
     - Count valid candidate tracks with `track.track_id != 0` (`std::size_t valid_tracks = ...`).
     - `const float required_sim = (valid_tracks == 1 && config_.single_person_min_similarity > 0.0f) ? config_.single_person_min_similarity : config_.min_similarity;`
     - Use `required_sim` in the final check: `if (best_id && best >= required_sim && (second < 0 || best - second >= config_.min_margin)) return best_id;`
     - Multi-person scenes (`valid_tracks >= 2`) strictly enforce `config_.min_similarity` (`0.78f`) + `config_.min_margin` (`0.08f`).
3. `src/app/studio_bridge.cpp`:
   - `tracker_config()`: `track_low_thresh = 0.12f;`, `track_buffer = 120;`, `max_time_lost_ns = 4'000'000'000;` (`4.0 s`).
   - `selector_config()`: `loss_grace_ns = 4'000'000'000;` (`4.0 s`), `crossing_grace_ns = 500'000'000;` (`0.5 s`), `ambiguity_iou_thresh = 0.55f;`.
   - `reid_config()`: `single_person_min_similarity = 0.60f;`, `max_center_shift_ratio = 0.85f;`.
4. `web/gimbal_controller.py`:
   - Add constants:
     - `FOLLOW_DEAD_MAN_NS = 800_000_000` (`800 ms`, keeping `DEAD_MAN_NS = 400_000_000` for manual `ARMED` jog!)
     - `FOLLOW_BRIDGE_HOLD_NS = 300_000_000` (`300 ms`)
   - In `follow()` and `preset()`: use `FOLLOW_DEAD_MAN_NS` for staleness (`now - stamp >= FOLLOW_DEAD_MAN_NS`) and `self.deadline_ns = stamp + FOLLOW_DEAD_MAN_NS`.
   - Track `self.follow_bridge_stale_since_ns = None` (cleared in `_revoke()` and whenever `live_ready()` is `True`).
   - In `FOLLOW` mode ONLY (NOT `ARMED`, NOT `PRESET`, NOT `RECENTERING`):
     - When `_unready_reason(now) == "bridge frame stale"` (i.e., UART feedback is safe & fresh `< 30 ms`, not stopping, only bridge frame momentarily `> 150 ms`):
       - Start `self.follow_bridge_stale_since_ns = now` if `None`.
       - If `0 <= now - self.follow_bridge_stale_since_ns < FOLLOW_BRIDGE_HOLD_NS`: hold `(0.0, 0.0)` with `lock_yaw=True` (`90 90 90`) and DO NOT revoke yet!
       - If `now - self.follow_bridge_stale_since_ns >= FOLLOW_BRIDGE_HOLD_NS` (or clock went backwards): immediately `_revoke("bridge frame stale", now)`.
     - Whenever `self.live_ready()` returns `True`, reset `self.follow_bridge_stale_since_ns = None`.
     - If `_unready_reason(now)` is `"shutdown"`, `"unsafe UART feedback"`, or `"UART feedback stale"`, ALWAYS revoke immediately with zero grace!
5. `web/app.js`:
   - Ensure `request()` attaches `error.status = response.status` when throwing on non-OK HTTP responses so callers can distinguish server `403`/`409` rejections from transient network/timeout errors.
   - Change `followHeartbeat` and `presetHeartbeat` interval from `150` ms to `100` ms, `AbortSignal.timeout(300)`.
   - Track `command.failures = 0`; reset `command.failures = 0` on every successful heartbeat.
   - On catch in `followHeartbeat` / `presetHeartbeat`:
     - If `error && typeof error.status === "number"` (explicit server `403`/`409`/etc.): immediately `notice(error.message, true); void revoke("disarm", true);`.
     - Else (transient network/timeout error): increment `command.failures`; only call `notice(error.message, true); void revoke("disarm", true);` once `command.failures >= 3` (letting the server's `800 ms` dead-man remain authoritative for transient Wi-Fi blips!).

---

## 4. Package D — F4 Audit Minor Cleanup
**Files**: `src/app/studio_bridge.cpp`, `web/server.py`, `tests/test_field_tools.py`, `tests/test_studio_server.py`

1. `src/app/studio_bridge.cpp` (F4 `N1`):
   - Inside `PreviewWorker`, reuse a persistent `jpeg_compress_struct`, `jpeg_error_mgr`, and reusable output byte buffer (and row buffer) across frames instead of calling `jpeg_create_compress` / `jpeg_destroy_compress` and reallocating vectors on every JPEG encode. Ensure proper `jpeg_destroy_compress` cleanup in `PreviewWorker` destructor and safe error-recovery via `setjmp` (re-initializing only if libjpeg hits an error). Keep `PreviewWorker` strictly single-threaded internally so reuse is 100% thread-safe.
2. `web/server.py` (F4 `M2`):
   - Maintain a small bounded recent-JPEG cache (`deque(maxlen=6)` of `(mono_ns, jpeg_bytes)`) populated whenever `Bridge.jpeg()` reads a fresh verified JPEG, and let preset shot saving prefer a fresh JPEG from the bridge/cache with verified timestamp ordering so preset shots align cleanly with settled waypoints. Keep existing `Bridge.jpeg()` signature and semantics intact.
3. `tests/test_field_tools.py` (F4 `N3`):
   - Add unit tests for `scripts/field/stitch_panorama.py` covering:
     - Symlink input rejection,
     - Out-of-root absolute path rejection,
     - Real multi-image horizontal stitching (using synthetic valid PPM or JPEG fixtures; self-contained without external dependencies).
4. `tests/test_studio_server.py`:
   - Add preset ±yaw and ±pitch hard-limit revocation tests and UART-fault cancellation test during `PRESET`.

---

## 5. Package E — Camera-Only `--no-gimbal` Mode & X5 Board-Only Eco/Pose Benchmark
**Files**: `web/server.py`, `scripts/field/bench_eco_and_pose.py`

1. `web/server.py`:
   - Add CLI flag `--no-gimbal` (`action="store_true"`, valid in `x5` mode; if passed with `--mode mock`, treat safely as no-op).
   - Add `no_gimbal=False` parameter to `Studio.__init__(...)`.
   - When `self.mode == "x5"` and `self.no_gimbal`:
     - `start_live()` MUST NOT call `SerialPort()` (`port = None`), starts `Bridge` normally, and creates `GimbalController` with `port=None`.
     - Telemetry `gimbal` dict MUST include `"no_gimbal": True` (and `"no_gimbal": False` when normal) and `"armed": False`.
     - Any POST to `LIVE_GIMBAL_PATHS` (`/api/gimbal/arm`, `/api/gimbal/jog`, `/api/gimbal/follow`, `/api/gimbal/recenter`, `/api/gimbal/preset`) MUST raise `ControlError(403, "gimbal disabled (--no-gimbal)")` BEFORE touching `self.gimbal`.
     - `/api/stream.mjpg`, `/api/snapshot`, `/api/telemetry`, `/api/subject/*`, `/api/framing/preset`, `/api/stabilization/eis`, `/api/power/eco`, `/api/record/*`, `/api/live/start`, `/api/live/stop` all work normally!
2. `scripts/field/bench_eco_and_pose.py`:
   - New standalone Python 3 script (standard library only, zero UART, Linux `/proc` + `/sys/class/thermal` sampling with graceful fallback if run on non-Linux in unit tests).
   - CLI: `--bridge PATH --phase-s 15 --out DIR [--detector-mode pose|detect] [--model PATH] [--no-bpu]`.
   - Launches `pocket_studio_bridge` with temp `--runtime-dir` and `--record-dir` inside `--out`, waits for first fresh telemetry frame:
     - Phase 1 (`active_30hz`): sends `set_eco_mode {"enable": 0}`, runs for `--phase-s` seconds, collects telemetry samples + `/proc/<pid>/stat` CPU% + `/proc/<pid>/status` `VmRSS` KiB + `/sys/class/thermal/thermal_zone*/temp` °C.
     - Phase 2 (`eco_10hz`): sends `set_eco_mode {"enable": 1}`, runs for `--phase-s` seconds, collects the same metrics (including `power_mode`, `bpu_fps` / `infer_ms`, `frame_age_ms` p50/p95/max, `preview_drops`, `jpeg_fps`).
   - Cleanly sends `quit`, waits for `rc == 0`, writes `<out>/summary.json` and `<out>/REPORT.md`.
   - Add a lightweight unit test for its summary/metrics aggregation in `tests/test_field_tools.py`.

---

## 6. Package F — `pocket_video_eval --detector-mode pose` for P3-A/B/C Face/Eye-Line Eval
**Files**: `src/app/video_eval.cpp`, `CMakeLists.txt`

1. Extend `src/app/video_eval.cpp`:
   - Add optional `--detector-mode detect|pose` (default `"detect"`, preserving 100% backward compatibility with all existing invocations!).
   - When `--detector-mode pose` and `--model` is not explicitly specified, default `options.model` to `"/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/yolo11n_pose_bayese_640x640_nv12.bin"`.
   - In `pose` mode:
     - Run `inference::BpuYoloPoseDetector` (check `src/inference/bpu_yolo_pose.hpp` for exact API & `PoseDetection` conversion to `tracking::Detection`).
     - Run `composition::FramingAnchor` (`FaceHeadPriority` + `OneEuroFilter2D`, `min_cutoff_hz = 0.8f`, `beta = 0.025f`), `tracking::ReIdMatcher` (`single_person_min_similarity = 0.60f`, `max_center_shift_ratio = 0.85f`, `rotate_180 = false` for upright offline video!), and `tracking::SubjectSelector` (`loss_grace_ns = 4'000'000'000`, `crossing_grace_ns = 500'000'000`).
     - Emit additional fields in `summary.json`: `"detector_mode"`, `"eye_midpoint_ratio"`, `"face_partial_ratio"`, `"shoulder_fallback_ratio"`, `"head_safe_bbox_ratio"`, `"anchor_coverage"`, `"coasting_frames"`, `"reid_recoveries"`.
     - In `detect` mode, keep existing output fields valid and also emit `"detector_mode":"detect"`.
2. Check `CMakeLists.txt` so `pocket_video_eval` links cleanly with `BpuYoloPoseDetector`, `ReIdMatcher`, and `FramingAnchor` under `-O3 -Wall -Wextra -Werror`.

---

## 7. Package G — Comprehensive Unit & Closed-Loop Regression Tests
**Files**:
- `tests/servo/test_visual_servo.cpp`
- `tests/tracking/test_subject_selector.cpp`
- `tests/tracking/test_appearance_reid.cpp`
- `tests/test_gimbal_controller.py`
- `tests/test_studio_server.py`
- `tests/test_field_tools.py`

### Required Test Coverage
1. **C++ (`test_visual_servo.cpp`)**:
   - `smooth_deadzone = true`: verify continuity near `outer_deadzone_deg` (`rate` uses `magnitude - inner_deadzone_deg`, NOT full `magnitude`), verify closed-loop 200-step convergence simulation settles inside `inner_deadzone_deg` with zero overshoot/hunting, verify default `smooth_deadzone = false` behavior is unchanged.
2. **C++ (`test_subject_selector.cpp`)**:
   - `crossing_grace_ns = 500 ms`: transient overlap (`300 ms`) returns `UpdateStatus::Coasting` and resumes `UpdateStatus::Ok` with same epoch & track_id once overlap clears; sustained overlap (`> 500 ms`) revokes with `UpdateStatus::AmbiguousCrossing`. Default `crossing_grace_ns = 0` still revokes immediately.
3. **C++ (`test_appearance_reid.cpp`)**:
   - `single_person_min_similarity = 0.60f`: recovers a single visible candidate with moderate similarity (`0.62..0.75`) when `tracks.size() == 1`, while strictly rejecting `< 0.78` when `tracks.size() >= 2`.
4. **Python (`test_gimbal_controller.py` & `test_studio_server.py`)**:
   - **XF(A5) Zero-Return Protocol Regression**:
     - Verify `request_frame(0.0, 0.0)` -> `ctrl_hex == "90 90 00"`; `request_frame(0.0, 0.0, lock_yaw=True)` -> `ctrl_hex == "90 90 90"` with zero rate payload bytes.
     - Verify `FOLLOW` in deadzone `(0.0, 0.0)`, `FOLLOW` in `boundary_hold`, `FOLLOW` in `jitter_hold`, `FOLLOW` during transient bridge-stale hold, `ARMED` after `jog(0, 0)`, and `PRESET` during settle ALL emit **`ctrl_hex == "90 90 90"`**.
     - Verify `OBSERVE`, `RECENTERING`, `disarm()`, `estop`, and `quiesce()` ALL emit **`ctrl_hex == "90 90 00"`** and `(0.0, 0.0)`.
     - Update any pre-fix assertions that expected `"90 90 00"` during `ARMED`/`FOLLOW`/`PRESET` zero-rate hold to assert `"90 90 90"`.
   - **60 s Long-Horizon Persistence Simulation**:
     - Simulate 6000 ticks (60 s @ 100 Hz) of continuous `FOLLOW`: move yaw to `+25°`, stop in deadzone repeatedly (verify `mtr_yaw` stays rock-solid at `+25°` with `ctrl_hex == "90 90 90"` and `0.0°` drift back toward `0°`), inject `300 ms` heartbeat delays (well inside `800 ms` `FOLLOW_DEAD_MAN_NS`), inject a `200 ms` transient `live_ready=False` hiccup (well inside `300 ms` `FOLLOW_BRIDGE_HOLD_NS`), and verify **0 unintended revocations**!
     - Also verify `>= 300 ms` sustained `live_ready=False` STILL revokes `"bridge frame stale"`, and `>= 30 ms` UART stale STILL revokes immediately.
   - **`--no-gimbal` Mode Tests**:
     - Verify `Studio(mode="x5", no_gimbal=True, ...)` never constructs `SerialPort`, serves telemetry with `gimbal.no_gimbal == True`, `armed == False`, and rejects all `LIVE_GIMBAL_PATHS` with HTTP `403`.
   - **F4 Minor Closure Tests**:
     - `tests/test_field_tools.py`: `stitch_panorama.py` symlink/path-escape/real-stitch tests + `bench_eco_and_pose.py` metrics summary test.
     - `tests/test_studio_server.py`: preset ±yaw/±pitch hard-limit & UART-fault tests.

---

## 8. Final Checklist Before Stopping
1. Run `python -B -m unittest discover -s tests -p "test_*.py" -v` and verify **100% OK (0 failures, 0 errors)**.
2. Run `git status --short` and verify ZERO forbidden files were touched.
3. Return a concise summary listing modified/created files, test count, and any caveats for future X5 native build.
