# Workorder F4: Async Zero-Jitter PreviewWorker, Eco 4 Hz JPEG Throttle, Bounded Panorama/Motionlapse Presets & Auto-Reconnect Launcher

> **Tier**: `L3-high` (`execute`) · **Auditor**: `L4-high` (`readonly`)
> **Workspace**: `E:\WorkFile\RK3588\EdgeVision-Pocket`
> **Strict Rule**: Do NOT search Windows drives for compilers, Docker, or SSH. Only run `python -B -m unittest discover -s tests -p 'test_*.py' -v` locally (C++ X5 build & CTest run on RDK X5 once port 22 recovers).

## Hard Non-Touch Boundaries
MUST NOT modify, delete, or stage:
- `docs/site/**`
- `docs/EdgeVision-Pocket-Phase0/**`
- `scripts/pocket_workflow.py`
- `tests/test_pocket_workflow.py`
- `configs/hardware/hardware.yaml`
- `EdgeVision-RK/**`
- `先飞云台/**`

## GCC 11/12 Strict Warning Hygiene
Project compiles with `-std=c++17 -O3 -Wall -Wextra -Werror` on GCC 11.2.0 (X5 aarch64) and GCC 12.2.0 (x86_64).
- Avoid private `std::optional<T>` members in hot structs/classes; prefer explicit `bool has_..._{false}; T ..._{};`.
- Avoid implicit narrowing, unused params/vars, or unguarded NEON alignment assumptions.

## Required Implementation Scope

### 1. Decoupled Async `PreviewWorker` + Eco 4 Hz JPEG Throttle (`src/app/studio_bridge.cpp`)
Eliminate `jpeg_.publish()`, `fs::rename`, and `EIS crop_and_resize_nv12` stalls from the 30 Hz vision/telemetry main loop!
- Create an RAII `PreviewWorker` class inside the anonymous namespace of `src/app/studio_bridge.cpp`:
  - Owns `JpegPublisher`, `eis::EisStabilizer` (for `crop_and_resize_nv12` only — strictly `feeds_back_to_gimbal == false`!), 2 pre-allocated `PreviewSlot` buffers (`nv12` `yolo_frame_bytes`, `stabilized` `yolo_frame_bytes`, `eis_enabled`, `eis_win`, `frame_pts_ns`, `write_nv12`), a `std::mutex`, `std::condition_variable`, `std::thread`, `bool stopping_{false}`, `bool has_pending_{false}`, `std::size_t pending_slot_{0}`, `std::atomic<bool> failed{false}`, and `std::atomic<std::uint64_t> drops{0}`.
  - `submit(const std::vector<std::uint8_t>& nv12, bool eis_enabled, const eis::EisCropWindow& eis_win, bool write_nv12, std::uint64_t pts_ns)`:
    - Copies raw `nv12` into the inactive spare slot (NO heap allocation!), increments `drops` if an unconsumed pending job is overwritten (latest-wins semantics!), marks `has_pending_ = true`, notifies worker.
  - `publish_sync(...)`: used ONLY for the very first frame (`published_ == 0`) so `live.jpg` exists before `Bridge.wait_ready()` finishes (runs `JpegPublisher::publish` directly under the worker mutex or on the worker with bounded wait `<= 2 s`).
  - `stop()` (and destructor): sets `stopping_ = true`, notifies worker, joins thread cleanly BEFORE `X5Camera::close`. Catch any `std::exception` inside worker thread, print to `stderr`, set `failed = true`, and exit cleanly (never terminate!).
- In `Studio::telemetry(...)`:
  - Keep B1 rule 100% intact: flush JSON telemetry to `std::cout` BEFORE submitting steady-state preview!
  - In `eco_active_ == true`, widen publish interval to **`eco_jpeg_publish_ns = 250'000'000` (`4 Hz`)**; in `active_30hz`, keep **`jpeg_publish_ns = 100'000'000` (`10 Hz`)**.
  - Check `preview_worker_.failed.load()` in main loop (same fail-closed behavior as `capture.failed`).
  - Expose `"preview_drops": preview_worker_.drops.load()` inside telemetry `"camera"`.
- Zero steady-state heap allocations in `PreviewWorker`!

### 2. Safe Bounded Panorama & Motionlapse Preset Engine (`web/gimbal_controller.py`, `web/server.py`, `web/index.html`, `web/styles.css`, `web/app.js`)
Every motion strictly stays inside existing safety invariants:
- Constants in `web/gimbal_controller.py`:
  ```python
  PRESET_YAW_LIMIT, PRESET_PITCH_LIMIT = 50.0, 25.0
  PRESET_MAX_RATE = 6.0
  PRESET_ACCEL = 22.0
  PRESET_SETTLE_NS = 600_000_000
  PRESET_TOL_DEG = 1.2
  PRESET_PANO_TIMEOUT_NS = 45_000_000_000
  PRESET_LAPSE_MAX_DURATION_S = 60.0
  ```
- **Requires `ARMED` + `400 ms` dead-man heartbeat** (`POST /api/gimbal/preset`). NEVER starts in `OBSERVE` or `STANDBY`.
- Add `"PRESET"` state to `GimbalController`:
  - Method `preset(enable, *, action=None, shots=3, start_yaw=-35.0, end_yaw=35.0, pitch=0.0, duration_s=15.0, interval_s=2.0, epoch, sequence, received_ns=None)`:
    - Strict type & bounds validation (`ControlError(400, ...)`):
      - `enable`: strict `bool`. If `False`: immediately `_revoke("preset stopped", now)` and `wake.set()`.
      - `action`: `"panorama"` or `"motionlapse"`.
      - `panorama`: `shots in (3, 5)`; `start_yaw`/`end_yaw`/`pitch` finite and clamped/rejected outside `[-PRESET_YAW_LIMIT, +PRESET_YAW_LIMIT]` / `[-PRESET_PITCH_LIMIT, +PRESET_PITCH_LIMIT]` (strictly reject out-of-range waypoints with `400`!). Default 3-shot `[-30, 0, +30]`, 5-shot `[-45, -22.5, 0, +22.5, +45]`.
      - `motionlapse`: `start_yaw != end_yaw`, both in `[-50, +50]`, `pitch` in `[-25, +25]`, `5.0 <= duration_s <= 60.0`, `0.5 <= interval_s <= duration_s`, and `abs(end_yaw - start_yaw) / duration_s <= PRESET_MAX_RATE`.
    - When `state == "ARMED"`: require matching `epoch`, `sequence > last_sequence`, fresh `received_ns`, `_ready(now)`, and safe encoder angles inside `YAW_LIMIT`/`PITCH_LIMIT`; transition to `state = "PRESET"`, initialize `preset_mode`, `preset_step = 0`, `preset_total`, `preset_shot_index = 0`, `preset_settled = False`, `preset_result = "running"`, `preset_deadline_ns = stamp + DEAD_MAN_NS`, `preset_run_deadline_ns = now + timeout`.
    - When `state == "PRESET"`: acts as the `400 ms` dead-man heartbeat (validates `epoch`, `sequence > last_sequence`, fresh `received_ns`, refreshes `self.deadline_ns = stamp + DEAD_MAN_NS`).
  - Inside `_command(now, elapsed)` when `self.state == "PRESET"`:
    - Dead-man expiry (`now >= self.deadline_ns`) → `_revoke("dead-man timeout", now)` → **instant `(0.0, 0.0)`**.
    - Overall run timeout (`now >= self.preset_run_deadline_ns`) → `_revoke("preset timed out", now, preset_result="timeout")` → **instant `(0.0, 0.0)`**.
    - Any E-STOP / disarm / UART fault / missing tick `>= 30 ms` / encoder hard limit (`>= YAW_LIMIT + HARD_LIMIT_MARGIN_DEG`) → **instant `(0.0, 0.0)`**.
    - **Panorama control law**:
      - Compute proportional error to current waypoint `(target_yaw - mtr_yaw, -(target_pitch - mtr_pitch))` (remember pitch polarity: positive `pitch_dps` moves `mtr_pitch` negative!).
      - If `abs(target_yaw - mtr_yaw) <= PRESET_TOL_DEG and abs(target_pitch - mtr_pitch) <= PRESET_TOL_DEG`:
        command `(0.0, 0.0)`, set `preset_settled = True`, start settle timer. Once `now - settle_start_ns >= PRESET_SETTLE_NS`: increment `preset_shot_index`, advance `preset_step`, clear `preset_settled`; if `preset_step >= preset_total`, `_revoke("", now)` with `preset_result = "completed"`!
      - Else: command smooth P-rate clamped to `PRESET_MAX_RATE`, slewed at `PRESET_ACCEL` (at `100 Hz`), keeping outward velocity safely clamped inside `YAW_LIMIT`/`PITCH_LIMIT`!
    - **Motionlapse control law**:
      - Compute constant slew rate `(end_yaw - start_yaw) / duration_s` (and pitch hold error clamped to `PRESET_MAX_RATE`), stopping when `elapsed_run >= duration_s` or within `PRESET_TOL_DEG` of `end_yaw` after minimum progress, setting `preset_result = "completed"` and revoking to `OBSERVE`!
      - Increment `preset_shot_index` every `interval_s` (plus shot 1 at start and final shot at completion).
  - Expose in `snapshot()`:
    ```python
    preset={
        "mode": self.preset_mode,          # None | "panorama" | "motionlapse"
        "step": self.preset_step,
        "total": self.preset_total,
        "shot_index": self.preset_shot_index,
        "settled": self.preset_settled,
        "result": self.preset_result,      # None | "running" | "completed" | "timeout" | "cancelled"
    }
    ```
  - Make sure `syncGimbal` / `arm` / `jog` / `recenter` / `follow` reject starting while `state == "PRESET"` cleanly!
- In `web/server.py`:
  - Add `POST /api/gimbal/preset` inside `Studio.control(...)` (with `LIVE` + `live_barrier_ns` + `STANDBY` 403 guard).
  - Add lightweight background snapshot saver in `Studio`: when `preset_shot_index` advances during `PRESET` in `LIVE` mode (and `self.record_dir` is set), atomically save current JPEG (or mock SVG/JPEG) to `record_dir / f"{mode}-{run_id}" / f"shot_{idx:03d}.jpg"` and update `manifest.json` (`mode`, `shots`, `created_s`, `angles_deg`) without blocking the 100 Hz UART control thread! (Catch `OSError` gracefully; never block or crash `GimbalController`!)
- In `web/index.html`, `web/styles.css`, `web/app.js`:
  - Add a compact, matte-obsidian **拍摄预设** bar in the live gimbal panel: `3 张全景` button, `5 张全景` button, `延时摇移` button, and a concise status line showing step/total/result (`全景 2/3 · 停稳抓拍` / `延时 4/8` / `已完成`).
  - Buttons enabled ONLY when `state === "ARMED"` (or active `PRESET` to cancel!). Send `150 ms` dead-man heartbeat while `PRESET` runs; `Esc`/`Space`/blur/visibilitychange immediately revokes!
  - Zero inline scripts/styles (`default-src 'self'` CSP clean).

### 3. Pure-Python Panorama Strip Stitcher (`scripts/field/stitch_panorama.py`)
- Stdlib-first offline CLI tool:
  `python -B scripts/field/stitch_panorama.py --manifest <pano-dir/manifest.json> --out <output.png|.jpg> [--report <report.json>]`
- Validates manifest JSON (`mode == "panorama"`, non-empty `shots` list, regular relative filenames inside manifest dir — NO path traversal `..`!).
- Loads images with Pillow if available (fallback to OpenCV `cv2` if installed), builds a horizontal panorama contact strip (with optional alpha feather overlap if `--overlap-px` > 0), saves output atomically via temp file + rename, writes JSON report (`shot_count`, `output_size`, `missing_shots`, `status`).
- If neither Pillow nor cv2 is installed, fails closed with clear non-zero exit (still validates manifest cleanly with `--dry-run`!).

### 4. Resilient Studio Launcher (`scripts/launch_studio.ps1`)
- Add optional `[switch]$AutoReconnect` (default off — preserves existing behavior 100%!).
- Also add `[ValidateRange(1, 10)][int]$MaxRetries = 5` and `[ValidateRange(1, 30)][int]$RetryDelaySeconds = 3`.
- When `-AutoReconnect` is passed and `Mode -eq 'x5'` and SSH exits with `255` (transient Wi-Fi/TCP reset after startup), wait `$RetryDelaySeconds` and retry up to `$MaxRetries` times cleanly, printing a concise status line. Never retry on explicit user Ctrl+C or non-255 errors.

### 5. Unit Tests
- `tests/test_studio_server.py`:
  - `GimbalControllerTest`:
    - `test_preset_panorama_3shot_settle_and_complete` (verifies `ARMED` required, smooth slew, `0 °/s` settle for `0.6 s`, `preset_shot_index == 3`, clean return to `OBSERVE` with `result == "completed"`).
    - `test_preset_motionlapse_velocity_and_completion` (verifies constant velocity `<= 6 °/s`, shot count, completion).
    - `test_preset_rejects_out_of_range_and_enforces_deadman_and_estop` (`400` on `±51°`/`±26°`/`abs(dx)/dur > 6`, `403` on dead-man expiry at `400 ms`, instant `(0, 0)` on `disarm`/`estop`).
  - `StudioServerTest`:
    - `test_preset_endpoint_guards_and_execution` (`403` in `OBSERVE`/`STANDBY`, `400` out-of-range, `409` stale epoch/sequence, `200` when `ARMED`, `enable: false` stops to `OBSERVE`).
- `tests/test_field_tools.py`:
  - `test_stitch_panorama_dry_run_and_fail_closed` (validates manifest, rejects path traversal `../evil.jpg`, rejects empty/missing shots, `--dry-run` works purely with stdlib).

## Verification Criteria
1. `python -B -m unittest discover -s tests -p 'test_*.py' -v` passes 100% locally (0 failures/errors).
2. Clean `git diff` strictly inside allowed scope; zero edits to non-touch directories.
3. Return concise summary of changed files, key design choices, and test results.
