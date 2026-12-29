# Workorder F5-R — Remediate All L4-high Audit Findings (B1–B4, M1–M7, N1–N4)

## 0. Hard Constraints
- **Repository root**: `E:\WorkFile\RK3588\EdgeVision-Pocket`.
- **100% Offline**: Do NOT run SSH/SCP or search Windows drives for compilers/Docker/WSL.
- **Forbidden paths**: NEVER touch `docs/site/**`, `docs/EdgeVision-Pocket-Phase0/**`, `scripts/pocket_workflow.py`, `tests/test_pocket_workflow.py`, `configs/hardware/hardware.yaml`, `docs/tasks/P0..P8`, `../EdgeVision-RK/**`, `../先飞云台/**`.
- **Verification**: Run `python -B -m unittest discover -s tests -p "test_*.py" -v` and verify 0 failures / 0 errors. Ensure all C++ changes stay GCC 11.2.0 `-std=c++17 -O3 -Wall -Wextra -Werror` clean.

---

## 1. Fix ALL 4 BLOCKERs

### B1 — `web/gimbal_controller.py:124-131,654-660` (`SerialPort.write()` unexpected UART bytes)
- When `unexpected` bytes are present on UART before writing:
  - Do **NOT** allow writing `request_frame(lock_yaw=True)` (`90 90 90`)!
  - Only allow writing plain zero-rate observe frame `request_frame()` (`90 90 00`); if `frame != request_frame()`, raise `OSError("unexpected UART bytes before request")` without writing the frame so the caller's exception handler revokes cleanly and writes `request_frame()`.
  - If `frame == request_frame()` and `unexpected` is truthy, write `frame` (plain `90 90 00`) and then raise `OSError("unexpected UART bytes before hold")`.
- Add simulated fd/I/O unit test in `tests/test_gimbal_controller.py` verifying `SerialPort.write()` refuses to emit `90 90 90` when unexpected bytes are pending.

### B2 — `web/gimbal_controller.py` + `web/server.py` (Bind `_follow_plan` to frame PTS, epoch, and observation version)
- In `web/server.py`, have `_follow_plan(bridge, now, feedback)` also expose/return a lightweight observation token (or store the exact `(frame_pts_ns, subject_epoch, subject_generation)` that produced the nonzero plan and check it in a validator callback passed to `GimbalController`, e.g., optional `follow_token_valid=None` or returning a token tuple from `follow_plan` — keep backward compatibility when existing unit tests pass a `follow_plan` returning plain `(yaw, pitch)`!).
  - Cleanest minimal backward-compatible design:
    - In `GimbalController._follow_rates(now)`, save `self._last_follow_plan_token = None`. If `plan` is a `(yaw, pitch)` tuple (existing callers/tests), validate normally.
    - Add optional `follow_guard=None` parameter to `GimbalController.__init__` OR allow `Studio._follow_plan` to capture the exact `(frame_pts_ns, subject_id, subject_epoch, subject_generation)` under `bridge.condition` / `subject_lock` and pass a validator `verify_follow_plan(token)`!
    - Specifically: in `GimbalController`, add optional keyword arg `follow_snapshot=None` (`callable() -> token` or `None`) or allow `follow_plan` to return `(yaw, pitch)` OR `(yaw, pitch, validator)` — no, even cleaner and simpler: add optional keyword arg `pre_write_check=None` to `GimbalController.__init__` (defaults to `lambda: True`).
    - In `Studio._controller()`, capture `self._pending_follow_obs` (protected by a lock or set inside `_follow_plan` under `self.subject_lock` with `(frame_pts_ns, subject_id, subject_epoch, subject_generation, tracking_state)`), and in `pre_write_check()` (called inside `_pre_write_valid()` right before UART write for nonzero `FOLLOW` output!), verify under `bridge.condition` (non-blocking or fast lock) + `self.subject_lock` that the bridge's latest telemetry STILL has the exact same `frame_pts_ns` (or is still fresh with the same `subject_id`, `subject_epoch`, `subject_generation`, and `tracking.state != "searching"` / `"hold"` — NOT lost/coasting/changed!). If the frame changed to a lost/searching/different-subject frame or subject changed/cancelled, return `False` so `_pre_write_valid()` forces `(0.0, 0.0)` and revokes/holds zero!
    - Also in `FOLLOW` mode when the bridge transitions to `searching` (coasting) or subject is lost in the new frame before write, output `(0.0, 0.0)` (hold zero with `90 90 90`, do NOT send the stale nonzero velocity from frame A!).
- Add a deterministic regression test in `tests/test_studio_server.py` simulating frame A producing nonzero rate, then frame B switching to `searching` / different `subject_epoch` BEFORE `_pre_write_valid()`, verifying frame A's nonzero rate is **never** written.

### B3 — `web/app.js:1452-1460` (Subject cancel during `PRESET`)
- When canceling subject (`cancel` button handler around line 1452-1460):
  - Synchronously call `discardPreset();` alongside `discardMotion(); discardFollow();`!
  - If the cancel POST fails, call `void revoke("disarm", true);` so a dropped cancel request can never leave a `100 ms` `presetHeartbeat` renewing `PRESET`.

### B4 — `src/app/studio_bridge.cpp` + `src/tracking/subject_selector.{hpp,cpp}` (Crossing ID-swap Re-ID verification & NMS/ambiguity threshold alignment)
1. **NMS vs ambiguity threshold**:
   - In `src/app/studio_bridge.cpp` `selector_config()`: lower `ambiguity_iou_thresh` from `0.55f` → **`0.35f`** (strictly below YOLO/Pose NMS threshold `0.45`, so overlapping un-suppressed person boxes actually trigger crossing protection!).
2. **Mandatory Re-ID check on crossing recovery**:
   - In `src/tracking/subject_selector.{hpp,cpp}`:
     - When `has_crossing_since_` is true and the ambiguity clears (or track reappears), do **NOT** immediately return `UpdateStatus::Ok` solely on matching `track_id_`!
     - Keep returning `{UpdateStatus::Coasting, std::nullopt}` (while leaving `has_crossing_since_` set and bounded by `crossing_grace_ns`!) — OR add a clean `bool crossing_needs_reid_()` flag / method `bool needs_reid_recovery() const` (or set `has_lost_since_ = true` / route through `rebind_track`!).
     - Cleanest minimal fix:
       - Add private `bool require_reid_{false};` (reset in `revoke()` and `observe()`) and public `bool needs_reid() const { return require_reid_ || has_lost_since_; }`.
       - When `config_.crossing_grace_ns > 0` and `ambiguous(*target, tracks, config_)` is true: set `require_reid_ = true;` and return `{UpdateStatus::Coasting, std::nullopt}`.
       - On subsequent `update()` calls while `require_reid_` is true (even if `track_id_` is present and overlap just cleared!): check crossing deadline FIRST (fixes M2 too!), keep `observation_.reset()`, `last_obs_ns_ = obs_ns`, and return `{UpdateStatus::Coasting, std::nullopt}` so the caller MUST confirm appearance via `reid.match(...)` + `rebind_track(...)` (updating `rebind_track` to allow `has_lost_since_ || require_reid_`)!
       - Also check existing `tests/tracking/test_subject_selector.cpp` and update/add test verifying: crossing coasting requires `rebind_track` (after appearance check) to resume `Ok`, and cannot blindly resume on the same `track_id_` without Re-ID!
       - Note in `studio_bridge.cpp`: ensure when `update.status == UpdateStatus::Coasting`, `reid.match()` + `rebind_track()` runs (for both loss-coasting and crossing-coasting, including when `matched_id == old_id`!).
       - Note in `video_eval.cpp`: same rule in pose mode.

---

## 2. Fix ALL 7 MAJOR Findings

### M1 — `web/gimbal_controller.py` (`_pre_write_valid` final commit check & `quiesce` ordering)
- Re-sample `write_now = self.clock()` and re-check `self.stopping.is_set()`, `self.state`, `self.intent_epoch == self.epoch`, `self.feedback_ns` age (`0 <= write_now - self.feedback_ns < FEEDBACK_NS`), `self.deadline_ns`, `self.preset_run_deadline_ns`, and `self.last_tick` monotonicity right before returning `True` inside `_pre_write_valid()` (after `self.live_ready()` and any `pre_write_check()` call, since those can take time!).
- Guard `self.port.write(packet)` under `self.lock` (already inside `with self.lock:` in `tick()`), so `quiesce()` setting `stopping` and disarming cannot interleave between `_pre_write_valid()` returning `True` and `self.port.write(packet)` executing! (Confirm `quiesce()` also acquires `self.lock` via `disarm()`, so `self.stopping.set()` is visible immediately on entry to `tick()` and `self.port.write` runs serialized with `disarm()`.)
- Also check negative clock delta (`write_now < self.last_tick`, `write_now < self.feedback_ns`, `elapsed < 0`) everywhere in `tick()` / `_pre_write_valid()` and revoke immediately on clock backwards jump (also closes minor #2!).

### M2 — `src/tracking/subject_selector.cpp` (Crossing & total coasting deadline enforcement)
- Check BOTH `has_lost_since_` deadline AND `has_crossing_since_` deadline **at the top of `update()` before target lookup**, so a first clear frame arriving at `600 ms` (after `crossing_grace_ns = 500 ms`) ALWAYS revokes `AmbiguousCrossing` instead of recovering!
- Also track `has_coasting_since_` / `coasting_since_ns_` (set on first entry into either loss-coasting or crossing-coasting, cleared only on `observe()` or `revoke()`), and enforce `now_ns - coasting_since_ns_ <= std::max(config_.loss_grace_ns, config_.crossing_grace_ns)` (and each individual deadline) so alternating loss ↔ crossing can NEVER reset the timer indefinitely!
- Add unit tests in `tests/tracking/test_subject_selector.cpp` for: (a) clear frame arriving past `crossing_grace_ns` revokes `AmbiguousCrossing`; (b) alternating loss ↔ crossing cannot exceed total grace budget; (c) crossing recovery requires `rebind_track`.

### M3 — `src/control/visual_servo.cpp` (True continuous transition at `outer_deadzone_deg`)
- Currently when `smooth_deadzone = true`, activating at `outer_deadzone_deg = 4.2°` with `inner_deadzone_deg = 2.2°` outputs `kp * (4.2 - 2.2) = 3.2°/s` (a discontinuous jump from `0 -> 3.2°/s`!).
- Fix the `smooth_deadzone` formula so crossing `outer_deadzone_deg` is genuinely continuous from **`0.0°/s`**!
  - Let `const double span = c.outer_deadzone_deg - c.inner_deadzone_deg;`.
  - When `c.smooth_deadzone` is `true` and `active_`:
    - If `magnitude <= c.inner_deadzone_deg`: `eff = 0.0`.
    - Else if `magnitude < c.outer_deadzone_deg + span && span > 0.0`: smoothly blend/ramp from `0` at `inner`? Wait — even cleaner, use a **true continuous ramp anchored at `outer_deadzone_deg` on activation, or smooth linear ramp over `[inner, 2*outer - inner]`**:
      - Actually, if `active_` uses hysteresis (`magnitude >= outer` to enter, `magnitude <= inner` to exit), a *memoryless* function cannot simultaneously be `0` at `outer` on entry AND positive at `inner+ε` on exit — UNLESS we ramp the **outer-entry scale** or simply subtract `outer_deadzone_deg` for a clean deadzone (`err = mag - outer_deadzone_deg`)!
      - Let's use the rock-solid, zero-step, physically intuitive formula:
        - Maintain `smooth_deadzone = true` as a **continuous zero-step deadzone at `outer_deadzone_deg`**, i.e., `const double eff_mag = std::max(0.0, magnitude - c.outer_deadzone_deg);` (when `magnitude` crosses `4.19° → 4.21°`, `eff_mag` goes `0.00° → 0.01°`, rate goes `0.00 → 0.016°/s`, **ZERO step jump**!), while keeping hysteresis exit at `inner_deadzone_deg` (where `eff_mag == 0.0` so between `inner` and `outer` it outputs `0.0` holding steady — zero chatter, zero step!).
      - Update `tests/servo/test_visual_servo.cpp` to verify a bidirectional sweep across `outer_deadzone_deg` (`4.19° -> 4.21° -> 4.25° -> 4.19° -> 2.19°`) has **step discontinuity < `0.2°/s`** and closed-loop 200-step convergence settles cleanly inside the deadzone with zero overshoot/hunting!

### M4 — `web/server.py` + `src/app/studio_bridge.cpp` (Atomic monotonic PTS pairing for JPEG cache)
- In `src/app/studio_bridge.cpp`: whenever `PreviewWorker` publishes `live.jpg` atomically (via temp rename), include `"jpeg_pts_ns"` (the monotonic capture `frame_pts_ns` of the exact frame encoded into that JPEG!) in the telemetry JSON (and/or write a tiny `live.meta` or publish `jpeg_pts_ns` alongside `live.jpg`). Even simpler & race-free: encode the JPEG to a filename containing nothing sensitive — wait, just write `live.jpg.tmp`, rename to `live.jpg`, and atomically update a `std::atomic<std::uint64_t>` `published_jpeg_pts_ns_` inside `PreviewWorker` so telemetry emits `"jpeg_pts_ns": <ns>` right in `camera`!
- In `web/server.py`: key the bounded recent-JPEG cache (`deque(maxlen=6)`) by `jpeg_pts_ns` (monotonic capture PTS from the bridge, NOT `os.fstat().st_mtime` wall clock!) when available, falling back to `(time.perf_counter_ns(), data)` only if `jpeg_pts_ns` is absent (e.g., mock/legacy test bridge). When saving a preset shot, require a cached/fresh frame whose `jpeg_pts_ns >= shot_request_ns` (with short bounded wait), or mark clearly if unavailable rather than silently pairing an older pre-settle frame.

### M5 — `src/app/video_eval.cpp` (Pose mode Re-ID gallery initialization & unified framing/selector state)
- In `--detector-mode pose`:
  - Right after selecting the locked subject on `select_frame`, immediately initialize `reid.observe(bytes.data(), width, height, selected_box)` so frame `select_frame + 1` can recover via Re-ID if needed!
  - Unify the pose evaluation path so `pose` metrics (`eye_midpoint_ratio`, `face_partial_ratio`, `shoulder_fallback_ratio`, `head_safe_bbox_ratio`, `anchor_coverage`, `coasting_frames`, `reid_recoveries`) AND `framing_and_servo` use the **same** single `SubjectSelector` + `ReIdMatcher` + `FramingAnchor` (`FaceHeadPriority`) sequence (no duplicate diverging selector state, and no bbox-baseline override in pose mode!).
  - When `pose` mode receives `UpdateStatus::Coasting` (from either loss or crossing), invoke `reid.match()` + `rebind_track()` cleanly.

### M6 — `scripts/field/bench_eco_and_pose.py` (Verify actual `power_mode` & counter monotonicity)
- After sending `set_eco_mode {"enable": 1}`, poll telemetry for up to `--eco-wait-s` (default `5.0`) until `power_mode == "eco_10hz"` is actually observed before starting ECO measurement!
- If `power_mode` never enters `"eco_10hz"` (e.g., continuous person or `--no-bpu`), mark `"eco_verified": false` and `"status": "unverified_eco_mode"` in `summary.json` and `REPORT.md` (do NOT silently report fake ECO pass!).
- Track per-sample monotonicity for `preview_drops` / frame counters (if a counter decreases mid-phase, record `"counter_reset": true` and do not compute negative deltas).
- On premature EOF, capture and report the actual subprocess `returncode` instead of masking it with a generic exception.
- Update `tests/test_field_tools.py` to test both verified `eco_10hz` and `unverified_eco_mode` + counter-reset detection.

### M7 — `web/app.js` (Telemetry response ordering barrier for `FOLLOW`/`PRESET`)
- Increment a monotonic `gimbalSeq` whenever an authoritative action response (`arm`, `follow`, `preset`, `disarm`, `estop`, `live/start`, `live/stop`) updates `syncGimbal(...)`, and record `const startedSeq = gimbalSeq;` before fetching `/api/telemetry`.
- When `/api/telemetry` resolves, if `startedSeq !== gimbalSeq`, do **NOT** overwrite `view.state` / clear `follow` / clear `preset` with stale pre-action `ARMED` state from an in-flight older telemetry poll! (Only update camera/fps/tracks/etc., or discard stale gimbal fields.)
- Keep `live/start` and `live/stop` authoritative by updating `gimbalSeq` right before applying the response.

---

## 3. Fix ALL 4 MINOR Items
1. `web/gimbal_controller.py`: In `arm()`, set `self.ctrl_hex = "90 90 90"` (consistent with `ARMED` yaw-hold state immediately after arming, before the next tick).
2. `web/gimbal_controller.py`: Reject negative clock deltas (`elapsed < 0`, `write_now < self.last_tick`, `write_now < self.feedback_ns`) by revoking immediately.
3. `web/app.js`: When `data?.gimbal?.no_gimbal` is true, display `"纯相机模式 (NO GIMBAL)"` instead of `"100 Hz UART"` in the telemetry/status pill.
4. `scripts/field/bench_eco_and_pose.py`: Covered under M6 (counter monotonicity + subprocess exit code preservation).

---

## 4. Final Checklist
1. Run `python -B -m unittest discover -s tests -p "test_*.py" -v` — verify **0 failures, 0 errors**.
2. Run `git status --short` — verify ZERO forbidden paths touched.
3. Return concise summary of every ID (`B1–B4`, `M1–M7`, `N1–N4`), exact files changed, and test count.
