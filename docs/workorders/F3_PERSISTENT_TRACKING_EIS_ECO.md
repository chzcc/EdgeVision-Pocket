# Workorder F3+F4-Eco: Persistent Portrait Tracking (Coasting + Re-ID + Boundary-Hold), EIS Anti-Shake, Adaptive 10 Hz Eco Mode & Gesture Recording

> **Tier**: `L3-high` (`execute`) · **Auditor**: `L4-high` (`readonly`)
> **Workspace**: `E:\WorkFile\RK3588\EdgeVision-Pocket`
> **Strict Rule**: Do NOT search Windows drives for compilers, Docker, or SSH. Only run `python -B -m unittest discover -s tests -p 'test_*.py' -v` locally (C++ X5 build & CTest run on RDK X5 after audit).

## Hard Non-Touch Boundaries
MUST NOT modify, delete, or stage:
- `docs/site/**`
- `docs/EdgeVision-Pocket-Phase0/**`
- `scripts/pocket_workflow.py`
- `tests/test_pocket_workflow.py`
- `configs/hardware/hardware.yaml`
- `EdgeVision-RK/**`
- `先飞云台/**`

## Verified Root Causes Being Fixed
C-20T official mechanical stops (`先飞云台/云台相机套装规格表.pdf`): **Yaw `±160°`**, **Pitch `-105° ~ +145°`**, **Roll `±60°`**, max speed `1500 °/s`.
1. `SubjectSelector::update()` had `0 ms` loss grace — 1 missed frame (`33 ms`) permanently revoked lock & `FOLLOW`.
2. `YoloPosePostProcess` discarded detections `< 0.35`, starving ByteTrack's second-stage association (`0.10..0.45`) during close-up/motion-blur frames.
3. No Appearance Re-ID — fast pan or brief occlusion producing a new `track_id` permanently broke lock.
4. `YAW_LIMIT = 25°`, `PITCH_LIMIT = 15°` were too narrow for walking/standing, AND reaching the soft limit **revoked** `FOLLOW` instead of holding zero outward speed (boundary-hold).
5. `FOLLOW` max speed `6 °/s` was easily outrun at 1–2 m distance, and a single `20 ms` Python GIL jitter tick triggered `"missed UART tick"` hard revoke even though `FEEDBACK_NS = 30 ms`.

## GCC 11/12 Strict Warning Hygiene
Project compiles with `-std=c++17 -O3 -Wall -Wextra -Werror` on GCC 11.2.0 (X5 aarch64) and GCC 12.2.0 (x86_64).
- Avoid private `std::optional<T>` members in hot structs/classes; prefer explicit `bool has_..._{false}; T ..._{};`.
- Avoid implicit narrowing, unused params/vars, or unaligned NEON loads/stores.

## Required Implementation Scope

### 1. Persistent Tracking: Coasting Grace + Safe Rebind (`src/tracking/subject_selector.{hpp,cpp}`)
- Add `Coasting` to `enum class UpdateStatus`.
- Add trailing default-initialized field to `SelectorConfig`:
  `std::uint64_t loss_grace_ns = 0;`
  (Default `0` MUST preserve 100% of existing `test_tracker_identity.cpp` fail-closed behavior!)
- Add private fields (no `std::optional`): `bool has_lost_since_{false}; std::uint64_t lost_since_ns_{0};`
- Reset `has_lost_since_ = false; lost_since_ns_ = 0;` inside `revoke(...)`.
- In `update(...)`:
  - When `target == tracks.end()`:
    - If `config_.loss_grace_ns == 0`: keep exact existing `return hold(UpdateStatus::TargetLost);`.
    - If `config_.loss_grace_ns > 0`:
      - If `!has_lost_since_`: set `has_lost_since_ = true; lost_since_ns_ = now_ns;`.
      - If `now_ns - lost_since_ns_ <= config_.loss_grace_ns`:
        keep `state_ == SubjectState::Locked` and `epoch_` UNCHANGED, `observation_.reset()`, `last_obs_ns_ = obs_ns`, return `{UpdateStatus::Coasting, std::nullopt}`.
      - Else: return `hold(UpdateStatus::TargetLost)`.
  - When `target != tracks.end()`: clear `has_lost_since_ = false; lost_since_ns_ = 0;` and run existing crossing ambiguity + observation update.
  - Note: in `select(...)`, `epoch_` increments as before; in `rebind_track(...)` below, `epoch_` stays UNCHANGED so `FOLLOW` survives brief ID switches safely!
- Add method:
  ```cpp
  bool rebind_track(std::uint64_t session_id, std::uint64_t epoch,
                    std::uint64_t new_track_id, std::uint64_t obs_ns,
                    std::uint64_t now_ns, const std::vector<TrackedObject>& tracks);
  ```
  - Returns `true` ONLY if `session_id == session_id_ && epoch == epoch_ && state_ == SubjectState::Locked && has_lost_since_`, `obs_ns > last_obs_ns_`, `now_ns >= obs_ns`, `now_ns - obs_ns <= config_.max_observation_age_ns`, `now_ns - lost_since_ns_ <= config_.loss_grace_ns`, and `new_track_id` uniquely matches one track in `tracks` with NO ambiguous crossing against other tracks (`score >= min_ambiguity_score && overlap >= ambiguity_iou_thresh`).
  - Sets `track_id_ = new_track_id`, clears `has_lost_since_ = false; lost_since_ns_ = 0;`, updates `last_obs_ns_ = obs_ns` and `observation_`, does NOT increment `epoch_`.

### 2. Lightweight NV12 Appearance Re-ID (`src/tracking/appearance_reid.{hpp,cpp}`)
- Register `src/tracking/appearance_reid.cpp` in `pocket_tracking` (`CMakeLists.txt`).
- Zero steady-state heap allocations (`std::array<float, 64>` descriptor).
- Upper-portrait ROI from packed NV12 (`640×360` or general `width×height` passed in):
  - `x` in `[x1 + 0.15*w, x2 - 0.15*w]`, `y` in `[y1 + 0.05*h, y1 + 0.65*h]` clamped inside image bounds.
  - Subsample `2×2` for `< 0.1 ms` Cortex-A55 runtime.
  - 16-bin Y histogram (weighted `0.25f` total) + 24-bin U histogram (weighted `0.375f`) + 24-bin V histogram (weighted `0.375f`), each sub-histogram L1-normalized to sum to its weight so overall descriptor sums to `1.0f`.
- Functions/class:
  ```cpp
  using AppearanceFeature = std::array<float, 64>;
  bool extract_nv12_appearance(const std::uint8_t* nv12, int width, int height,
                               const Detection& box, AppearanceFeature& out);
  float bhattacharyya_similarity(const AppearanceFeature& a, const AppearanceFeature& b);
  struct ReIdConfig {
      float min_similarity = 0.78f;
      float min_margin = 0.08f;
      float min_height_ratio = 0.55f;
      float max_height_ratio = 1.80f;
      float max_center_shift_ratio = 1.25f; // normalized by max(image_w, image_h)
      float gallery_ema_alpha = 0.15f;
  };
  class ReIdMatcher {
  public:
      explicit ReIdMatcher(ReIdConfig config = {}) : config_(config) {}
      void reset();
      void observe(const std::uint8_t* nv12, int width, int height, const Detection& box);
      std::optional<std::uint64_t> match(const std::uint8_t* nv12, int width, int height,
                                         const std::vector<TrackedObject>& tracks) const;
  private:
      ReIdConfig config_;
      bool has_gallery_{false};
      AppearanceFeature gallery_{};
      Detection last_box_{};
  };
  ```
- `match(...)`: skips invalid/tiny boxes, checks height ratio in `[min_height_ratio, max_height_ratio]` and normalized center shift `<= max_center_shift_ratio` (wait: make `max_center_shift_ratio` relative to `image_w` for X and `image_h` for Y, or Euclidean distance / `max(w, h) <= 0.65f` — let's use `0.65f` of `width` in `studio_bridge` or check `hypot(dx, dy) / max(w, h) <= config_.max_center_shift_ratio` with default `0.65f`!). Requires `best_sim >= min_similarity` AND (`second_best_sim < 0` or `best_sim - second_best_sim >= min_margin`).

### 3. Pose Second-Stage Threshold & Tuned ByteTrack (`src/inference/yolo_pose_postprocess.{hpp,cpp}`, `src/inference/bpu_yolo_pose.{hpp,cpp}`, `src/app/studio_bridge.cpp`)
- Add `explicit YoloPosePostProcess(float score_threshold = 0.35f);` (keep default `0.35f` so all existing tests stay identical!). Validate `0.0f < score_threshold && score_threshold < 1.0f` else throw `std::invalid_argument`. Store `threshold_logit_ = std::log(t / (1.0f - t))`.
- Add optional second parameter `float score_threshold = 0.35f` to `BpuYoloPoseDetector(const std::string& model_path, float score_threshold = 0.35f);` passing it to `YoloPosePostProcess`.
- In `src/app/studio_bridge.cpp`:
  - Pass `0.22f` to `BpuYoloPoseDetector` so ByteTrack receives `0.22..0.45` low-confidence recovery boxes during fast motion / partial turn.
  - Tune `ByteTracker` config: `track_high_thresh = 0.45f`, `track_low_thresh = 0.15f`, `new_track_thresh = 0.55f`, `match_thresh = 0.88f`, `low_match_thresh = 0.40f`, `track_buffer = 60`, `max_time_lost_ns = 2'000'000'000`.
  - Tune `SubjectSelector` config: `loss_grace_ns = 2'000'000'000`.
  - Raise `servo_config().max_rate_ddeg_s = 140` (`14.0 °/s`).
  - Wire `tracking::ReIdMatcher reid_`:
    - On `select_subject`/`auto_select`: `reid_.reset()`.
    - On `UpdateStatus::Ok`: `reid_.observe(frame_->nv12.data(), width, height, update.observation->box)`.
    - On `UpdateStatus::Coasting`:
      - Try `reid_.match(frame_->nv12.data(), width, height, tracks_)`; if returned `id`, call `selector_.rebind_track(session_, selector_.epoch(), *id, frame_->pts_ns, now, tracks_)`. If rebound succeeds, observe & update anchor normally!
      - If still coasting (not rebound): keep `tracking_state_ = "searching"`, keep `subject_id` in telemetry as `selector_.locked_track_id()` (add `std::uint64_t locked_track_id() const { return state_ == SubjectState::Locked ? track_id_ : 0; }` to `SubjectSelector`!), emit `servo_status_ = "searching"`, `servo_output_ = {}` (STRICTLY zero velocity during search!).
    - Note: do NOT treat `UpdateStatus::Coasting` as `subject_lost` (so `studio_bridge` does NOT cancel or force-drop `FOLLOW` during the 2 s grace!). Only trigger `cancel()` / `subject_lost` when `selector_.state() != SubjectState::Locked` (i.e., after 2 s expiry or ambiguous crossing or explicit cancel).

### 4. Widened Gimbal Envelope, Boundary-Hold, Faster Follow & GIL Jitter Resilience (`web/gimbal_controller.py`, `web/server.py`)
- `web/gimbal_controller.py`:
  - Update constants (well inside C-20T `±160°` yaw / `-105°..+145°` pitch mechanical travel!):
    ```python
    YAW_LIMIT, PITCH_LIMIT = 65.0, 35.0
    HARD_LIMIT_MARGIN_DEG = 5.0
    MAX_RATE = 14.0
    FOLLOW_RATE = 10.0
    FOLLOW_PROFILES = {
        "cinema": (6.0, 22.0),    # (max_rate_dps, max_accel_dps2)
        "standard": (10.0, 36.0),
        "sport": (14.0, 55.0),
    }
    SOFT_LIMIT_TAPER_DEG = 6.0
    ```
  - **Keep ALL safety timing constants unchanged**: `PERIOD_NS = 10_000_000`, `DEAD_MAN_NS = 400_000_000`, `FEEDBACK_NS = 30_000_000`.
  - **Boundary-Hold in `FOLLOW`**:
    - In `_follow_rates(now)`:
      - Keep `_taper` clamping outward speed to `0.0` at `abs(angle) >= limit` (NOT revoking `FOLLOW`!).
      - Set `boundary_hold = any(abs(angle) >= limit and target_rate * angle > 0 ...)` (expose `boundary_hold` in `snapshot()`).
      - Hard-revoke `"encoder soft limit"` ONLY if `abs(mtr_yaw) >= YAW_LIMIT + HARD_LIMIT_MARGIN_DEG` (`70°`) or `abs(mtr_pitch) >= PITCH_LIMIT + HARD_LIMIT_MARGIN_DEG` (`40°`)!
      - Allow inward motion (`rate * angle <= 0`) even when at `65°..69.9°` or `35°..39.9°`, and allow the other axis to keep tracking!
      - In `_outward(rates)` for **manual `ARMED` jog**: keep exact existing hard stop at `YAW_LIMIT` / `PITCH_LIMIT` (`65°` / `35°`). For **`FOLLOW`**, check against `limit + HARD_LIMIT_MARGIN_DEG` (`70°` / `40°`) so boundary-hold works seamlessly without spurious revocation!
      - Same in `tick()` feedback check: for `FOLLOW`, hard-limit revoke uses `YAW_LIMIT + HARD_LIMIT_MARGIN_DEG` / `PITCH_LIMIT + HARD_LIMIT_MARGIN_DEG`; for `ARMED`/`RECENTERING`, keep `YAW_LIMIT` / `PITCH_LIMIT`.
  - **Python GIL Jitter Resilience**:
    - In `tick()`:
      - If `self.port is not None and elapsed >= FEEDBACK_NS` (`30 ms`): hard-revoke `"missed UART tick"` (unchanged safety guarantee!).
      - If `self.port is not None and 2 * PERIOD_NS <= elapsed < FEEDBACK_NS` (`20..30 ms` single jitter tick) and `self.state == "FOLLOW"`: do NOT revoke; command safe `(0.0, 0.0)` for that single tick so a brief Python GC/GIL pause never kills tracking!
- `web/server.py`:
  - In `Studio._follow_plan(...)`:
    - When `servo.get("status") == "searching"`: require `subject == self.subject_id`, `latest.get("subject_epoch") == self.subject_epoch`, and `fresh_frame(camera, now)` (do NOT require `tracks` to contain `subject` or `framing.anchor` to be non-null!), and return `(0.0, 0.0)` (safe hold while searching during `2.0 s` grace!).
  - In `Studio.telemetry()` for `x5`:
    - Pass through `tracking_state` (`"locked" | "searching" | "observing"`), `eis`, `gesture`, and `bpu.power_mode` + `eco_mode`!
    - When `latest.get("tracking_state") == "searching"` and `latest.get("subject_id") == self.subject_id` and `latest.get("subject_epoch") == self.subject_epoch` and `camera["fresh"]`, keep `subject = self.subject_id` and pass through `servo` (`status == "searching"`).
    - Also synchronize `self.record_started` when `latest.get("record", {}).get("active")` transitions `False → True` or `True → False` (for pose-gesture recording!).

### 5. F3 Anti-Shake: Opt-in Subject-Excluded EIS (`src/app/studio_bridge.cpp`, `web/server.py`)
- Reuse existing `eis::EisStabilizer` (`src/eis/eis_stabilizer.hpp`, `static constexpr bool feeds_back_to_gimbal = false`).
- `eis_enabled_` default `false`; bridge command `set_eis` (`enable`: `0|1`); HTTP endpoint `POST /api/stabilization/eis` (`{"enable": bool}`, time-barrier checked in `LIVE`).
- When `eis_enabled_` is `true` and a previous `640×360` Y plane exists:
  - Estimate background shift using `eis_.estimate_background_shift(prev_y_.data(), frame_->nv12.data(), width, height, width, exclude_roi)` where `exclude_roi` is the union of previous & current locked subject box (expanded slightly) if locked.
  - Compute `eis_win_ = eis_.update(motion, width, height)`.
  - On JPEG publish (`should_publish`), stabilize a dedicated `eis_nv12_` buffer via `eis_.crop_and_resize_nv12(frame_->nv12.data(), width, height, eis_win_, eis_nv12_.data())` and encode `eis_nv12_` to `live.jpg`!
  - NEVER feed `eis_win_` or `motion` back to `ByteTracker`, `SubjectSelector`, or `VisualServo`!
- Telemetry field: `"eis":{"enabled":bool,"dx_px":double,"dy_px":double,"retain_w":double}`.
- Also expose `set_eis` restore in `start_live()` when `self.eis_enabled` is `True`.

### 6. F4-Eco: Adaptive 30 Hz ↔ 10 Hz BPU Power-Saving & Pose Gesture Recording (`src/app/studio_bridge.cpp`, `web/server.py`)
- **Adaptive BPU Eco Mode**:
  - `eco_mode_` default `true` (toggleable via bridge command `set_eco_mode` `enable: 0|1` and HTTP `POST /api/power/eco` `{"enable": bool}`).
  - Track `last_activity_ns_` (updated whenever `!tracks_.empty()`, `selector_.state() == Locked`, `auto_lock_`, `recording_`, `select`, or `eco_mode_ == false`).
  - When `eco_mode_` is `true` AND `selector_.state() != Locked` AND `!recording_` AND `tracks_.empty()` AND `now - last_activity_ns_ >= 2'000'000'000`:
    - Enter `power_mode_ = "eco_10hz"`: run BPU inference on every 3rd frame (`++eco_skip_ % 3 == 0`).
    - On skipped frames, STILL update `frame_ = std::move(frame)` and emit telemetry with fresh `frame_->pts_ns` so `bridge.ready()` and `camera.fresh` stay **`100%` `True`** at 30 Hz!
  - On ANY detection (`!tracks_.empty()`), or `select` / `set_auto_lock(1)` / `record_start` / `set_eco_mode(0)`: immediately switch back to `power_mode_ = "active_30hz"` on the very next frame!
  - Telemetry: `"bpu":{..., "power_mode":"active_30hz"|"eco_10hz", "eco_mode":bool}`.
- **Opt-in Pose Gesture Recording (`interaction::GestureRecordController`)**:
  - Reuse existing `interaction::GestureRecordController` (`authorizes_gimbal_motion == false`, `600 ms` dwell, `1.5 s` cooldown, strict single-person check).
  - `gesture_record_enabled_` default `false`; bridge command `set_gesture_record` (`enable`: `0|1`); HTTP `POST /api/record/gesture` (`{"enable": bool}`).
  - In pose mode when `gesture_record_enabled_` is `true`:
    - `multi_person = (tracks_.size() > 1)`.
    - If `pose_detections_.size() == 1 && !multi_person`: check COCO-17 `left_wrist (9)`, `right_wrist (10)`, `left_shoulder (5)`, `right_shoulder (6)`, `left_eye (1)`, `right_eye (2)`, `nose (0)` (scores `>= 0.45f`). In raw ISP coords remember Y is flipped 180° (convert to upright `y = height - pt.y` first!):
      - `one_hand_raised`: exactly one wrist clearly above eye/nose level (`wrist_y < ref_head_y - 0.04f * height`) and the other wrist NOT raised above shoulder (or low confidence).
      - Map `one_hand_raised` → `!recording_ ? GestureType::OpenPalmStart : GestureType::ClosedFistStop`; else `GestureType::None`.
    - Feed `gesture_ctrl_.update(gesture, multi_person, frame_->pts_ns)`. If `decision.toggle_recording`: call `start_recording()` or `stop_recording()` cleanly (catching errors without crashing bridge!).
  - Telemetry: `"gesture":{"enabled":bool,"cue":"idle"|"confirming_start"|"confirming_stop"|"recording"|"cooldown"|"rejected_ambiguous"}`.

### 7. Studio UI Updates (`web/index.html`, `web/styles.css`, `web/app.js`)
- Update yaw/pitch meters (`#yaw-limit`, `#pitch-limit`), `#gimbal-dial` gauge scale, and sparkline axis range dynamically from `g.yaw_limit` / `g.pitch_limit` (`±65°` / `±35°`).
- Update follow profile option labels (`柔和 6°/s`, `标准 10°/s`, `敏捷 14°/s`).
- Show `#view-subject` badge clearly for `searching` (`搜寻中 #N`), and `#gimbal-note` for `searching` (`目标短暂遮挡，搜寻中（保持零速）`) and `boundary_hold` (`已达软限位边界，等待目标回框`).
- Add compact toggles in the live panel for: **电子防抖 EIS** (`#eis-toggle`), **手势录控** (`#gesture-toggle`), **空闲节能 10Hz** (`#eco-toggle`), keeping matte obsidian Cinema Instrument look and strict `default-src 'self'` CSP!
- Show `bpu.power_mode` (`30Hz` / `ECO 10Hz`) in telemetry tile.
- In `web/app.js`, pass `epoch: view.epoch` on `/api/framing/preset` & `/api/gimbal/profile` as already done, and add time-barrier safe calls for the 3 new toggles.

### 8. Unit Tests
- Expand `tests/identity/test_tracker_identity.cpp`:
  - `loss_grace_ns` coasting keeps `Locked` + same `epoch_` + `observation == nullopt` for `<= 2s`, recovers same ID without epoch bump, expires after `> 2s`.
  - `rebind_track` succeeds only during coasting with matching session/epoch and no crossing ambiguity, keeps `epoch_` unchanged.
  - `extract_nv12_appearance` + `bhattacharyya_similarity` + `ReIdMatcher` distinguishes two differently colored persons and enforces uniqueness margin.
- Update/expand `tests/test_studio_server.py`:
  - Update limit tests to match `YAW_LIMIT = 65.0`, `PITCH_LIMIT = 35.0`, `HARD_LIMIT_MARGIN_DEG = 5.0`, `FOLLOW_PROFILES = {cinema:6, standard:10, sport:14}`.
  - Test `FOLLOW` boundary-hold at `65°`/`35°` (stays `FOLLOW` at `0 °/s`, inward motion allowed!) and hard revoke at `70°`/`40°`.
  - Test `servo.status == "searching"` with empty `tracks` returns `(0, 0)` without revoking `FOLLOW`.
  - Test `25 ms` GIL jitter tick on a port-backed controller in `FOLLOW` outputs `(0, 0)` without revoking, while `30 ms` hard-revokes `"missed UART tick"`.
  - Test `/api/stabilization/eis`, `/api/power/eco`, `/api/record/gesture` endpoints (verifying `armed == False`, `nonzero_cmds == 0`, stale LIVE barrier rejected with `409`).
- Keep `CMakeLists.txt` linking `pocket_extensions` for `pocket_studio_bridge` (already done in F2!) and adding `src/tracking/appearance_reid.cpp` to `pocket_tracking`.

## Verification Criteria
1. `python -B -m unittest discover -s tests -p 'test_*.py' -v` passes 100% locally (0 failures/errors).
2. Clean `git diff` strictly inside allowed scope; zero edits to non-touch directories.
3. Return concise summary of changed files, key design choices, and test results.
