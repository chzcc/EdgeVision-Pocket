# Workorder F2: YOLOv11n-Pose Face/Head ActiveTrack, 100 Hz Follow Slew Smoothing & Zero-Copy/NEON Perf

> **Tier**: `L3-high` (`execute`) · **Auditor**: `L4-high` (`readonly`)
> **Workspace**: `E:\WorkFile\RK3588\EdgeVision-Pocket`
> **Strict Rule**: Do NOT search Windows drives for compilers, Docker, or SSH. Only run `python -B -m unittest discover -s tests -p 'test_*.py' -v` for local verification (C++ X5 build & CTest will run on RDK X5 after audit).

## Hard Non-Touch Boundaries
MUST NOT modify, delete, or stage:
- `docs/site/**`
- `docs/EdgeVision-Pocket-Phase0/**`
- `scripts/pocket_workflow.py`
- `tests/test_pocket_workflow.py`
- `configs/hardware/hardware.yaml`
- `EdgeVision-RK/**`
- `先飞云台/**`

## Verified RDK X5 BPU Model Contract
Pre-installed model on RDK X5:
- Path: `/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/yolo11n_pose_bayese_640x640_nv12.bin` (`3.74 MB`, `57.96 FPS`, `min=8.83 ms`, `avg=17.20 ms` on BPU core 0).
- `input[0]`: `(1, 3, 640, 640)`, `HB_DNN_IMG_TYPE_NV12`, `HB_DNN_LAYOUT_NCHW`, `quantiType=NONE`, `alignedByteSize=614400`.
- 9 dense `float32` (`HB_DNN_TENSOR_TYPE_F32`, `quantiType=NONE`) outputs across strides `{8, 16, 32}` (`grid = {80, 40, 20}`):
  - cls: `(1, H, W, 1)` — **NOTE**: X5 reports **`HB_DNN_LAYOUT_NCHW`** with dense stride `(H*W*4, W*4, 4, 4)`! Accept either `HB_DNN_LAYOUT_NCHW` or `HB_DNN_LAYOUT_NHWC` for `(1, H, W, 1)`. Single person class logit (`output[0,3,6]`).
  - box: `(1, H, W, 64)` — `HB_DNN_LAYOUT_NHWC`, dense, 16-bin DFL LTRB (`output[1,4,7]`), identical to `yolo11n_detect`.
  - kpt: `(1, H, W, 51)` — `HB_DNN_LAYOUT_NHWC`, dense, 17 COCO keypoints × `(raw_x, raw_y, raw_logit)` (`output[2,5,8]`):
    - `x_in = (raw_x * 2.0f + static_cast<float>(grid_x)) * stride` (verified from `/app/pydev_demo/utils/postprocess_utils.py:459`: `anchor - 0.5 == grid_x`)
    - `y_in = (raw_y * 2.0f + static_cast<float>(grid_y)) * stride`
    - `score = 1.0f / (1.0f + std::exp(-raw_logit))` (verified from `/app/pydev_demo/utils/draw_utils.py:187`: keypoint score is a **raw logit** pre-sigmoid!)
    - Un-letterbox from `640×640` to `640×360` (`yolo_pad_rows = 140`):
      `x = std::clamp(x_in, 0.0f, 640.0f)`, `y = std::clamp(y_in - 140.0f, 0.0f, 360.0f)`.
    - COCO-17 indices used: `0=nose`, `1=left_eye`, `2=right_eye`, `3=left_ear`, `4=right_ear`, `5=left_shoulder`, `6=right_shoulder`.
- Output memory is `3.90 MB` vs `4.84 MB` for `yolo11n_detect` (`−19.4%`).

## GCC 11/12 Strict Warning Hygiene
Project compiles with `-std=c++17 -O3 -Wall -Wextra -Werror` on BOTH GCC 11.2.0 (X5 aarch64) and GCC 12.2.0 (x86_64).
- Avoid private `std::optional<T>` members in hot structs/classes; prefer explicit `bool has_..._{false}; T ..._{};`.
- Avoid implicit narrowing, unused parameters/variables, or unguarded NEON alignment assumptions (use `std::memcpy` staging when reading potentially unaligned byte spans).

## Required Implementation Scope

### 1. Fused Zero-Copy Rotate-180 + Letterbox (`src/inference/yolo_postprocess.{hpp,cpp}`)
Add:
```cpp
bool copy_nv12_640x360_rotated180_into_letterbox_640x640(
    Nv12View source, std::uint8_t* destination, std::size_t destination_size);
```
- Validates `destination`, `destination_size == yolo_input_bytes`, `fits(source.y, yolo_height)`, `fits(source.uv, yolo_height / 2)`, and non-overlapping source/destination.
- Writes rotated Y rows directly into `destination + pad_bytes` and rotated UV pair-reversed rows directly into `destination + y_bytes + pad_bytes / 2` (handles arbitrary `stride >= yolo_width` row-by-row!).
- Use ARM64 NEON fast path (`vrev64q_u8` + `vextq_u8` for Y, `vrev64q_u16` + `vextq_u16` with typed staging for UV pairs) under `#if defined(__ARM_NEON) || defined(__aarch64__)`, with exact byte-for-byte scalar fallback.
- Do NOT break or alter `rotate_nv12_180` or `copy_nv12_640x360_into_letterbox_640x640`.

### 2. YOLOv11n-Pose Postprocess (`src/inference/yolo_pose_postprocess.{hpp,cpp}`)
- Define:
  ```cpp
  inline constexpr std::size_t pose_keypoint_count = 17;
  inline constexpr std::array<std::array<int, 4>, 9> yolo_pose_output_shapes{{
      {1, 80, 80, 1}, {1, 80, 80, 64}, {1, 80, 80, 51},
      {1, 40, 40, 1}, {1, 40, 40, 64}, {1, 40, 40, 51},
      {1, 20, 20, 1}, {1, 20, 20, 64}, {1, 20, 20, 51},
  }};
  struct PoseDetection {
      tracking::Detection box;
      std::array<composition::Keypoint, pose_keypoint_count> keypoints{};
  };
  struct YoloPoseResult {
      enum class Status { ok, invalid_tensor, nonfinite_tensor };
      Status status = Status::ok;
      std::vector<PoseDetection> detections;
  };
  composition::PoseKeypoints to_pose_keypoints(const PoseDetection& detection);
  void rotate_pose_detections_180(std::vector<PoseDetection>& detections);
  class YoloPosePostProcess {
  public:
      YoloPoseResult decode(const std::array<YoloTensorView, 9>& tensors) const;
  private:
      mutable std::vector<...> candidate_cells_; // pre-reserved scratch, zero steady-state alloc
      mutable std::vector<PoseDetection> candidates_;
  };
  ```
- Actually verify `YoloPosePostProcess` has no thread-safety surprises: document single-owner (`decode` is single-threaded per instance). Keep `decode(...) const` compatible with `YoloPostProcess`.
- Validate all 9 tensors (non-null `data`, exact `shape`, exact `size`). Reject non-finite values in cls/box/kpt tensors (only scan kpt values for candidate cells or full tensor — scanning full tensor via NEON `has_nonfinite` keeps fail-closed semantics consistent with `yolo_postprocess.cpp`, wait: scanning `1.7 MB` of kpt floats per frame is only ~`0.15 ms` on Cortex-A55? Better: validate finiteness of `cls` tensor + `boxes`/`kpts` of **candidate cells** via exact `std::isfinite` OR NEON scan; full-tensor `cls` check guarantees zero NaN candidates, and candidate-cell `boxes`/`kpts` check avoids reading `3.4 MB` of untouched cells on every frame, saving ~1–2 ms CPU and DDR bandwidth on Cortex-A55! Document that optimization explicitly).
- Apply `threshold_logit = log(0.35 / 0.65)`, DFL box decode, NMS (`IoU >= 0.45f`), clamp boxes & all 17 keypoints after subtracting `yolo_pad_rows = 140`.
- `rotate_pose_detections_180`: rotates `box` AND all 17 keypoints (`x = 640 - x`, `y = 360 - y`).
- `to_pose_keypoints`: maps `0=nose`, `1=left_eye`, `2=right_eye`, `3=left_ear`, `4=right_ear`, `5=left_shoulder`, `6=right_shoulder`.

### 3. BPU YOLOv11n-Pose Detector (`src/inference/bpu_yolo_pose.{hpp,cpp}`)
- Mirrors `bpu_yolo.{hpp,cpp}` RAII & DMA-safety (`Task` destructor, `dma_in_flight` guard, `hbSysAllocCachedMem`, `hbSysFlushMem`).
- API:
  ```cpp
  struct BpuYoloPoseResult {
      std::vector<PoseDetection> detections;
      double letterbox_ms = 0;
      double infer_ms = 0;
      double postprocess_ms = 0;
  };
  class BpuYoloPoseDetector {
  public:
      explicit BpuYoloPoseDetector(const std::string& model_path);
      ~BpuYoloPoseDetector();
      BpuYoloPoseDetector(const BpuYoloPoseDetector&) = delete;
      BpuYoloPoseDetector& operator=(const BpuYoloPoseDetector&) = delete;
      BpuYoloPoseResult detect(Nv12View frame, bool rotate_180 = false);
  private:
      struct Impl;
      std::unique_ptr<Impl> impl_;
  };
  ```
- Validates `count == 9`, matches all 9 shapes in `yolo_pose_output_shapes`, accepts `HB_DNN_LAYOUT_NCHW` OR `HB_DNN_LAYOUT_NHWC` for `(1, H, W, 1)` cls tensors, requires `HB_DNN_LAYOUT_NHWC` for 64/51 tensors, requires `HB_DNN_TENSOR_TYPE_F32`, `quantiType == NONE`, dense strides, exact `alignedByteSize`.
- When `rotate_180 == true`, uses `copy_nv12_640x360_rotated180_into_letterbox_640x640`; otherwise uses `copy_nv12_640x360_into_letterbox_640x640`.
- Does NOT run `rotate_pose_detections_180` inside `detect()` — let caller rotate detections back to raw ISP coordinates (matching `bpu_yolo.cpp` contract).

### 4. 4-Level Face/Head Framing Cascade + One-Euro Filter + Headroom Guard (`src/composition/framing_anchor.{hpp,cpp}`)
- Extend `PoseKeypoints` with `Keypoint left_ear{}, right_ear{};` (trailing default-initialized fields, 100% backward-compatible with aggregate initializers).
- Extend `AnchorSource` with `FacePartial, HeadSafeBbox`.
- Extend `AnchorMode` with `FaceHeadPriority`.
- Extend `AnchorConfig` with trailing default-initialized fields:
  ```cpp
  float min_face_score{0.45f};
  float face_partial_gain_scale{0.9f};
  float head_safe_gain_scale{0.45f};
  bool enable_one_euro{false};
  float one_euro_min_cutoff_hz{1.2f};
  float one_euro_beta{0.04f};
  float one_euro_d_cutoff_hz{1.0f};
  std::uint64_t one_euro_reset_gap_ns{500'000'000};
  ```
- Preserve 100% identical behavior for existing `AnchorMode::EyeLineWithShoulderFallback` and `AnchorMode::BboxBaseline`!
- In `AnchorMode::FaceHeadPriority`:
  1. **Level 1 (`EyeMidpoint`)**: both eyes `>= min_eye_score` → midpoint, `gain_scale = 1.0f`, learns `eye_minus_shoulder_offset` if both shoulders reliable.
  2. **Level 2 (`FacePartial`)**: any subset of `{left_eye, right_eye, nose, left_ear, right_ear}` with score `>= min_face_score` → confidence-weighted centroid, `gain_scale = face_partial_gain_scale (0.9f)`. If nose & both shoulders reliable and eyes were not seen, update `eye_minus_shoulder_offset` cautiously? Actually only update offset from `FacePartial` if NO valid eye offset exists yet or if `left_eye`/`right_eye` is part of the partial face set! (Safer against ear/side-tilt drift.)
  3. **Level 3 (`ShoulderFallback`)**: if `has_eye_offset_` and `now_ns - last_eye_ns_ <= max_fallback_ns` and both shoulders reliable → `shoulder + eye_minus_shoulder_offset`, `gain_scale = fallback_gain_scale (0.5f)`.
  4. **Level 4 (`HeadSafeBbox`)**: valid finite `bbox` (`x1 < x2 && y1 < y2`) → upper portrait anchor `((x1 + x2) * 0.5f, y1 + 0.22f * (y2 - y1))`, `gain_scale = head_safe_gain_scale (0.45f)`.
- **One-Euro 2D Filter** (private explicit `bool has_euro_{false};` + scalars — NO `std::optional`!):
  - Applied only when `config_.enable_one_euro` is `true` and result is valid.
  - Resets on `reset()`, non-monotonic timestamp, or gap `> one_euro_reset_gap_ns` (`500 ms`).
  - Uses standard Casiez et al. (2012) One-Euro formula per axis:
    `alpha(cutoff, dt) = 1.0 / (1.0 + 1.0 / (2 * pi * cutoff * dt))`
    `dx_hat = lowpass(dx, alpha(d_cutoff, dt))`
    `cutoff = min_cutoff + beta * abs(dx_hat)`
    `x_hat = lowpass(x, alpha(cutoff, dt))`
- **Headroom guard helper**:
  ```cpp
  tracking::Point2f headroom_adjusted_reference_px(
      FramingPreset preset, int width, int height,
      const tracking::Detection& bbox, const AnchorResult& anchor);
  ```
  - Starts from `preset_reference_px(preset, width, height)`.
  - If `anchor.valid && width > 0 && height > 0 && bbox.y1 < bbox.y2 && std::isfinite(bbox.y1)`:
    when `bbox.y1 < 0.08f * height` and `anchor.anchor_px.y < 0.50f * height`, shift `ref.y` downward by `std::min(0.06f * height, (0.08f * height - bbox.y1) * 0.75f)` (so visual servo pitches up slightly to preserve headroom!). Clamp `ref.y` to `<= 0.50f * height`.

### 5. Studio Bridge Upgrade (`src/app/studio_bridge.cpp`)
- Default `--model` → `"/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/yolo11n_pose_bayese_640x640_nv12.bin"`.
- Add CLI flag `--detector-mode pose|detect` (default `pose`). If `--detector-mode detect` is passed without an explicit `--model`, default `--model` to the legacy `yolo11n_detect_bayese_640x640_nv12.bin` path!
- Remove the `345 KB` `upright_` array from `Studio`; call `pose_detector_->detect(packed_yolo_frame(...), true)` in pose mode (for legacy `--detector-mode detect`, allocate a fallback buffer only if needed).
- Configure `FramingAnchor` with `AnchorMode::FaceHeadPriority`, `enable_one_euro = true`.
- Configure `VisualServo` with `ServoMode::FeedforwardLatencyComp`, `max_rate_ddeg_s = 60` (`6 °/s`, clamped further by Python controller profile).
- Wire `interaction::SelfieSelector` (`auto_lock_` default `false`): when `auto_lock_` is `true` and no subject is currently locked, feed `tracks_` to `selfie_selector_.update(tracks_, width, height)`; if it returns a stable `track_id`, select it! (`SelfieSelector::authorizes_gimbal_motion == false` — NEVER arms or moves the gimbal!).
- Track-to-Pose matching: store latest `pose_detections_` per frame; when `selector_.current_observation()` is valid, match the best `PoseDetection` by IoU `>= 0.30f` (else empty `PoseKeypoints{}` so anchor gracefully falls back to `HeadSafeBbox`).
- Use `headroom_adjusted_reference_px(preset_, width, height, box, anchor_result_)` for `VisualServo::compute(...)` (in upright preview coordinates: mirror `box` 180° to upright coords first when calling `headroom_adjusted_reference_px`, matching `point = {width - x, height - y}`).
- Add bridge commands:
  - `set_framing`: `preset` string (`"center"` | `"left_third"` | `"right_third"`) — note `parse()` currently only quotes `key == "cmd"`, so extend `parse()` to accept quoted strings for `key == "preset"` (or all string values safely)!
  - `set_auto_lock`: `enable` integer (`0` or `1`).
- Keep `B1` decoupled 30 Hz telemetry timing (`jpeg_publish_ns = 100 ms`, `telemetry_heartbeat_ns = 50 ms`, flush JSON BEFORE steady-state `jpeg_.publish()`) 100% intact!
- Additive telemetry JSON fields:
  - `framing`: `{"preset":"center","reference_x":0.5,"reference_y":0.35,"anchor":[x,y]|null,"source":"eye_midpoint"|"face_partial"|"shoulder_fallback"|"head_safe_bbox"|"bbox_baseline"|"expired"|"invalid","face_points":null|{"left_eye":[x,y]|null,"right_eye":[x,y]|null,"nose":[x,y]|null}}` (normalized `[0,1]` in raw ISP coords, matching `tracks` and `anchor`).
  - `auto_lock`: `true|false`
- NEON-accelerate `JpegPublisher::encode` YCbCr scanline packing under `#if defined(__ARM_NEON) || defined(__aarch64__)` (processing 16 pixels per iteration with `vld1q_u8`, `vld2_u8`, `vzip1_u8`/`vzip2_u8` or `uint8x16x3_t` + `vst3q_u8`), preserving exact byte-for-byte equivalence with scalar loop!

### 6. CMake Wiring (`CMakeLists.txt`)
- `pocket_yolo_postprocess`: add `src/inference/yolo_pose_postprocess.cpp`, `target_link_libraries(pocket_yolo_postprocess PUBLIC pocket_imaging pocket_tracking)`.
- `pocket_studio_bridge`: add `src/inference/bpu_yolo_pose.cpp` and link `pocket_extensions` (for `interaction::SelfieSelector`).
- Under `BUILD_TESTING`: add `test_yolo_pose_postprocess` (`tests/inference/test_yolo_pose_postprocess.cpp`).

### 7. Gimbal Follow Profiles, 100 Hz Slew Smoothing & Soft-Limit Taper (`web/gimbal_controller.py`, `web/server.py`, `web/index.html`, `web/styles.css`, `web/app.js`)
- `web/gimbal_controller.py`:
  - Add constants:
    ```python
    FOLLOW_PROFILES = {
        "cinema": (4.0, 18.0),    # (max_rate_dps, max_accel_dps2)
        "standard": (6.0, 28.0),
        "sport": (8.0, 45.0),
    }
    SOFT_LIMIT_TAPER_DEG = 4.0
    ```
  - Add optional keyword arg `follow_slew=False` to `GimbalController.__init__` (default `False` so ALL existing unit tests asserting exact first-tick rates keep passing!).
  - Add `self.follow_profile = "standard"`.
  - Add `set_follow_profile(self, name)`: validates `name in FOLLOW_PROFILES` else raises `ControlError(400, "invalid follow profile")`; updates `self.follow_profile`.
  - In `_follow_rates(self, now)`:
    - Clamp rates to profile's `max_rate_dps` (instead of hardcoded `FOLLOW_RATE` — note `"standard"` is still `6.0`).
    - **Soft-limit taper**: when moving outward (`rate * angle > 0` for yaw, `(-rate) * angle > 0` for pitch) and `limit - abs(angle) < SOFT_LIMIT_TAPER_DEG`, scale that axis's rate by `max(0.0, (limit - abs(angle)) / SOFT_LIMIT_TAPER_DEG)` before quantizing to `0.1 °/s`. Keep hard revocation at `>= limit` 100% intact!
  - In `_command(self, now)` when `self.state == "FOLLOW"` and `self.follow_slew` is `True`:
    - Slew-limit `self.output` toward target `rates` by `max_delta = max_accel_dps2 * dt` (with `dt = min(elapsed, 2 * PERIOD_NS) / 1e9`), quantized to `0.1 °/s`.
    - **Safety invariant**: Whenever `state != "FOLLOW"`, or `_revoke` fires (E-STOP, disarm, subject lost, dead-man, soft limit, UART fault), return `(0.0, 0.0)` **immediately with zero ramp**!
  - Expose `follow_profile=self.follow_profile` in `snapshot()`.
  - Keep ALL safety constants (`YAW_LIMIT=25`, `PITCH_LIMIT=15`, `MAX_RATE=8`, `PERIOD_NS=10ms`, `DEAD_MAN_NS=400ms`, `FEEDBACK_NS=30ms`) UNCHANGED!
- `web/server.py`:
  - Set `follow_slew=(self.mode == "x5")` in `Studio._controller(...)`.
  - Track `self.framing_preset = "center"` and `self.auto_lock = False`.
  - Add local same-origin POST endpoints:
    - `/api/framing/preset` (`{"preset": "center"|"left_third"|"right_third"}`) — validates, updates `self.framing_preset`, forwards `set_framing` to bridge when `LIVE` in `x5` mode.
    - `/api/subject/auto_lock` (`{"enable": true|false}`) — validates strict `bool`, updates `self.auto_lock`, forwards `set_auto_lock` to bridge when `LIVE` in `x5` mode. NEVER arms or moves gimbal!
    - `/api/gimbal/profile` (`{"profile": "cinema"|"standard"|"sport"}`) — calls `self.gimbal.set_follow_profile(...)`.
  - Update `_mock_observation` so `framing` includes `preset`, `reference_x`, `reference_y`, `face_points`, and `source: "eye_midpoint"`, and `telemetry()` includes `auto_lock`.
  - Also forward `framing_preset` & `auto_lock` to bridge right after `bridge.wait_ready()` in `start_live()` so settings survive `STANDBY → LIVE` restarts.
  - Keep `FRAME_FRESH_NS = 150_000_000` and B1 `frame_age_ms` intact.
- `web/index.html`, `web/styles.css`, `web/app.js`:
  - Add compact Cinema Instrument controls in the right live sidebar (matching matte obsidian aesthetic, zero inline scripts/styles, `default-src 'self'` CSP clean):
    - 构图预设 select/segmented buttons (`居中眼线` / `左三分` / `右三分`)
    - 自动人像居中 toggle (`#auto-lock`)
    - 跟拍手感 select (`柔和 4°/s` / `标准 6°/s` / `敏捷 8°/s`)
  - In `web/app.js`:
    - Render `framing.face_points` (`left_eye`, `right_eye`, `nose`) as subtle cyan/amber dots on `#hud` when present (properly honoring `rotate.checked` 180° flip!).
    - Use `framing.reference_x` & `framing.reference_y` (default `0.5` / `0.35`) for the composition crosshair/rule-of-thirds reticle.
    - Show concise anchor source label (`EYE` / `FACE` / `SHOULDER` / `HEAD` / `BBOX`) in `#servo-hud` or `#view-subject` when locked.
    - Keep all E7 audit invariants (mobile sticky `#estop`, `armSeq`/`armPending`, `prefers-reduced-motion`, HiDPI canvas, hidden-tab pause).

### 8. Tests
- Create `tests/inference/test_yolo_pose_postprocess.cpp`:
  - Validates 9-tensor contract (including `NCHW` cls layout), exact DFL box + 17-keypoint decode with raw-logit sigmoid, un-letterbox `y - 140`, NMS, non-finite fail-closed rejection, `rotate_pose_detections_180`, and `copy_nv12_640x360_rotated180_into_letterbox_640x640` matching `rotate_nv12_180` + `copy_nv12_640x360_into_letterbox_640x640` byte-for-byte (both packed and strided input!).
- Update `tests/composition/test_composition_quality.cpp`:
  - Tests `AnchorMode::FaceHeadPriority` 4-level cascade (`EyeMidpoint` → `FacePartial` → `ShoulderFallback` → `HeadSafeBbox`).
  - Tests `OneEuroFilter2D` jitter suppression on steady input + fast tracking on step + reset after `> 500 ms` gap.
  - Tests `headroom_adjusted_reference_px` shifting `ref.y` down when `bbox.y1 < 0.08 * H`.
- Update `tests/test_studio_server.py`:
  - Tests `FOLLOW_PROFILES` validation & rate clamping.
  - Tests `follow_slew=True` smooth 100 Hz ramp + **instant `(0, 0)` on E-STOP/disarm**.
  - Tests soft-limit linear taper within `4.0°` of `25°`/`15°` + hard cutoff at limit.
  - Tests `/api/framing/preset`, `/api/subject/auto_lock` (verifies `armed == False`, `nonzero_cmds == 0`), `/api/gimbal/profile`.

## Verification Criteria
1. `python -B -m unittest discover -s tests -p 'test_*.py' -v` passes 100% locally (0 failures/errors).
2. Clean `git diff` strictly inside allowed scope; zero edits to non-touch directories.
3. Return a concise summary of changed files, key design choices, and test results.
