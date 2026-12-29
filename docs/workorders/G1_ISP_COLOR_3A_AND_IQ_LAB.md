# Workorder G1 — Embedded Imaging & ISP Stack (Color Science, ISP 3A, Objective IQ Lab ΔE2000, Hardware ISP Contract, Bridge/VPU Fusion & Live Studio UI)

## 0. Hard Constraints & Boundaries (READ FIRST)
1. **Repository root**: `E:\WorkFile\RK3588\EdgeVision-Pocket`.
2. **100% Offline Execution**: Both RDK X5 (`192.168.1.130`) and the C-20T gimbal are **powered OFF**. Do **NOT** run SSH, SCP, or any on-board commands, and do **NOT** touch `/dev/ttyS1`.
3. **NEVER touch, edit, delete, or stage**:
   - `docs/site/**`
   - `docs/EdgeVision-Pocket-Phase0/**`
   - `scripts/pocket_workflow.py`
   - `tests/test_pocket_workflow.py`
   - `configs/hardware/hardware.yaml` (`motion_authorized: false` MUST stay untouched)
   - `docs/tasks/P0..P8`
   - `../EdgeVision-RK/**` or `../先飞云台/**`
4. **Environment & Verification**:
   - Do **NOT** search Windows drives for C++ compilers, Docker, WSL, or SSH.
   - Ensure ALL C++ changes compile cleanly under GCC 11.2.0 aarch64 with `-std=c++17 -O3 -Wall -Wextra -Werror` (zero unused params/vars, zero sign-compare warnings, zero missing switch cases, zero uninitialized fields, explicit standard headers included!).
   - Locally run ONLY: `python -B -m unittest discover -s tests -p "test_*.py" -v` and `node --check web/app.js` (zero failures, zero errors).
5. **AI Isolation, Safety & CSP Invariants**:
   - BPU / Pose / Re-ID / EIS / `SharpnessEvaluator` / `Isp3AEngine` MUST ALWAYS consume untouched raw/standard NV12 (`0` bytes altered).
   - Never alter gimbal `90 90 90` / `90 90 00` protocol or motion safety gates.
   - Zero unverified X5 SDK symbols in hardware ISP code (keep `src/media/isp_controller.hpp` backend-abstract!).
   - Keep `web/index.html`, `web/app.js`, and `web/styles.css` strictly CSP-compliant (zero inline scripts or styles).
   - Never mislabel 8-bit `Flat` profile as 10-bit DJI D-Log M. Never fabricate unmeasured X5 hardware numbers in `docs/ROADMAP.md`.

---

## 1. Package 1 — Color Science & Zero-Alloc NV12 Color Pipeline
**Files**: `src/quality/color_spec.hpp`, `src/quality/color_pipeline.hpp`, `src/quality/color_pipeline.cpp`

1. `src/quality/color_spec.hpp`:
   - `enum class ColorMatrix { Unknown, Bt601, Bt709 };`
   - `enum class ColorRange { Unknown, Limited, Full };`
   - `struct ColorSpec { ColorMatrix matrix{ColorMatrix::Unknown}; ColorRange range{ColorRange::Unknown}; };`
   - `enum class ColorProfile { Standard, Flat, CinemaWarm, Portrait };`
   - `enum class ColorRangeMode { Auto, Limited, Full };` (wire modes: `auto`, `limited`, `full`; `auto` passes through when source range is `Unknown` and flags `range_applied = false`).
   - `struct ColorConfig`: `ColorProfile profile{ColorProfile::Standard}; ColorSpec input{}; ColorSpec output{}; bool split_preview{false}; float split_ratio{0.5f}; float sharpen_amount{0.0f}; int coring_threshold{6};`
   - String helpers `color_profile_name(ColorProfile)`, `parse_color_profile(std::string_view)`, `color_range_mode_name(ColorRangeMode)`, `parse_color_range_mode(std::string_view)`.
2. `src/quality/color_pipeline.{hpp,cpp}`:
   - `ColorPipeline`: precomputes exact 256-entry `y_lut_` (combining input range → full/output range + profile curve: Gamma / S-curve / highlight roll-off), fixed-point UV transform parameters (Q8/Q10 saturation, vibrance, warmth shift, skin-tone soft protection ellipse), and optional exact `BT.709 ↔ BT.601` YCbCr matrix conversion coefficients (fixed-point Q12).
   - **Range rules**:
     - `Limited → Full`: `Y_f = clamp(round((Y - 16) * 255 / 219), 0, 255)`, `C_f = clamp(round((C - 128) * 255 / 224 + 128), 0, 255)`.
     - `Full → Limited`: `Y_l = clamp(round(Y * 219 / 255 + 16), 16, 235)`, `C_l = clamp(round((C - 128) * 224 / 255 + 128), 16, 240)`.
     - If `input.range == Unknown` or `output.range == Unknown`: preserve raw passthrough (`range_applied() == false`).
     - If `input.matrix != Unknown && output.matrix != Unknown && input.matrix != output.matrix`: perform full Y/Cb/Cr matrix conversion (not Y-only!).
   - **4 Pocket-style profiles**:
     - `Standard`: identity curve & identity UV (color-accuracy baseline; fast `memcpy` bypass when input/output `ColorSpec` match and `sharpen_amount == 0`!).
     - `Flat`: lifted shadows, compressed highlights, mild desaturation (8-bit post-ISP grading headroom).
     - `CinemaWarm`: subtle S-curve + smooth highlight roll-off + slight warm shift & oversaturation roll-off.
     - `Portrait`: gentle midtone lift, highlight roll-off protecting facial highlights, UV skin-tone protection with balanced vibrance.
   - **Optional 3×3 coring micro-sharpening** on Y plane (only active when `sharpen_amount > 0`): ignores gradients below `coring_threshold` so flat sensor noise is not amplified.
   - **Two zero-extra-copy entry points**:
     - `grade_scanline_ycbcr(const uint8_t* src_y, const uint8_t* src_uv, int width, uint8_t* dst_ycbcr, int split_x = -1)` — packs NV12 `(Y, U, V)` straight into interleaved `YCbCr` bytes (`3 * width`) for `libjpeg`. When `split_x >= 0` (`0..width`), pixels `x < split_x` bypass profile grading (raw/input baseline) and pixels `x >= split_x` receive the active graded look on the **exact same frame** with zero extra buffer!
     - `grade_nv12_planes(const uint8_t* src_y, const uint8_t* src_uv, int width, int height, int src_stride, uint8_t* dst_y, uint8_t* dst_uv, int dst_stride)` — fuses grading directly into `VpuRecorder`'s existing encoder copy; fast row-wise `memcpy` bypass when `is_identity()`.
   - ARM64 NEON (`#if defined(__ARM_NEON) || defined(__aarch64__)`) fast path for UV fixed-point scaling/range conversion with strict row-tail bounds guard and exact scalar parity.
   - Zero heap allocations during `grade_scanline_ycbcr` / `grade_nv12_planes`.

---

## 2. Package 2 — ISP 3A Core Engine: Face-Priority AE + Anti-Flicker + Skin-Excluded AWB
**Files**: `src/quality/isp_3a.hpp`, `src/quality/isp_3a.cpp`

1. `Isp3AConfig`:
   - `float target_face_luma = 0.56f;`
   - `float target_global_luma = 0.46f;`
   - `float face_weight = 0.70f;`
   - `float highlight_clip_limit_pct = 3.0f;`
   - `int flicker_hz = 50;` (valid: `0`, `50`, `60`)
   - `float min_shutter_ms = 1.0f;`
   - `float max_shutter_ms = 20.0f;`
   - `float motion_shutter_cap_ms = 10.0f;`
   - `float motion_threshold_px_s = 80.0f;`
   - `float max_gain = 16.0f;`
   - `float ev_deadband = 0.08f;`
   - `float ev_damping = 0.25f;`
   - `float max_ev_step = 0.35f;`
   - `float max_wb_correction = 0.15f;`
   - `int subsample_step = 2;`
2. `Isp3AMetrics`:
   - `std::array<std::uint32_t, 256> histogram{};`
   - `float luma_p10 = 0.0f, luma_p50 = 0.0f, luma_p90 = 0.0f;`
   - `float highlight_clip_pct = 0.0f, shadow_clip_pct = 0.0f;`
   - `std::array<float, 225> grid_luma{};` (15×15 mean luma, normalized `[0, 1]`)
   - `bool has_face_roi = false; float face_luma = 0.0f;`
   - `float weighted_luma = 0.0f;`
   - `float wb_cb_err = 0.0f, wb_cr_err = 0.0f;`
   - `const char* wb_cast = "neutral";` (`"warm"`, `"neutral"`, or `"cool"`)
   - `std::uint32_t wb_neutral_samples = 0;`
   - `float ae_ev_bias = 0.0f, ae_shutter_ms = 10.0f, ae_gain = 1.0f;`
   - `float awb_r_gain = 1.0f, awb_b_gain = 1.0f;`
3. `Isp3AEngine`:
   - Stateful damped advisor with `reset()`, `set_config(Isp3AConfig)`, and `analyze(const std::uint8_t* nv12, int width, int height, int stride, std::optional<quality::Rect> face_roi, float motion_px_s, ColorSpec spec, bool face_priority = true)`.
   - Single subsampled pass over untouched NV12 (safe `stride >= width`, `width >= 2`, `height >= 2`, even-chroma bounds checks, clips `face_roi` safely to image bounds).
   - **AE Advisor**: `70%` face / `30%` global when `face_priority && has_face_roi` else `100%` global; highlight protection reduces target/EV when `highlight_clip_pct > highlight_clip_limit_pct`; deadband hysteresis (`|err| <= ev_deadband` holds EV steady -> zero pumping); damped step clamped by `[-max_ev_step, +max_ev_step]`; splits total exposure into `(ae_shutter_ms, ae_gain)` respecting `50 Hz` (`10 ms` multiples) / `60 Hz` (`8.333 ms` multiples) anti-flicker quantization when `shutter >= period`, and caps shutter at `motion_shutter_cap_ms` under high motion (`>= motion_threshold_px_s`).
   - **AWB Advisor**: excludes dark noise, highlight-clipped pixels, high-saturation pixels, AND the skin-tone UV ellipse (`Cb ∈ [85, 130], Cr ∈ [133, 173]`) so portraits never skew auto white balance; outputs bounded damped `(awb_r_gain, awb_b_gain)` within `[1 - max_wb_correction, 1 + max_wb_correction]`.
   - Zero heap allocations per `analyze()` call!

---

## 3. Package 3 — Objective IQ Evaluation Lab (CIE Lab ΔE2000 & Chart Evaluator)
**Files**: `src/quality/iq_evaluator.hpp`, `src/quality/iq_evaluator.cpp`, `scripts/field/iq_eval.py`

1. `src/quality/iq_evaluator.{hpp,cpp}`:
   - `struct Rgb8 { std::uint8_t r, g, b; };`
   - `struct Lab { double l, a, b; };`
   - Exact `srgb_to_lab(Rgb8)` (IEC 61966-2-1 sRGB linearization → D65 XYZ → CIE `L*a*b*`).
   - Exact **CIEDE2000** `delta_e_2000(Lab reference, Lab sample)` (matching Sharma, Wu, Dalal 2005 published test data to `< 1e-4`).
   - `evaluate_grayscale(const std::vector<double>& measured_luma)` → monotonicity check + fitted gamma / RMS error.
   - `evaluate_color_patches(const std::vector<Rgb8>& references, const std::vector<Rgb8>& samples, const std::vector<double>& patch_std = {})` → `mean_delta_e`, `max_delta_e`, `mean_delta_c`, `mean_snr_db`, `valid`.
2. `scripts/field/iq_eval.py` (Python 3 stdlib-only, zero UART, strict fail-closed):
   - Uses component-wise `os.lstat()` symlink rejection across parent directories & leaf files (matching `run_field_acceptance.py`!).
   - CLI: `--input JSON --out DIR [--reference JSON] [--max-mean-de 5.0] [--max-consistency-de 3.0]`.
   - Validates JSON strictly (no duplicate keys, no `NaN`/`Inf`, no bool-as-int, RGB in `[0..255]`).
   - Computes exact CIEDE2000 (`mean_delta_e`, `max_delta_e`), grayscale monotonicity, neutral chroma error `mean_delta_c`, and optional preview-vs-recording consistency `consistency_mean_de`.
   - Writes `<out>/IQ_REPORT.json` and `<out>/IQ_REPORT.md` (exit `0` pass, `1` invalid/fail).

---

## 4. Package 4 — Hardware ISP Fail-Closed Control Contract
**File**: `src/media/isp_controller.hpp`

- Clean header-only C++17 contract (zero unverified X5 SDK symbols!):
  - `enum class IspParam { AeBiasEv, ExposureUs, AnalogGain, AwbRgain, AwbBgain, Contrast, Saturation, Sharpness, Denoise2d, Denoise3d };`
  - `struct IspParamRange { double min_val = 0.0, max_val = 0.0; bool supported = false; };`
  - `struct IspCapabilities { bool read_stats = false, read_afm = false; std::map<IspParam, IspParamRange> params; };`
  - `struct IspApplyResult { bool ok = false, rolled_back = false, locked_out = false; double readback = 0.0; std::string reason; };`
  - Abstract `class IspHardwareBackend` (`discover()`, `read(param, out)`, `write(param, value)`).
  - `class IspController`:
    - Default **read-only** (`writes_enabled = false`) until explicitly unlocked via `enable_writes(true)` after `snapshot_baseline()`.
    - Rejects any param not in `allowlist_` or not `supported`.
    - Clamps to `[min_val, max_val]` and verifies readback within `tolerance`.
    - On write failure or readback mismatch: automatically restores baseline value and verifies rollback readback; if rollback fails, sets `locked_out_ = true` (rejecting all future writes fail-closed!).
    - `restore_all_baseline()` cleanly restores every modified parameter.

---

## 5. Package 5 — Bridge & VPU Media Integration
**Files**: `src/app/studio_bridge.cpp`, `src/record/vpu_recorder.hpp`, `src/record/vpu_recorder.cpp`

1. `src/app/studio_bridge.cpp`:
   - Add `quality::ColorPipeline color_pipeline_;` (default `Standard`, `output = {Bt601, Full}` for JPEG, `input = {Bt601, Unknown}` when `auto` so nothing is mis-stretched until explicitly set to `limited` or `full`!).
   - Add `quality::Isp3AEngine isp_3a_;` + `quality::Isp3AMetrics iq_metrics_;` + `bool face_priority_ae_ = true;`, `bool split_preview_ = false;`, `quality::ColorProfile color_profile_ = Standard;`, `quality::ColorRangeMode color_range_mode_ = Auto;`.
   - Wire `color_pipeline_.grade_scanline_ycbcr(...)` directly inside `PreviewWorker`'s JPEG row encoder (passing `split_x = split_preview_ ? width / 2 : -1`), keeping `live.nv12` raw and `frame_->nv12` 100% untouched for BPU / Pose / Re-ID / EIS / `SharpnessEvaluator` / `Isp3AEngine`!
     - Wait: keep `PreviewWorker` thread-safe by passing a small value-type `quality::ColorConfig` snapshot inside `PreviewJob` (so `PreviewWorker` rebuilds/updates its own private `ColorPipeline` instance only when the config changes — zero shared mutable state!).
   - Wire `isp_3a_.analyze(...)` on untouched `frame_->nv12` on preview publish cadence (`should_publish`), deriving `face_roi` from existing Pose keypoints (`upright_pose` mapped back to raw ISP coords!) when valid & locked, else `std::nullopt`.
   - Add bridge commands:
     - `set_color_profile` (`standard|flat|cinema_warm|portrait`)
     - `set_color_range` (`auto|limited|full`)
     - `set_split_preview` (`0|1`)
     - `set_ae_face_priority` (`0|1`)
   - Propagate `ColorConfig` to `recorder_.set_color_config(...)` whenever profile or range changes!
   - Emit `"iq":{...}` inside existing zero-alloc `telemetry_buf_` (`profile`, `range_mode`, `split_preview`, `face_priority_ae`, `luma_p10`, `luma_p50`, `luma_p90`, `highlight_clip_pct`, `shadow_clip_pct`, `face_luma`, `wb_cb_err`, `wb_cr_err`, `wb_cast`, `ae_ev_bias`, `ae_shutter_ms`, `ae_gain`).
2. `src/record/vpu_recorder.{hpp,cpp}`:
   - Add thread-safe `void set_color_config(quality::ColorConfig config);` (guarded by mutex, snapshotted inside `Encoder::write()`).
   - Inside `Encoder::write()`, replace the two `memcpy` plane copies with `color_pipeline_.grade_nv12_planes(...)` (which already uses fast row `memcpy` when `is_identity()` — zero overhead for default `Standard`!).
   - Keep `VpuRecorder` strictly backward compatible when `set_color_config` is never called.

---

## 6. Package 6 — Live Studio ISP / IQ Control & A/B Split-Screen UI
**Files**: `web/server.py`, `web/index.html`, `web/app.js`, `web/styles.css`

1. `web/server.py`:
   - Add endpoints (strict input validation, synced to `Bridge` on `start_live()` and reflected in Mock & X5 telemetry under `"iq"`):
     - `POST /api/isp/profile` (`{"profile": "standard"|"flat"|"cinema_warm"|"portrait"}`)
     - `POST /api/isp/range` (`{"range": "auto"|"limited"|"full"}`)
     - `POST /api/isp/split` (`{"enable": bool}`)
     - `POST /api/isp/face_ae` (`{"enable": bool}`)
   - Ensure mock telemetry includes a realistic `"iq"` dict (`profile`, `range_mode`, `split_preview`, `face_priority_ae`, `luma_p10`, `luma_p50`, `luma_p90`, `highlight_clip_pct`, `shadow_clip_pct`, `face_luma`, `wb_cb_err`, `wb_cr_err`, `wb_cast`, `ae_ev_bias`, `ae_shutter_ms`, `ae_gain`).
2. `web/index.html`, `web/app.js`, `web/styles.css`:
   - Add a sleek **ISP 色彩与画质** control group matching the existing Cinema Instrument dark aesthetic:
     - Profile selector (`Standard` / `Flat` / `Cinema Warm` / `Portrait`)
     - Range selector (`Auto` / `Limited → Full` / `Full`)
     - `A/B 分屏对比` toggle
     - `人脸优先 AE` toggle
     - Compact live IQ telemetry readout (`P50` / `高光截断%` / `WB 偏色` / `EV` / `快门` / `增益`)
   - When `split_preview` is enabled, draw a crisp vertical center divider line on `hudCanvas` labeled `RAW` | `<PROFILE>` (clearly aligned with `width / 2` in display coords!).
   - Zero inline scripts or styles (strict CSP compliance).

---

## 7. Package 7 — Benchmarks, CMake, Unit Tests & Roadmap Sync
**Files**: `CMakeLists.txt`, `src/app/p_bench.cpp`, `tests/quality/test_color_and_3a.cpp`, `tests/test_studio_server.py`, `tests/test_field_tools.py`, `docs/ROADMAP.md`

1. `CMakeLists.txt`:
   - Add `src/quality/color_pipeline.cpp`, `src/quality/isp_3a.cpp`, `src/quality/iq_evaluator.cpp` to `pocket_imaging`.
   - Register `test_color_and_3a` executable & CTest entry (`tests/quality/test_color_and_3a.cpp` linked with `pocket_imaging`).
   - Note: check `pocket_record` linkage in `CMakeLists.txt` — if `vpu_recorder.cpp` calls `ColorPipeline`, ensure `pocket_record_bench`, `pocket_app`, and `pocket_studio_bridge` link `pocket_imaging` (they likely already do or add it cleanly!).
2. `src/app/p_bench.cpp`:
   - Add `--isp-bench` (and include in `--all`) benchmarking:
     - `ColorPipeline::grade_scanline_ycbcr` (`640×360`, `CinemaWarm`, `Limited→Full`)
     - `ColorPipeline::grade_nv12_planes` (`1920×1080`, `Portrait`, `Limited→Full`)
     - `Isp3AEngine::analyze` (`640×360` with `face_roi`)
     - `delta_e_2000` (sanity check against Sharma 2005 pair)
   - Write `<out>/isp_bench.json` and include `"isp_bench"` in `<out>/summary.json`.
3. `tests/quality/test_color_and_3a.cpp`:
   - Limited↔Full round-trip exactness (`16→0`, `235→255`, `128→128`).
   - BT.601↔BT.709 matrix round-trip parity.
   - All 4 profiles + `Standard` identity bypass + `Unknown` range passthrough + `split_x` left-raw/right-graded verification.
   - 3×3 coring micro-sharpening preserves flat noisy patches below threshold.
   - `Isp3AEngine`: backlit face ROI boosts exposure while obeying `highlight_clip_limit_pct`, `50/60 Hz` anti-flicker quantization, motion-adaptive shutter cap, deadband hysteresis (zero pumping over 100 iterations), and AWB skin-tone exclusion.
   - `iq_evaluator`: verify **at least 5 Sharma et al. (2005) CIEDE2000 reference pairs** to `< 1e-4`, grayscale monotonicity/gamma fit, neutral ΔC, and SNR (dB).
   - `IspController`: read-only default, whitelist rejection, clamping, readback-mismatch auto-rollback, and rollback-failure `locked_out` fail-closed test!
4. Python tests:
   - `tests/test_studio_server.py`: `/api/isp/profile`, `/api/isp/range`, `/api/isp/split`, `/api/isp/face_ae`, invalid input `400`, `iq` telemetry fields, `start_live()` bridge sync.
   - `tests/test_field_tools.py`: `iq_eval.py` Sharma 2005 ΔE2000 accuracy, grayscale monotonicity, preview-vs-record consistency, malformed/NaN/bool-as-int rejection, parent & leaf symlink rejection via `os.lstat`.
5. `docs/ROADMAP.md`:
   - Add Stage G section (`G1` offline implemented pending X5 build/CTest, `G2` X5 hardware ISP/3A/VUI probe, `G3` ColorChecker/ΔE2000 visual & quantitative A/B).

---

## 8. Final Checklist Before Stopping
1. Run `python -B -m unittest discover -s tests -p "test_*.py" -v` and `node --check web/app.js` — verify **0 failures, 0 errors**.
2. Run `git status --short` — verify ZERO forbidden paths touched.
3. Return a concise summary of all 7 packages, exact modified/created files, test count, and any caveats for future X5 native build.
