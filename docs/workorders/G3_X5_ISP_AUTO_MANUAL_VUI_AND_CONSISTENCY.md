# G3: X5 Hardware ISP AUTO↔MANUAL Closed-Loop, VPU H.264 VUI Fix, AArch64 `vqtbl4q_u8` 1080p LUT, and Preview-vs-Record ΔE2000

- **Status**: DISPATCHED
- **Target Repo**: `E:\WorkFile\RK3588\EdgeVision-Pocket` (`main`, baseline `472622f`)
- **Tier**: `L3-high` (`execute`) → `L4-high` (`readonly` audit)
- **Strict Boundaries**:
  - Do NOT touch, edit, or stage `docs/site/**`, `docs/EdgeVision-Pocket-Phase0/**`, `scripts/pocket_workflow.py`, `tests/test_pocket_workflow.py`, `configs/hardware/hardware.yaml`, or sibling repos (`EdgeVision-RK/**`, `先飞云台/**`).
  - Zero unauthorized gimbal motion; never open `/dev/ttyS1` or emit non-zero gimbal commands.
  - Keep strict GCC `-O3 -Wall -Wextra -Werror` compliance with zero warning suppressions.

## Package 1: `X5IspBackend` Safe `AUTO → MANUAL → Restore` Lifecycle & Extended Read-Only Stats

Files:
- `src/media/isp_controller.hpp`
- `src/media/x5_isp_backend.hpp`
- `src/media/x5_isp_backend.cpp`
- `src/app/isp_probe.cpp`
- `tests/quality/test_isp_controller.cpp`

Requirements:
1. In `IspHardwareBackend` (`src/media/isp_controller.hpp`), add:
   ```cpp
   virtual bool restore_hardware_state() { return true; }
   ```
2. In `IspController::restore_all_baseline()`:
   - After restoring every modified parameter value, call `backend_.restore_hardware_state()`.
   - If it returns `false`, set `writes_enabled_ = false; locked_out_ = true; return false;`.
   - Wrap the call defensively (catching exceptions should also lock out and return `false`).
3. In `IspController::apply()` rollback path:
   - After `restore(param, baseline, result.readback)` succeeds, if `!modified()`, call `backend_.restore_hardware_state()`.
   - If `restore_hardware_state()` fails (or throws), set `writes_enabled_ = false; locked_out_ = true; result.rolled_back = false; result.locked_out = true; result.reason = "hardware mode restore failed";`.
4. In `X5IspBackend` (`src/media/x5_isp_backend.{hpp,cpp}`):
   - Add private state: `bool has_initial_cproc_ = false;`, `bool mode_overridden_ = false;`, `int initial_cproc_mode_ = -1;` (store exact enum type or `hbn_isp_mode_e` safely; header must NOT leak X5 SDK headers so store as `int` in `.hpp` and cast in `.cpp`).
   - In `discover()`: call `hbn_isp_get_cproc_attr(handle, &cproc)`. If `rc == 0` AND `(cproc.mode == HBN_ISP_MODE_AUTO || cproc.mode == HBN_ISP_MODE_MANUAL)` AND `in_cproc_range(cproc.manual_attr.contrast)` AND `in_cproc_range(cproc.manual_attr.saturation)`:
     - Mark both `Contrast` and `Saturation` `supported = true`.
     - Record `initial_cproc_mode_ = static_cast<int>(cproc.mode)`, `has_initial_cproc_ = true`, `mode_overridden_ = false`.
   - In `read(param, out)`: call `hbn_isp_get_cproc_attr`, validate `in_cproc_range(attr.manual_attr.*field)`, return `attr.manual_attr.*field`.
   - In `write(param, value)`: read-modify-write via `hbn_isp_get_cproc_attr`; validate `attr.mode == HBN_ISP_MODE_AUTO || attr.mode == HBN_ISP_MODE_MANUAL` and `in_cproc_range(attr.manual_attr.*field)`; set `attr.mode = HBN_ISP_MODE_MANUAL` and `attr.manual_attr.*field = static_cast<float32_t>(std::clamp(value, cproc_min, cproc_max))`; call `hbn_isp_set_cproc_attr`. If it succeeds and `has_initial_cproc_ && initial_cproc_mode_ != static_cast<int>(HBN_ISP_MODE_MANUAL)`, set `mode_overridden_ = true`.
   - Implement `restore_hardware_state() override`:
     - If `!has_initial_cproc_ || !mode_overridden_` return `true`.
     - Read current `cproc` via `hbn_isp_get_cproc_attr`.
     - Set `attr.mode = static_cast<hbn_isp_mode_e>(initial_cproc_mode_)`.
     - Call `hbn_isp_set_cproc_attr`.
     - Re-read via `hbn_isp_get_cproc_attr` into `verify` and verify `static_cast<int>(verify.mode) == initial_cproc_mode_`.
     - On success clear `mode_overridden_ = false` and return `true`; on failure return `false`.
   - Note: check the exact mode enum type name in `outputs/g2_isp_probe/isp_common.h` before casting. Do not guess field types.
   - Extend `X5IspLiveStats` with read-only fields:
     - `int cproc_mode = -1;` (`0=AUTO, 1=MANUAL`)
     - `bool ae_roi_ok = false;`
     - `bool ae_zone_ok = false;`
     - `bool nr2d_ok = false;`
     - `bool nr3d_ok = false;`
     - `bool wdr_ok = false;`
     Populate in `read_live_stats()` via read-only `hbn_isp_get_exposure_roi`, `hbn_isp_get_ae_zone_weight_attr`, `hbn_isp_get_2dnr_attr`, `hbn_isp_get_3dnr_attr`, `hbn_isp_get_wdr_attr` (verify exact struct names in `outputs/g2_isp_probe/x5_isp_structs.txt`).
5. In `src/app/isp_probe.cpp`:
   - Capture `initial_cproc_mode` (from `backend.read_live_stats().cproc_mode` right after `snapshot_baseline()`), `active_cproc_mode` (right after `controller.apply()`), and `restored_cproc_mode` (right after `controller.restore_all_baseline()`).
   - For `rollback_verified`, also require `initial_cproc_mode >= 0 && restored_cproc_mode == initial_cproc_mode`.
   - Emit `cproc_mode`, `initial_cproc_mode`, `active_cproc_mode`, `restored_cproc_mode`, `ae_roi_ok`, `ae_zone_ok`, `nr2d_ok`, `nr3d_ok`, `wdr_ok` in `isp_probe_report.json`.
6. In `tests/quality/test_isp_controller.cpp`:
   - Add unit tests verifying:
     1. `restore_hardware_state()` is invoked on `restore_all_baseline()` and succeeds.
     2. `restore_hardware_state()` is invoked on failed-apply rollback when no parameters remain modified.
     3. Failing `restore_hardware_state()` causes fail-closed `locked_out() == true` and returns `false` on both paths.

## Package 2: Fix VPU H.264 VUI Configuration

File: `src/record/vpu_recorder.cpp`

Context (verified on X5 `/usr/include/hb_media_error.h` and `/usr/include/hb_media_codec.h`):
- `-268435447` is `HB_MEDIA_ERR_INVALID_PARAMS`.
- All `mc_h264_vui_params_t` fields are documented `"Note: It's unchangable parameters"`; `sar_width`/`sar_height` valid in `(0, 65535]`, `vui_num_units_in_tick` default `1000`, `vui_time_scale` default `framerate * 1000`.

Requirements:
1. In `Encoder::open()`: call `configure_vui()` **after `hb_mm_mc_initialize(&context_)` and BEFORE `hb_mm_mc_configure(&context_)`**.
2. In `configure_vui()`:
   - Call `hb_mm_mc_get_vui_config(&context_, &vui)`.
   - If `get_rc != 0`, zero-initialize `vui`, log `VPU VUI get_vui_config rc=%d\n` to `stderr`, and set safe defaults: `aspect_ratio_idc = 1`, `sar_width = 1`, `sar_height = 1`, `vui_num_units_in_tick = 1000`, `vui_time_scale = static_cast<hb_u32>(record_fps * 1000)`, `vui_fixed_frame_rate_flag = 1`.
   - If `get_rc == 0`, sanitize zero values:
     - `if (h264.sar_width == 0) h264.sar_width = 1;`
     - `if (h264.sar_height == 0) h264.sar_height = 1;`
     - `if (h264.vui_num_units_in_tick == 0) h264.vui_num_units_in_tick = 1000;`
     - `if (h264.vui_time_scale == 0) h264.vui_time_scale = static_cast<hb_u32>(record_fps * 1000);`
   - Always set:
     - `h264.video_signal_type_present_flag = 1;`
     - `h264.video_format = 5;`
     - `h264.video_full_range_flag = 0;`
     - `h264.colour_description_present_flag = 1;`
     - `h264.colour_primaries = color_code;`
     - `h264.transfer_characteristics = color_code;`
     - `h264.matrix_coefficients = color_code;` (`6` for BT.601, `1` for BT.709)
   - Call `hb_mm_mc_set_vui_config(&context_, &vui)`.
   - Log explicitly to `stderr`: on success `VPU VUI configured color_code=%u full_range=0 get_rc=%d\n`; on failure `VPU VUI config skipped get_rc=%d set_rc=%d\n`. Do not abort recording on non-zero `set_rc`.

## Package 3: AArch64 NEON `vqtbl4q_u8` 256-Byte LUT Acceleration for `ColorPipeline`

Files:
- `src/quality/color_pipeline.cpp`
- `tests/quality/test_color_pipeline.cpp`

Requirements:
1. Under `#if defined(__aarch64__)`, implement a bit-exact 16-byte-at-a-time 256-entry LUT helper:
   - Load 4 `uint8x16x4_t` tables from a 256-byte LUT (`t0 = vld1q_u8_x4(lut)`, `t1 = vld1q_u8_x4(lut + 64)`, `t2 = vld1q_u8_x4(lut + 128)`, `t3 = vld1q_u8_x4(lut + 192)`).
   - For each 16-byte vector `idx = vld1q_u8(src + x)`:
     - `v0 = vqtbl4q_u8(t0, idx)`
     - `v1 = vqtbl4q_u8(t1, vsubq_u8(idx, vdupq_n_u8(64)))`
     - `v2 = vqtbl4q_u8(t2, vsubq_u8(idx, vdupq_n_u8(128)))`
     - `v3 = vqtbl4q_u8(t3, vsubq_u8(idx, vdupq_n_u8(192)))`
     - `out = vorrq_u8(vorrq_u8(v0, v1), vorrq_u8(v2, v3))`
     - (`vqtbl4q_u8` outputs `0` for out-of-range unsigned indices `>= 64`, so OR-combining is 100% bit-exact for every byte `0..255`!)
2. Hoist the 4 table loads outside the row loop in `ColorPipeline::grade_nv12_planes` (`!sharpen_q8_ && !matrix_applied_` Y-plane loop), processing 16 pixels per iteration with a scalar tail for remaining bytes.
3. Also add `__builtin_prefetch` on the next UV lookup ahead in the `uv_lut_` fallback loop where safe and zero-warning under `-Wall -Wextra -Werror`. Keep `pure_range_scale_` NEON path intact (already 16-byte vectorized).
4. In `tests/quality/test_color_pipeline.cpp`, add tests covering all 256 Y byte values (`0..255`) across `Standard`, `Flat`, `CinemaWarm`, `Portrait` and both `Limited` and `Full` ranges on width `>= 33` (both vector body and scalar tail), comparing bit-exact against scalar reference!

## Package 4: Preview JPEG vs VPU H.264 Color Consistency Evaluator

Files:
- `scripts/field/measure_preview_record_iq.py`
- `tests/python/test_measure_preview_record_iq.py`

Requirements:
1. Pure Python stdlib + `ffmpeg`/`ffprobe` CLI (no Pillow/OpenCV/numpy).
2. Modes:
   - Offline: `--preview-jpg PATH --recording-h264 PATH --out DIR [--grid 4x6] [--max-consistency-de 5.0]`
   - Live Studio capture: `--studio-url http://127.0.0.1:8080 --duration-s 1.2 --out DIR [--profile standard] [--grid 4x6] [--max-consistency-de 5.0]`
     - Strictly read/record endpoints only: optional `POST /api/isp/profile`, `GET /frame.jpg`, `POST /api/record/start`, sleep `duration-s`, `POST /api/record/stop`, resolve latest `.h264` path from response or `GET /api/recordings` (plus optional `--recordings-dir` fallback). NEVER call any gimbal motion/arm/follow/estop endpoint.
3. Validate `http://`/`https://` loopback/explicit URL, reject `..` path traversal, validate `--grid` format `RxC` (positive ints, reasonable bounds e.g. `1..16`), and ensure safe subprocess invocation with argument arrays (no `shell=True`).
4. Run:
   - `ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height,pix_fmt,color_range,color_space,color_transfer,color_primaries -of json <h264>`
   - `ffmpeg -v error -i <input> -vf scale=640:360:flags=area -frames:v 1 -f rawvideo -pix_fmt rgb24 -` for both preview JPEG and recording H.264 into in-memory bytes (verify exact length `640 * 360 * 3`).
5. Sample `rows × cols` interior patches (10% outer border inset, inner 50% of each cell), compute rounded integer mean `[R, G, B]` per patch for preview and recording, build a normalized sorted grayscale luma ramp from preview patches (or luminance `0.2126*R + 0.7152*G + 0.0722*B` normalized `/255.0`), call `scripts/field/iq_eval.py`'s `score()` (using preview as reference vs recording as sample when measuring consistency, passing `preview` and `recording` arrays), and write atomically:
   - `IQ_REPORT.json` & `IQ_REPORT.md` (via `iq_eval.write_reports`)
   - `PREVIEW_RECORD_IQ.json` & `PREVIEW_RECORD_IQ.md` (with `ffprobe` VUI stream metadata, `consistency_mean_de`, `max_delta_e`, `mean_delta_c`, `profile`, `preview_jpg`, `recording_h264`, and per-patch RGB + ΔE2000 deltas).
6. Add `tests/python/test_measure_preview_record_iq.py` testing:
   - Grid patch extraction geometry & exact mean RGB on synthetic `640×360×3` buffers.
   - ΔE2000 consistency scoring (identical buffers → `0.0`, shifted buffers → positive).
   - `ffprobe` JSON metadata parsing (including missing/unknown VUI fields).
   - Atomic report writing & path validation (reject `..` traversal, bad `--grid`).
   - Run completely offline without needing hardware or ffmpeg if ffmpeg tests are mocked.

## Verification
After implementing all 4 packages:
1. Run `python -m unittest discover -s tests/python -v` (must pass 100%).
2. Summarize exact files modified and any remaining edge cases (especially noting X5-only SDK compilation for `x5_isp_backend.cpp` and `vpu_recorder.cpp`).
