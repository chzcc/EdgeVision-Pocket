# Workorder G2 — Fast `ColorPipeline` (20×–30× Cortex-A55 Speedup), Real X5 `X5IspBackend` + `pocket_isp_probe`, VPU H.264 VUI Color Metadata & Live Studio Hardware ISP Controls

## 0. Hard Constraints & Boundaries (READ FIRST)
1. **Repository root**: `E:\WorkFile\RK3588\EdgeVision-Pocket`.
2. **NO SSH / NO hardware execution by Codex**: Antigravity will run the X5 native build, CTest, `--isp-bench`, `pocket_isp_probe`, and `ffprobe` VUI checks right after your edits and `L4-high` audit. Do **NOT** search Windows drives for compilers/Docker/WSL/SSH.
3. **USE ONLY VERIFIED X5 SDK DEFINITIONS**: Read `outputs/g2_isp_probe/x5_isp_structs.txt` (captured directly from RDK X5 `/usr/include/hbn_isp_api.h`, `isp_cproc.h`, `isp_ee.h`, `isp_awb.h`, `isp_hist.h`, `hb_media_codec.h`). NEVER invent struct field names or enum values!
4. **NEVER touch, edit, delete, or stage**:
   - `docs/site/**`
   - `docs/EdgeVision-Pocket-Phase0/**`
   - `scripts/pocket_workflow.py`
   - `tests/test_pocket_workflow.py`
   - `configs/hardware/hardware.yaml` (`motion_authorized: false` MUST stay untouched)
   - `docs/tasks/P0..P8`
   - `../EdgeVision-RK/**` or `../先飞云台/**`
5. **Strict GCC 11.2.0 `-std=c++17 -O3 -Wall -Wextra -Werror` & Safety Invariants**:
   - Zero unused params/vars, zero sign-compare warnings, zero missing switch cases, explicit headers included.
   - Never alter gimbal `90 90 90` / `90 90 00` protocol or motion safety gates.
   - Never alter A1 camera lifecycle (`flow_pause -> stop -> unbind_isp_vse -> unbind_vin_isp -> detach -> close`).
   - Hardware ISP MUST default to **read-only** (`writes_enabled = false`) and always restore baseline cleanly on shutdown before `camera.close()`.
   - Keep `web/` strictly CSP-compliant (zero inline scripts or styles).
   - Locally run ONLY: `python -B -m unittest discover -s tests -p "test_*.py" -v` and `node --check web/app.js`.

---

## 1. Package 1 (P0 Perf) — `ColorPipeline` 20×–30× Cortex-A55 Speedup
**Files**: `src/quality/color_pipeline.hpp`, `src/quality/color_pipeline.cpp`

### Real X5 Baseline (Measured in `outputs/f5_f6_g1_x5_verify/summary.json`)
- `grade_scanline_ycbcr_640x360`: **`10.02 ms`** (`p95 = 10.05 ms`)
- `grade_nv12_planes_1920x1080`: **`58.01 ms`** (`p95 = 58.07 ms`) — exceeds the `33.3 ms` 30 FPS VPU budget because `grade_chroma()` performs multiple integer divisions per pixel pair!

### Exact Optimization (100% Bit-Exact Parity!)
1. Precompute in `ColorPipeline` constructor:
   - `bool pure_range_scale_{false};` (`range_applied_ && !matrix_applied_ && saturation_q8_ == 256 && vibrance_q8_ == 0 && warmth_cb_ == 0 && warmth_cr_ == 0`).
   - When `!identity_ && !pure_range_scale_`: populate `std::vector<std::uint16_t> uv_lut_(256 * 256)` storing `static_cast<std::uint16_t>(out.cb | (out.cr << 8))` for every `(cb, cr) ∈ [0..255] × [0..255]` using the exact existing `grade_chroma({cb, cr})` helper!
   - When `matrix_applied_`: populate `std::vector<std::int8_t> matrix_luma_lut_(256 * 256)` storing `static_cast<std::int8_t>(std::clamp(matrix_luma({cb, cr}), -128, 127))` for every `(cb, cr)` pair! (Verify `matrix_luma` range fits `int8_t` cleanly for BT.601↔BT.709; if any extreme value could exceed `[-128, 127]`, use `int16_t` or `std::clamp` — check exact max magnitude!)
   - Zero heap allocations during `grade_scanline_ycbcr()` or `grade_nv12_planes()`.
2. Optimize `grade_chroma_row()`:
   - Keep existing ARM64 NEON fast path for `pure_range_scale_`.
   - For `!pure_range_scale_` (stylized/matrix profiles), replace per-pixel `grade_chroma()` call with direct `uv_lut_[(static_cast<std::size_t>(src[x]) << 8) | src[x + 1]]` lookup (or `(cb) | (cr << 8)` — match indexing consistently!), unrolled 4 pairs (8 bytes) per iteration + tail.
3. Optimize `grade_nv12_planes()`:
   - Hoist the `!sharpen_q8_ && !matrix_applied_` branch **outside** the row loop!
   - In the common fast path (`!identity_ && !sharpen_q8_ && !matrix_applied_`), unroll `out[x] = y_lut_[y[x]]` 8× per iteration + scalar tail (no per-pixel UV pointer math, no per-pixel branch!).
4. Optimize `grade_scanline_ycbcr()`:
   - Keep existing NEON fast path for `identity_` and raw prefix `< split_x`.
   - For non-identity pixel pairs (`!matrix_applied_` and `split_x <= 0` or `x >= split_x`), unroll 2 pairs (4 pixels = 12 bytes) per iteration using direct `y_lut_` and `uv_lut_` (or `pure_range_scale_` LUT/table — even faster, just populate `uv_lut_` for `pure_range_scale_` too or use a 256-entry 1D `chroma_lut_` for pure range scale!). Wait: a 256-entry 1D `chroma_lut_` for `pure_range_scale_` makes `grade_scanline_ycbcr` pure table lookup with zero branches too!
   - Ensure `split_x` boundary and odd `width` stay 100% exact and bounds-safe (pass all existing `tests/quality/test_color_and_3a.cpp` assertions including widths `15/16/17/31/32/33`!).

---

## 2. Package 2 — Real X5 `X5IspBackend` & `pocket_isp_probe` Binary
**Files**: `src/media/x5_camera.hpp`, `src/media/x5_camera.cpp`, `src/media/x5_isp_backend.hpp`, `src/media/x5_isp_backend.cpp`, `src/app/isp_probe.cpp`, `CMakeLists.txt`

1. Read `outputs/g2_isp_probe/x5_isp_structs.txt` FIRST to obtain exact X5 types, field names, value ranges, and modes for:
   - `hbn_isp_get_cproc_attr` / `hbn_isp_set_cproc_attr` (`hbn_isp_cproc_attr_t`)
   - `hbn_isp_get_ee_attr` / `hbn_isp_set_ee_attr` (`hbn_isp_ee_attr_t`)
   - `hbn_isp_get_exposure_attr` / `hbn_isp_set_exposure_attr` (`hbn_isp_exposure_attr_t`)
   - `hbn_isp_get_awb_attr` / `hbn_isp_set_awb_attr` (`hbn_isp_awb_attr_t`)
   - `hbn_isp_get_hist_sta` (`hbn_isp_hist_sta_t`)
   - Note: `hbn_vnode_handle_t` is passed into every `hbn_isp_*` function. Check its exact integer type in headers (likely `int64_t` or `uint64_t`).
2. `src/media/x5_camera.{hpp,cpp}`:
   - Add `std::int64_t isp_vnode_handle() const;` (matching `hbn_vnode_handle_t`, returning `0` if closed/not open, and a clean comment explaining that only the owning thread uses it while `X5Camera` is alive — ZERO change to A1 open/close sequence!).
   - Keep `X5Camera`'s header free of X5 SDK includes so host builds stay clean!
3. `src/media/x5_isp_backend.{hpp,cpp}`:
   - Implement `class X5IspBackend final : public IspHardwareBackend`:
     - Constructor: `explicit X5IspBackend(std::int64_t isp_handle);`.
     - `discover()`: probes live `get` calls on `cproc`, `ee`, `exposure`, `awb`, and `hist_sta`. Only sets `supported = true` for parameters whose live `get` returns `0` AND whose exact field range is verified in `x5_isp_structs.txt`!
     - `read(IspParam param, double& out)`: reads exact live struct value for `Contrast`, `Saturation` (via `cproc_attr`), and `Sharpness` (via `ee_attr` only if there is a clean single scalar gain field in `x5_isp_structs.txt`; otherwise `return false` and leave `supported = false`).
     - `write(IspParam param, double value)`: performs **read-modify-write** (`get` current struct -> validate mode/clamp to safe hardware range -> update only the target field -> `set`) so unrelated ISP fields are NEVER clobbered!
     - `struct X5IspLiveStats { bool hist_ok = false, exposure_ok = false, awb_ok = false, cproc_ok = false; double cproc_contrast = 0, cproc_saturation = 0; std::uint32_t hist_bins_sum = 0; };`
     - `X5IspLiveStats read_live_stats();` (pure read-only snapshot).
4. `src/app/isp_probe.cpp` + `CMakeLists.txt`:
   - Register `pocket_isp_probe` under `if(POCKET_ENABLE_X5_SDK)` linking `pocket_imaging`, `pocket_x5_sensors`, `${x5_cam}`, `${x5_vpf}`, `${x5_hbmem}`.
   - CLI: `pocket_isp_probe --out DIR [--test-write-rollback]`.
   - Opens `X5Camera` with lifecycle CSV in `<out>/lifecycle.csv`, creates `X5IspBackend(camera.isp_vnode_handle())`, calls `discover()` & `read_live_stats()`, wraps in `IspController` (default read-only, allowlist `{Contrast, Saturation, Sharpness}`), calls `snapshot_baseline()`, acquires 3 detection frames to confirm streaming health.
   - If `--test-write-rollback` is set AND `Contrast` is supported: calls `enable_writes(true)`, computes a tiny reversible delta (`baseline + step` clamped safely inside range, stepping opposite direction if at max!), calls `controller.apply(IspParam::Contrast, target, tolerance)`, records `apply_ok`, `readback`, then calls `controller.restore_all_baseline()`, re-reads `Contrast` to verify baseline restored (`rollback_verified`), writes `<out>/isp_probe_report.json` cleanly, closes `X5Camera` cleanly!

---

## 3. Package 3 — VPU H.264 VUI Color Metadata
**File**: `src/record/vpu_recorder.cpp`

1. Check exact `mc_h264_vui_params_t`, `mc_video_vui_params_t`, and `hb_mm_mc_get_vui_config` / `hb_mm_mc_set_vui_config` declarations & comments in `outputs/g2_isp_probe/x5_isp_structs.txt`!
2. In `Encoder::open()` (at the exact valid lifecycle point documented in `hb_media_codec.h` — after `hb_mm_mc_initialize`, before `hb_mm_mc_start`, checking `hb_mm_mc_get_vui_config` first!):
   - Configure H.264 VUI color metadata for **Limited-Range BT.601** (or BT.709 if `color_config_.output.matrix == ColorMatrix::Bt709`):
     - `video_signal_type_present_flag = 1`
     - `video_format = 5` (unspecified) if field exists
     - `video_full_range_flag = 0` (Limited range — matches X5 ISP default measured in C1/A1!)
     - `colour_description_present_flag = 1`
     - `colour_primaries = 6` (SMPTE 170M / BT.601) or `1` (BT.709)
     - `transfer_characteristics = 6` or `1`
     - `matrix_coefficients = 6` or `1`
     (Use ONLY exact field names present in `outputs/g2_isp_probe/x5_isp_structs.txt`!)
   - If `hb_mm_mc_get_vui_config` / `hb_mm_mc_set_vui_config` returns non-zero on X5, log a concise warning to `stderr` (`VPU VUI config skipped rc=...`) and continue opening normally so C3 recording never breaks!

---

## 4. Package 4 — Wire Hardware ISP into `studio_bridge.cpp`, Live Studio UI & Tests
**Files**: `src/app/studio_bridge.cpp`, `CMakeLists.txt`, `web/server.py`, `web/index.html`, `web/app.js`, `web/styles.css`, `tests/test_studio_server.py`, `docs/ROADMAP.md`, `web/milestones_data.py`

1. `src/app/studio_bridge.cpp` + `CMakeLists.txt`:
   - Add `src/media/x5_isp_backend.cpp` to `pocket_studio_bridge` sources in `CMakeLists.txt`.
   - Instantiate `media::X5IspBackend` + `media::IspController` (default **READ-ONLY**, allowlist `{Contrast, Saturation, Sharpness}`) using `camera.isp_vnode_handle()`, call `snapshot_baseline()` safely (non-fatal if unavailable; sets `hw_isp_ready_ = false`).
   - Add bridge commands:
     - `set_hw_isp_enable` (`enable`: `0|1`)
     - `set_hw_isp_param` (`param`: `"contrast"|"saturation"|"sharpness"`, `value`: finite float)
     - `reset_hw_isp` (calls `restore_all_baseline()`)
     - **CRITICAL**: Update `parse()` to allow `"param"` as a quoted alphanumeric/underscore string (lesson from G1 `B1`!) and parse finite `value` safely!
   - Always call `hw_isp_.restore_all_baseline()` cleanly during shutdown **before** `camera.close()`.
   - Add `"hw_ready"`, `"hw_writes_enabled"`, `"hw_locked_out"` inside `"iq"` in `telemetry_buf_`.
2. `web/server.py`, `web/index.html`, `web/app.js`, `web/styles.css`:
   - Add endpoints (strict origin/JSON/finite-number/allowlist validation; synced cleanly in Mock & X5):
     - `POST /api/isp/hw/enable` (`{"enable": bool}`)
     - `POST /api/isp/hw/param` (`{"param": "contrast"|"saturation"|"sharpness", "value": float}`)
     - `POST /api/isp/hw/reset` (`{}`)
   - Add compact **硬件 ISP（默认只读）** status/toggle/reset control row inside the ISP panel in Live Studio (strictly CSP compliant, zero inline scripts/styles).
3. Tests & Docs:
   - `tests/test_studio_server.py`: test `/api/isp/hw/{enable,param,reset}`, invalid param/non-finite rejection (`400`), `hw_*` telemetry fields, AND assert `studio_bridge.cpp` `parse()` unquotes `"param"`.
   - `docs/ROADMAP.md` & `web/milestones_data.py`: record verified F5/F6/G1 X5 CTest `30/30`, exact G1 Cortex-A55 baseline timings (`10.02 ms` / `58.01 ms`), and mark G2 in progress pending X5 run.

---

## 5. Final Checklist Before Stopping
1. Run `python -B -m unittest discover -s tests -p "test_*.py" -v` and `node --check web/app.js` — verify **0 failures, 0 errors**.
2. Run `git status --short` — verify ZERO forbidden paths touched.
3. Return concise summary listing every file changed, exact X5 SDK fields used from `outputs/g2_isp_probe/x5_isp_structs.txt`, and local test count.
