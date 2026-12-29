# Stage G1 Review — Embedded Imaging & ISP Stack (Color Science, 3A, CIEDE2000 IQ Lab & Studio A/B UI)

## 1. Status
- **Offline Implementation & Local Verification**: **PASS** (`154` Python tests OK, `skipped=11` for optional NumPy; `node --check web/app.js` exit `0`; zero whitespace errors).
- **On-Board Verification (RDK X5 + C-20T)**: **PENDING** — both RDK X5 (`192.168.1.130`) and the C-20T gimbal are powered OFF. No SSH/UART/hardware commands were run.

## 2. Embedded Imaging / ISP Tech-Stack Deliverables (Packages 1–7)
1. **Color Science & Zero-Alloc NV12 Pipeline** (`src/quality/color_spec.hpp`, `src/quality/color_pipeline.{hpp,cpp}`):
   - Fixed-point `Limited ↔ Full` range mapping (`16→0`, `235→255`, `128→128`) and full `BT.601 ↔ BT.709` Y/Cb/Cr matrix conversion; `Unknown` range safely passes through (`range_applied = false`).
   - 4 Pocket-style profiles (`Standard`, `Flat` [8-bit post-ISP grading headroom], `CinemaWarm`, `Portrait`) via 256-entry Y LUT + fixed-point UV saturation/vibrance/warmth/skin-protection ellipse + optional 3×3 coring micro-sharpening.
   - Zero-extra-copy entry points: `grade_scanline_ycbcr(..., split_x)` (JPEG packing + same-frame A/B split) and `grade_nv12_planes(...)` (VPU copy fusion with identity `memcpy` bypass) with bounds-guarded ARM64 NEON UV fast path.
2. **ISP 3A Engine** (`src/quality/isp_3a.{hpp,cpp}`):
   - Single subsampled pass on untouched NV12: 256-bin Y histogram, `P10/P50/P90`, `15×15` grid, highlight/shadow clipping %, face ROI luma.
   - **Face-Priority AE Advisor**: `70%` face / `30%` global weighting, highlight clipping protection, `50/60 Hz` anti-flicker quantization, motion-adaptive shutter cap, deadband hysteresis (zero pumping).
   - **Skin-Excluded AWB Advisor**: excludes dark/clipped/high-sat pixels and skin-tone UV ellipse (`Cb ∈ [85, 130], Cr ∈ [133, 173]`), outputs damped bounded `r_gain` / `b_gain`.
3. **Objective IQ Evaluation Lab** (`src/quality/iq_evaluator.{hpp,cpp}`, `scripts/field/iq_eval.py`):
   - Exact IEC 61966-2-1 sRGB → Linear → XYZ(D65) → CIE `L*a*b*` → **CIEDE2000 (`ΔE2000`)** (verified against 8 Sharma et al. 2005 reference pairs, max error `0.00004032 < 1e-4`), grayscale monotonicity/gamma fit, neutral `ΔC`, SNR (dB), and preview-vs-record consistency.
   - Fail-closed stdlib-only CLI with component-wise `os.lstat()` symlink rejection across parent directories & leaf files.
4. **Hardware ISP Fail-Closed Control Contract** (`src/media/isp_controller.hpp`):
   - Backend-abstract C++17 interface (zero unverified X5 SDK symbols): default read-only, capability discovery, baseline snapshot, whitelist + clamping, readback verify, automatic rollback, and `locked_out` latch if rollback fails.
5. **Bridge & VPU Integration** (`src/app/studio_bridge.cpp`, `src/record/vpu_recorder.{hpp,cpp}`):
   - `frame_->nv12` and `live.nv12` remain 100% untouched for BPU / Pose / Re-ID / EIS / `SharpnessEvaluator` / `Isp3AEngine`.
   - `PreviewWorker` grades JPEG scanlines via per-job `ColorConfig` snapshot; `VpuRecorder::set_color_config()` fuses grading into existing encoder copy (mutex-guarded snapshot, fast `memcpy` when `Standard` identity).
   - Bridge emits `"iq":{...}` telemetry inside `telemetry_buf_`.
6. **Live Studio ISP Control & A/B Split-Screen UI** (`web/server.py`, `web/index.html`, `web/app.js`, `web/styles.css`):
   - Added `/api/isp/{profile,range,split,face_ae}` with strict validation and `start_live()` bridge sync, compact IQ telemetry readout, and `RAW | <PROFILE>` center divider on `hudCanvas` (100% CSP compliant).
7. **Benchmarks, CMake, Tests & Roadmap** (`CMakeLists.txt`, `src/app/p_bench.cpp`, `tests/quality/test_color_and_3a.cpp`, `tests/test_studio_server.py`, `tests/test_field_tools.py`, `docs/ROADMAP.md`):
   - Added `--isp-bench` to `pocket_p_bench` (640×360 JPEG scanline, 1080p NV12, `Isp3AEngine`, `ΔE2000` check).
   - Registered `test_color_and_3a` in CTest; added Stage G1/G2/G3 rows to `docs/ROADMAP.md`.

## 3. `L4-high` Audit Closure (`outputs/codex_g1_audit/last_message.md`)
- **`B1`** (`studio_bridge.cpp` JSON `parse()` rejected quoted `profile`/`range`): **FIXED** — added `key == "profile" || key == "range"` + regression assertion in `test_studio_server.py`.
- **`M2`** (`isp_controller.hpp` diagnostic string allocation before rollback): **FIXED** — rollback and `locked_out_` update now run *before* assigning `result.reason`.
- **`M3`** (`isp_3a.cpp` 50 Hz min-shutter quantization mismatch): **FIXED** — `min_shutter = quantize(config_.min_shutter_ms)` computed before clamping `ev_bias_`, exposure, and gain.
- **MINORs closed**: clamped Limited-range matrix luma output to `[16, 235]` (`color_pipeline.cpp`), added explicit `<cstddef>`, `<system_error>`, `<utility>` (`studio_bridge.cpp`), and added odd-width/NEON-boundary split tests (`15/16/17/31/32/33`) in `test_color_and_3a.cpp`.
- **Verified Independent Checks**: 0/256 mismatch across Y, scalar UV, and modeled NEON UV; 8/8 Sharma 2005 CIEDE2000 pairs max error `0.00004032 < 1e-4`.
- **Tracked follow-up for G2**: associate displayed `split_preview` label with published JPEG timestamp (`jpeg_pts_ns`) when confirming live split UI, and confirm bounded `telemetry_buf_` worst-case size under max track count.

## 4. Next Steps Once RDK X5 Powers On (Stage G2 / G3)
1. Native GCC 11.2.0 `-std=c++17 -O3 -Wall -Wextra -Werror` build & full CTest (including `test_color_and_3a`).
2. `./build/pocket_p_bench --out /tmp/g1_isp --isp-bench --perf-modules`.
3. Probe X5 `hbn_isp_api.h` (`ae`/`awb`/`ccm`/`gc`/`ee`/`cproc`/`2dnr`/`3dnr`/`hist_sta`) and VPU H.264 VUI color tags; implement concrete `IspHardwareBackend`.
4. Grayscale card & ColorChecker verification (`iq_eval.py`) confirming actual ISP range/matrix, JPEG vs VPU consistency (`ΔE2000 <= 3.0`), and A1/C1/C3 regressions.
