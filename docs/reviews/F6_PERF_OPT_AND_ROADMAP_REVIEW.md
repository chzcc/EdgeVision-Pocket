# F6 Review — Cross-Module NEON/Zero-Alloc Optimization, `--perf-modules` & Track B Scorecard

## 1. Status
- **Offline Implementation & Verification**: **PASS** (`147` Python tests OK, `skipped=11` for optional NumPy; zero whitespace errors).
- **On-Board Verification (RDK X5 + C-20T)**: **PENDING** — both RDK X5 (`192.168.1.130`) and the C-20T gimbal are powered OFF. No SSH/UART/hardware commands were run.

## 2. Optimizations & Roadmap Progress (Packages 1–7)
1. **Pose Postprocess NEON & Zero-Alloc `detect_into`** (`src/inference/yolo_pose_postprocess.cpp`, `src/inference/bpu_yolo_pose.{hpp,cpp}`, `src/app/studio_bridge.cpp`):
   - 4-wide NEON IEEE-754 exponent mask check + threshold scan over all 8,400 class logits with exact scalar tail and non-finite fail-closed semantics.
   - `BpuYoloPoseDetector::detect_into()` reuses caller-allocated `pose_detections_` vector capacity; clears `out` on entry before early checks/exceptions (`M1` fixed).
2. **EIS NEON 5×5 SAD, 4× Unrolled Resize & Zero-Copy `prev_eis_frame_`** (`src/eis/eis_stabilizer.cpp`, `src/app/studio_bridge.cpp`):
   - `match_patch()` NEON `vabd_u8` + 5-byte mask + `vaddlv_u8` guarded by `x - 2 <= width - 8` (proven zero out-of-bounds read by `L4-high`, scalar fallback on rightmost 3 columns).
   - `resize_plane()` 4× unrolled Y/UV inner loops with bit-exact parity.
   - `Studio` replaced `230,400 B` `prev_y_` copy (`6.9 MB/s @ 30 Hz`) with `FramePtr prev_eis_frame_` (+1 `FramePool` slot, released immediately on `reset_eis()` / stale / stop).
3. **`ByteTracker` Precomputed Cost Matrix & Early-Exit** (`src/tracking/byte_tracker.cpp`):
   - Empty-dimension short-circuit in `assign()` + reusable `track_boxes` / `det_boxes` / `cost_matrix` workspace with overflow guard, eliminating redundant `Kalman::bounds()` and `iou()` calls in the Hungarian inner loop.
4. **`AppearanceReId` Exact Shift Binning** (`src/tracking/appearance_reid.cpp`):
   - Bit-exact `>> 4` (Y) and `(* 24u) >> 8` (U/V) histogram binning.
   - Preserved original exact floating-point normalization rounding and scalar `bhattacharyya_similarity()` accumulation with explicit non-negative/NaN sanitization (`B2` fixed — `0.0 ULP` parity).
5. **`Studio` Zero-Alloc Telemetry Formatting** (`src/app/studio_bridge.cpp`):
   - Persistent pre-reserved `telemetry_buf_` replacing per-frame `std::ostringstream` construction; restored explicit `#include <iomanip>` (`N1` fixed).
6. **Unified `--perf-modules` Benchmark & C++ Regressions** (`src/app/p_bench.cpp`, `CMakeLists.txt`, `tests/extensions/test_p8_extensions.cpp`, `tests/identity/test_tracker_identity.cpp`, `tests/inference/test_yolo_pose_postprocess.cpp`, `tests/tracking/test_appearance_reid.cpp`):
   - Deterministic `640×360` benchmarks across Pose postprocess, EIS, ByteTracker, Re-ID, and Sharpness outputting `perf_modules.json` and `summary.json`.
7. **Track B Field Acceptance Harness & Roadmap/Dashboard Sync** (`scripts/field/run_field_acceptance.py`, `docs/ROADMAP.md`, `web/milestones_data.py`, `tests/test_field_tools.py`, `tests/test_studio_server.py`):
   - Fail-closed scorecard with `--dry-run` ordered checklist (`B2/P7-A` → `B3/P3` → `B4/P4` → `B5/P5` → `B6/P6`), strict symlink rejection across parent directories & leaf files (`B1` fixed), and accurate Stage F status sync (`F5`/`F6` explicitly marked pending X5 power-on).

## 3. `L4-high` Audit Closure (`outputs/codex_f6_audit/last_message.md`)
- **`B1`** (`run_field_acceptance.py` symlink bypass): **FIXED** — `os.lstat()` component-by-component walk requiring directories and regular leaf file before `open()`; covered by `test_field_acceptance_rejects_symlinks_before_reading`.
- **`B2`** (`appearance_reid.cpp` float rounding drift `1.19e-6`): **FIXED** — exact original division/multiply normalization and scalar `bhattacharyya_similarity()` with NaN/negative guard; boundary distribution added to `test_appearance_reid.cpp`.
- **`M1`** (`bpu_yolo_pose.cpp` stale `out` on early throw): **FIXED** — `out.clear()` moved to top of `detect_into()`.
- **`N1`** (`studio_bridge.cpp` missing `<iomanip>`): **FIXED** — `#include <iomanip>` restored.
- **Verified Static Passes**: EIS NEON bounds proof (max offset `<= (height-1)*stride + width-1`), Pose NEON exponent mask & scalar tail, ByteTracker cost matrix parity, Telemetry JSON schema, `p_bench` & `CMakeLists.txt` static linkage, all 27 `ACCEPTANCE` IDs preserved.

## 4. Pending On-Board Verification (Once RDK X5 Powers On)
1. Native GCC 11.2.0 `-std=c++17 -O3 -Wall -Wextra -Werror` build & full CTest.
2. `./build/pocket_p_bench --out /tmp/f6_perf --perf-modules` (measure real Cortex-A55 `p50_us` / `p95_us` / `max_us` across all 5 modules!).
3. `python3 scripts/field/bench_eco_and_pose.py --bridge ./build/pocket_studio_bridge --phase-s 15 --out /tmp/f5_eco_bench`.
4. `web/server.py --mode x5 --no-gimbal` + `pocket_video_eval --detector-mode pose` + `scripts/field/run_field_acceptance.py`.
5. Live C-20T gimbal verification once powered back on (`scripts/launch_studio.ps1 -Mode x5 -Port 8080 -AutoReconnect`).
