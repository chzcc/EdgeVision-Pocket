# Workorder F6 — Cross-Module NEON/Zero-Alloc Performance Optimization, Unified `--perf-modules` Benchmark, Track B Field Acceptance Harness & Roadmap/Dashboard Sync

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
   - Do **NOT** search Windows drives for C++ compilers, Docker, WSL, or SSH. Native C++ build/CTest runs later once RDK X5 is powered back on.
   - Ensure ALL C++ changes compile cleanly under GCC 11.2.0 aarch64 with `-std=c++17 -O3 -Wall -Wextra -Werror` (zero unused params/vars, zero sign-compare warnings, zero uninitialized fields, zero missing switch cases).
   - Locally run ONLY: `python -B -m unittest discover -s tests -p "test_*.py" -v` (all Python tests must pass 100%, zero failures, zero errors).
5. **Strict Parity & Safety Invariants**:
   - Zero change to telemetry JSON schema, gimbal safety rules, `90 90 90` vs `90 90 00` protocol semantics, `SelfieSelector`/`GestureRecordController` (`authorizes_gimbal_motion == false`), or `EisStabilizer` (`feeds_back_to_gimbal == false`).
   - Every ARM64 NEON fast path MUST have an exact bounds guard (never read past the end of an image row/plane or float array!) and a matching scalar fallback so output is bit-exact (or `< 1e-6f` for `bhattacharyya_similarity`).
   - Never fabricate unmeasured hardware numbers in `docs/ROADMAP.md` or `web/milestones_data.py` — clearly mark F5/F6 on-board verification as pending X5 power-on.

---

## 1. Package 1 — Pose Postprocess NEON & Zero-Alloc `detect_into`
**Files**: `src/inference/yolo_pose_postprocess.cpp`, `src/inference/bpu_yolo_pose.hpp`, `src/inference/bpu_yolo_pose.cpp`, `src/app/studio_bridge.cpp`

1. `src/inference/yolo_pose_postprocess.cpp`:
   - Under `#if defined(__ARM_NEON) || defined(__aarch64__)`:
     - Vectorize `finite(const float* data, int count)`: 4 floats/iteration using `vld1q_f32` -> `vreinterpretq_u32_f32` -> IEEE-754 non-finite check `(bits & 0x7f800000u) == 0x7f800000u` (`vandq_u32`, `vceqq_u32`, `vmaxvq_u32` — immediately return `false` if nonzero), plus exact scalar tail for remaining `< 4` floats.
     - Vectorize the 8,400-cell class-logit scan in `decode_into()`: 4 floats/iteration checking BOTH non-finite exponent bits (`== 0x7f800000u`) AND `vcgeq_f32(vals, thresh_vec)`. Only when `vmaxvq_u32(vorrq_u32(nonfinite_mask, hit_mask)) != 0` do we inspect the 4 individual lanes in exact index order (returning `Status::nonfinite_tensor` on any non-finite logit, pushing `{level, index + lane, score}` on `score >= threshold_logit_`). Keep exact scalar tail for remainder.
     - Check whether `candidates_` copy to `out` can avoid reallocation: `out.assign(candidates_.begin(), candidates_.end());` already reuses caller capacity cleanly; keep deterministic ordering intact.
2. `src/inference/bpu_yolo_pose.{hpp,cpp}`:
   - Add:
     ```cpp
     struct BpuYoloPoseTimings {
         double letterbox_ms = 0;
         double infer_ms = 0;
         double postprocess_ms = 0;
     };
     ```
   - Add method `BpuYoloPoseTimings detect_into(Nv12View frame, std::vector<PoseDetection>& out, bool rotate_180 = false);` reusing the caller's vector capacity cleanly (no per-frame `std::vector<PoseDetection>` allocation!).
   - Implement `BpuYoloPoseDetector::detect(Nv12View frame, bool rotate_180)` by calling `detect_into` so existing callers remain 100% backward compatible.
3. `src/app/studio_bridge.cpp`:
   - In `Studio::process()` pose branch, replace `pose_detector_->detect(...)` + `std::move` with `const auto timings = pose_detector_->detect_into(..., pose_detections_, true); infer_ms_ = timings.infer_ms;`. Pre-reserve `pose_detections_` and `pose_boxes_` (e.g., `32`) in `Studio` constructor if helpful.

---

## 2. Package 2 — EIS NEON 5×5 SAD, Unrolled Resize & Zero-Copy `prev_eis_frame_`
**Files**: `src/eis/eis_stabilizer.cpp`, `src/app/studio_bridge.cpp`

1. `src/eis/eis_stabilizer.cpp`:
   - Under `#if defined(__ARM_NEON) || defined(__aarch64__)`:
     - In `match_patch()`, compute a 5-byte lane mask `{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0}` and load the 5×5 reference rows into 5 `uint8x8_t` (with the trailing 3 bytes zeroed so uninitialized bytes cannot enter SIMD).
     - For each candidate `(x, y)`, use NEON `vabd_u8` + `vand_u8(diff, mask)` + `vaddlv_u8` **ONLY when `(x - patch_half) + 8 <= width`** (so an 8-byte `vld1_u8` load at row `y + patch_half - 1` can NEVER read past the right edge of the last row of the image plane!).
     - Fall back to the exact existing scalar 5-byte expression for the right-most columns where `(x - patch_half) + 8 > width`.
     - Preserve exact early-exit (`if (cost > best_cost) break;`), exact `best_cost`, and exact `tied` semantics!
   - In `resize_plane()`, unroll the inner `x` loop 4× for both `sample_bytes == 1` (Y) and `sample_bytes == 2` (UV), with a scalar tail for remaining `< 4` columns, preserving bit-exact output.
2. `src/app/studio_bridge.cpp`:
   - Replace `std::vector<std::uint8_t> prev_y_` (`230,400 B` alloc + `6.9 MB/s` `std::copy_n` at 30 Hz) with `FramePtr prev_eis_frame_;`.
   - In `Capture` / `main()` where `common::FramePool` is created for `Studio`, bump pool capacity by `+1` slot (so holding `prev_eis_frame_` never causes overflow heap allocations!).
   - In `update_eis()`: pass `prev_eis_frame_->nv12.data()` as `prev_y`, and assign `prev_eis_frame_ = frame_;` (zero copy, O(1) refcount swap!). Remove `prev_y_.resize(...)` and `std::copy_n(...)`.
   - In `reset_eis()`: call `prev_eis_frame_.reset();` immediately (and remove `has_prev_y_` or keep `prev_eis_frame_ != nullptr` as the exact single source of truth!) so frames are always returned promptly to `FramePool` on disable/stale/stop.

---

## 3. Package 3 — `ByteTracker` Precomputed Cost Matrix & Early-Exit
**Files**: `src/tracking/byte_tracker.cpp`

1. Add reusable workspace vectors inside `ByteTracker::Workspace`:
   - `std::vector<Box> track_boxes, det_boxes;`
   - `std::vector<double> cost_matrix;`
2. In `assign()`:
   - Return immediately (clearing/sizing `matches.assign(rows, real_columns)`) if `rows == 0 || real_columns == 0`.
3. In the association helper inside `byte_tracker.cpp` (check exact function name/call sites before editing):
   - Precompute `track_boxes` (`track->filter.bounds()`) once per row, `det_boxes` (`box(*det)`) once per column, and `cost_matrix[row * real_columns + col]` once per `(row, col)` pair (including `match_thresh` / `forbidden` check!).
   - Pass a lightweight lookup lambda reading `ws_->cost_matrix[r * real_columns + c]` into `assign()`, eliminating redundant `Kalman::bounds()` and `iou()` recomputations inside the Hungarian inner loop while keeping 100% bit-exact assignment parity!
   - Guard against `std::size_t` overflow on `rows * real_columns` gracefully.

---

## 4. Package 4 — `AppearanceReId` Fast Shift Binning & NEON Bhattacharyya
**Files**: `src/tracking/appearance_reid.cpp`

1. In `extract()`:
   - Replace `luma_row[x] * y_bins / 256` with `luma_row[x] >> 4` (exact for `uint8_t`, `y_bins == 16`).
   - Replace `chroma_row[chroma_x] * uv_bins / 256` with `(static_cast<unsigned>(chroma_row[chroma_x]) * 24u) >> 8` (and same for `chroma_x + 1`; exact for `uint8_t`, `uv_bins == 24`).
   - Precompute `const float inv_y = 0.25f / static_cast<float>(samples);` and `const float inv_uv = 0.375f / static_cast<float>(samples);` outside the 64-bin normalization loop.
2. In `bhattacharyya_similarity()`:
   - Under `#if defined(__ARM_NEON) || defined(__aarch64__)`:
     - Vectorize across all 64 floats (`i += 4`, 16 iterations) using `float32x4_t acc = vdupq_n_f32(0.0f);`, `vmulq_f32`, `vsqrtq_f32`, `vaddq_f32`, and reduce with `vaddvq_f32(acc)` (on `__aarch64__`; safe fallback loop on 32-bit ARM without `vsqrtq_f32` or `vaddvq_f32`!).
     - Note: guard `#if defined(__aarch64__)` specifically for `vsqrtq_f32` and `vaddvq_f32` (since Cortex-A55 X5 is AArch64 and ARMv7 doesn't have `vsqrtq_f32` / `vaddvq_f32`!).
     - Return `std::min(sum, 1.0f)`.

---

## 5. Package 5 — `Studio` Bridge Zero-Alloc Telemetry Formatting
**Files**: `src/app/studio_bridge.cpp`

1. Add a persistent reusable `std::string telemetry_buf_;` (pre-reserved `4096` bytes in `Studio` constructor) and small `static` zero-alloc append helpers (using `std::snprintf` into a fixed stack buffer or `std::to_chars`, handling non-finite `double`/`float` as `0` or matching existing behavior cleanly!).
2. Keep the **EXACT** same JSON keys, ordering, `boolalpha` (`true`/`false`), `null` handling, and escaping (`json_string` appended into `telemetry_buf_`) in `Studio::telemetry()`.
3. Replace `std::ostringstream out;` in `Studio::telemetry()` with `telemetry_buf_.clear();` + appends + `std::cout.write(telemetry_buf_.data(), static_cast<std::streamsize>(telemetry_buf_.size())); std::cout.put('\n'); std::cout.flush();`.
4. Ensure `telemetry_buf_` never shrinks and triggers zero heap allocations in steady state (up to typical track counts).

---

## 6. Package 6 — Unified `--perf-modules` Micro-Benchmark & C++ Regression Tests
**Files**: `src/app/p_bench.cpp`, `CMakeLists.txt`, `tests/servo/test_visual_servo.cpp` (or existing/new C++ test files — check `CMakeLists.txt` first!)

1. Extend `src/app/p_bench.cpp` with `--perf-modules` (and include it in `--all`):
   - Benchmark 5 deterministic `640×360` workloads (with warmup + timed iterations, reporting `iterations`, `p50_us`, `p95_us`, `max_us`, `passed`):
     1. `yolo_pose_postprocess`: 8,400 cells, 3 persons + non-finite check (verify `Status::ok` and `3` detections + non-finite returns `Status::nonfinite_tensor`).
     2. `eis_estimate_and_resize`: `640×360` NV12, `radius=12`, exclusion ROI + known background shift (verify `valid == true` and right-edge patch safety!).
     3. `byte_tracker_update`: 12 tracks × 12 detections with transient drop + crossing (verify finite stable track IDs).
     4. `appearance_reid`: `640×360` NV12 extract + 4-candidate match + `bhattacharyya_similarity` (verify self-similarity `>= 0.9999f`).
     5. `sharpness_y_plane`: `640×360` full frame & portrait ROI.
   - Write `<out>/perf_modules.json` and include `"perf_modules"` in `<out>/summary.json`.
   - Ensure `CMakeLists.txt` links `pocket_p_bench` cleanly with all needed libraries under `-std=c++17 -O3 -Wall -Wextra -Werror`.
2. Add C++ parity/boundary tests (checking exact test filenames registered in `CMakeLists.txt`!):
   - EIS right-edge column safety (`x` near `width - 3`) and `resize_plane` unrolled-vs-reference exact pixel parity (odd width/height & odd crop origin).
   - Pose postprocess non-finite logit in lanes 0..3 and tail cells (`8397..8399`), plus multi-person NMS sorting parity.
   - ByteTracker empty detections/tracks early-exit and dense 12×12 assignment parity.
   - `appearance_reid` fast shift binning + `bhattacharyya_similarity` exact bounds (`[0, 1]`, orthogonal = `0`, identical = `1`).

---

## 7. Package 7 — Track B Field Acceptance Scorecard Harness & Roadmap/Dashboard Sync
**Files**: `scripts/field/run_field_acceptance.py`, `docs/ROADMAP.md`, `web/milestones_data.py`, `tests/test_field_tools.py`

1. Create `scripts/field/run_field_acceptance.py` (Python 3 stdlib-only, zero UART, fail-closed):
   - CLI: `--artifacts-dir DIR --out DIR [--dry-run]`.
   - `--dry-run` prints & writes the ordered Track B X5 checklist (`B2/P7-A` focus targets -> `B3/P3` real pose video eval -> `B4/P4` authorized step & framing A/B -> `B5/P5` real angular-rate snapshot -> `B6/P6` handheld 3-axis & end-to-end sample) without needing any artifacts.
   - Normal mode inspects `<artifacts-dir>` for optional JSON summaries per track (`p7a_focus/summary.json`, `p3_eval/summary.json`, `p4_servo/summary.json`, `p5_snapshot/summary.json`, `p6_handheld/summary.json` — keep schema simple and documented in `--dry-run`), validates required fields strictly (missing -> `PENDING_HARDWARE`, malformed/invalid/failed threshold -> `FAIL`, valid & meeting thresholds -> `PASS`), never fabricates values, and writes `<out>/ACCEPTANCE_SCORECARD.json` + `<out>/ACCEPTANCE_SCORECARD.md`.
   - Add unit tests in `tests/test_field_tools.py` covering `--dry-run`, all-missing (`PENDING_HARDWARE`), malformed JSON (`FAIL`), partial pass, and full pass.
2. Update `docs/ROADMAP.md`:
   - Append Stage F rows (`F2`, `F3`, `F4`, `F5`, `F6`) accurately reflecting what IS verified on X5 (`F2` `6020dad`, `F3` `acfc8b2`, `F4` `e88da0b`) and what is offline-committed pending X5 power-on (`F5` `61d331d`, `F6` pending X5 build/CTest/`--perf-modules`). Do NOT claim F5/F6 passed on hardware!
3. Update `web/milestones_data.py`:
   - Add one clean `"F2-F6"` card inside `MILESTONES["cards"]` summarizing verified F2–F4 X5 metrics and explicitly marking F5/F6 as offline-verified pending X5 power-on. Preserve ALL existing `ACCEPTANCE` IDs and pass all milestone tests in `tests/test_studio_server.py`.

---

## 8. Final Checklist Before Stopping
1. Run `python -B -m unittest discover -s tests -p "test_*.py" -v` and verify **100% OK (0 failures, 0 errors)**.
2. Run `git status --short` and verify ZERO forbidden paths touched.
3. Return a concise summary of all 7 packages, exact modified/created files, test count, and any caveats for future X5 native build.
