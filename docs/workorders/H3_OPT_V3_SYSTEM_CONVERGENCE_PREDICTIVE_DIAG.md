# Stage H3 (Opt-v3): Energy-Budget Controller, Shared Luma Pyramid, Async VPU Writer, Predictive Servo & Incident Recorder

- **Status**: DRAFT (dispatch after H2 commit)
- **Tier**: `L3-high` (`execute`) → `L4-high` (`readonly` audit)
- **Strict Boundaries**:
  - Do NOT touch, edit, or stage `docs/site/**`, `docs/EdgeVision-Pocket-Phase0/**`, `scripts/pocket_workflow.py`, `tests/test_pocket_workflow.py`, `configs/hardware/hardware.yaml`, or `outputs/`.
  - Zero warning suppressions under strict GCC `-O3 -Wall -Wextra -Werror`.
  - Keep full backward compatibility for existing public APIs/CLI flags.

## 1. Power & Thermal (`V3-P`)

1. **`EnergyBudgetController` (`src/system/energy_budget.{hpp,cpp}` + `tests/system/test_energy_budget.cpp`)**:
   - Deterministic policy controller combining `PowerTier`, `ThermalState`, deadline slack (`ms`), and recording queue age (`ms`) to pick the lowest-cost operating profile while enforcing strict priority:
     1. Motion safety (never reduce 100 Hz UART)
     2. Observation freshness
     3. Active recording continuity
     4. Identity tracking
     5. Preview quality
     6. Optional diagnostics (3A/sharpness/EIS)
   - Outputs `BudgetDecision { PowerTier effective_tier; float bpu_hz; float jpeg_hz; float advisor_hz; bool allow_eis; bool allow_sharpness; bool degraded_thermal; std::uint32_t estimated_mw; }`.
   - Unit test `tests/system/test_energy_budget.cpp` running a deterministic 60-minute (3,600 s) mixed-workload simulation (empty room → entry → follow → occlusion → recording → warm/hot thermal spike → cooldown) comparing total estimated energy score of `EnergyBudgetController` vs always-active 30 Hz baseline (and vs fixed `Eco`-only policy), asserting `>= 20%` lower energy score vs fixed v2 profile and zero safety/recording interruptions! Register in `CMakeLists.txt`.

## 2. Memory, Bandwidth & Inference (`V3-M`)

1. **Shared Luma Pyramid / Analysis Cache (`src/quality/frame_analysis_cache.{hpp,cpp}` + `tests/quality/test_frame_analysis_cache.cpp`)**:
   - Single-pass 4× downsampled luma pyramid (`160×90` from `640×360`) + 16×12 tile mean luma & mean gradient summary computed once per frame and reused across `DeepEco` motion wakeup, `Isp3A` scene-cut check, and `EIS` static-frame pre-check!
   - Zero heap allocations after `prepare(width, height)` (reusable internal `std::vector<uint8_t>`).
   - Register in `CMakeLists.txt` and add unit test verifying exact downsampling, stride handling, zero-change detection, and high-motion detection.
2. **Async Encoded-Packet Writer Queue in `VpuRecorder` (`src/record/vpu_recorder.cpp`)**:
   - Under `#if defined(POCKET_HAS_X5_SDK)` (so host builds remain clean and tested!): add a bounded compressed-packet ring/queue (`std::deque<Packet>` backed by reusable buffer pool) so the encoder thread copies compressed H.264 bytes and calls `hb_mm_mc_queue_output_buffer()` **immediately** without blocking VPU hardware output buffers on `fwrite()`.
   - Dedicated writer thread drains packets + PTS CSV entries atomically; throttle `std::filesystem::space()` checks to every 30 frames (or 1 s) instead of every frame syscall.
3. **Locale-Free Fast `TelemetryWriter` (`src/app/studio_bridge.cpp`)**:
   - Replace per-field `std::snprintf("%.6g", ...)` in `TelemetryWriter::operator<<(double)` with `std::to_chars(buffer, buffer + sizeof(buffer), value, std::chars_format::general, 6)` when available (`__cpp_lib_to_chars >= 201611L`), falling back to `snprintf` only if unsupported. Zero locale lock / printf format parsing at 30 Hz!

## 3. Gimbal Stability & Visual Servo (`V3-C`)

1. **Predictive Alpha-Beta Target Estimator + Derivative-on-Measurement + Gyro Feedback Decode (`src/control/visual_servo.{hpp,cpp}`, `src/control/servo_bench.cpp`, `web/gimbal_controller.py`)**:
   - Add optional `enable_alpha_beta_prediction = false` (default `false` for exact backward compatibility with existing tests; enabled in `studio_bridge.cpp` and new `servo_bench` comparison!) with:
     - Tracks **measured target angle** independently of framing-preset `ref_px` changes (zero derivative kick when switching `center ↔ left_third ↔ right_third`!).
     - Alpha-beta velocity estimation with variable `dt`, innovation gating (clamping outlier jumps), and bounded lead horizon (`max_lead_s`).
     - Optional `measured_gimbal_rate_deg_s` argument on `compute()` so camera self-motion feedforward uses real gyro rate instead of commanded proxy when available (strictly independent of drifting `att_yaw(5)`!).
     - Strictly bypassed & reset on any hold, invalid observation, epoch change, or soft limit!
   - In `web/gimbal_controller.py`: expose decoded `gyro_pitch_dps` / `gyro_yaw_dps` / `gyro_roll_dps` from the first 3 rate fields of XF(A5) feedback (read-only telemetry fields; verify exact units documented in protocol parser & keep safe guards intact!).
   - Extend `src/control/servo_bench.cpp` / `src/app/p_bench.cpp` (`--opt-bench`) with a **moving-target tracking + preset-switch kick test** comparing baseline `ProportionalDeadzone` vs `Opt-v3` alpha-beta predictive servo (verifying lower moving-target RMS and zero preset-switch derivative kick!).
2. **Two-Tier Re-ID Gallery + Ambiguity Freeze + Post-Reacquisition Rate Ramp (`src/tracking/appearance_reid.{hpp,cpp}`, `src/tracking/subject_selector.{hpp,cpp}`, `tests/tracking/test_appearance_reid.cpp`, `tests/tracking/test_subject_selector.cpp`)**:
   - In `ReIdMatcher`: add optional long-term anchor gallery (`long_term_gallery_`, slow EMA `0.02f`) + short-term gallery (`gallery_`, normal EMA) + `set_frozen(bool)` so updates freeze cleanly during crossing ambiguity (`ambiguity_iou_thresh`), scoring `max(sim_short, 0.9f * sim_long)` when long-term is ready (never forgetting the subject during brief occlusion/crossing!).
   - In `SubjectSelector` / `VisualServo`: apply optional smooth 300 ms `reacquire_ramp_scale` (`0.0 → 1.0` linear ramp after rebinding from `Coasting → Locked`) to eliminate command discontinuity spikes after occlusion recovery!
   - Add unit tests confirming ambiguity freeze preserves gallery and post-reacquisition ramp reduces initial step discontinuity by ≥30% with 0 wrong-subject authorizations.

## 4. Other Modules (`V3-O`)

1. **Correlated In-Memory Incident Ring Recorder (`src/common/incident_recorder.{hpp,cpp}` + `tests/common/test_incident_recorder.cpp`)**:
   - Fixed-capacity ring buffer (default 300 entries ≈ 10 s at 30 Hz, zero steady-state allocations!) correlating `timestamp_ns`, `frame_id`, `subject_epoch`, `motion_epoch`, `servo_yaw_dps`, `servo_pitch_dps`, `power_tier`, `thermal_state`, `record_queue_depth`, and `event_tag`.
   - `dump_json(path, reason)` atomically writes a sanitized JSON snapshot (via temp file + rename, zero pixel data!) ONLY when triggered by fault/stop — never synchronous disk I/O in the control loop!
   - Register in `CMakeLists.txt` with unit test verifying ring wrap-around, ordering, JSON schema validity, and atomic dump.
2. **Hardware-Histogram-Assisted `Isp3AEngine::analyze_with_hw_hist` (`src/quality/isp_3a.{hpp,cpp}`, `tests/quality/test_color_and_3a.cpp`)**:
   - Allow `Isp3AEngine` to consume an optional 256-bin hardware ISP luminance histogram (`const std::array<std::uint32_t, 256>* hw_hist`) for percentiles/highlight/shadow clip stats (skipping software histogram accumulation when provided and non-empty!).
   - Keep full software fallback when `hw_hist == nullptr` or sum is `0` (like current X5 driver probe where `hist_bins_sum == 0`!).
3. **Timestamp-Matched Preview/Record Metadata in `scripts/field/measure_preview_record_iq.py`**:
   - Add optional `capture_ts_ns` / `pts_delta_ms` reporting in `PREVIEW_RECORD_IQ.json` and `PREVIEW_RECORD_IQ.md` by extracting embedded APP15 JPEG timestamp (if present) and reading matching `.pts.csv` row (if co-located), flagging `sync_warning` when capture skew exceeds `150 ms`! Update `tests/python/test_measure_preview_record_iq.py`.

## Verification
- Strict GCC `-O3 -Wall -Wextra -Werror` compliance; zero suppressions.
- List all modified/created files concisely in the final summary.
