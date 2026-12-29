# F5 Review — Zero-Return Fix, Smooth Deadzone, Persistent Tracking, `--no-gimbal` & Pose Eval

## 1. Status
- **Offline Implementation & Local Verification**: **PASS** (`141` Python tests OK, `skipped=11` for optional NumPy; `node --check web/app.js` exit `0`).
- **On-Board Verification (RDK X5 + C-20T)**: **PENDING** — both RDK X5 (`192.168.1.130`) and the C-20T gimbal are powered OFF. No SSH/UART/hardware commands were run.

## 2. Root Cause Fixed (P0)
- **`web/gimbal_controller.py`**: `request_frame(0.0, 0.0)` previously set byte 10 (`yaw_ctrl`) to `0x00` (`90 90 00`). On 先飞 C-20T (XF(A5) V1.0.4), `90 90 00` commands yaw follow / return-to-zero (`mtr_yaw -> 0°`), whereas `90 90 90` (`yaw_ctrl=0x90, yaw=0`) holds the current yaw angle at `0.0 °/s`. Every time `FOLLOW` entered the deadzone (or `ARMED` jog released / `PRESET` settled), sending `90 90 00` swung yaw back toward `0°`, causing an infinite "到位 → 回原点 → 抖动" loop.
- **Fix**: `request_frame(..., *, lock_yaw=False)` now sends **`90 90 90`** for zero-rate hold while in `ARMED`, `FOLLOW`, and `PRESET`, and strictly sends **`90 90 00`** in `OBSERVE`, `RECENTERING`, `disarm()`, `estop`, `quiesce()`, UART error fallback, and shutdown.

## 3. Summary of Changes (Packages A–G)
1. **Package A (Protocol Fix)**: `web/gimbal_controller.py` — `lock_yaw` semantics, `SerialPort.write()` unexpected-bytes guard refusing `90 90 90`, `arm()`/`jog(0,0)`/`follow(entering)`/`preset(entering)` aligned to `"90 90 90"`.
2. **Package B (Anti-Jitter Smooth Deadzone)**: `src/control/visual_servo.{hpp,cpp}`, `src/app/studio_bridge.cpp` — `smooth_deadzone` true zero-step ramp anchored at `outer_deadzone_deg`, Studio deadzone `2.2° / 4.2°`, `kp = 1.6 / 1.5`, OneEuro `0.8 Hz / 0.025`.
3. **Package C (Long-Horizon Persistent Tracking)**:
   - `src/tracking/subject_selector.{hpp,cpp}`: `crossing_grace_ns = 500 ms` (`loss_grace_ns = 4.0 s`), `ambiguity_iou_thresh = 0.35f` (below NMS `0.45`), mandatory Re-ID via `rebind_track` even on same `track_id`, crossing deadline checked before recovery, bounded total coasting timer preventing loss↔crossing reset loops.
   - `src/tracking/appearance_reid.{hpp,cpp}`: `single_person_min_similarity = 0.60f` when exactly 1 non-zero candidate exists; strict `0.78f + 0.08f` margin retained for `>= 2` candidates.
   - `web/gimbal_controller.py`: `FOLLOW_DEAD_MAN_NS = 800 ms` (`DEAD_MAN_NS = 400 ms` kept for manual jog), `FOLLOW_BRIDGE_HOLD_NS = 300 ms` (in `FOLLOW` only; UART `< 30 ms` and unsafe feedback strictly unrelaxed).
   - `web/app.js`: `100 ms` heartbeat (`300 ms` timeout, tolerating 2 transient network failures; immediate stop on HTTP `403`/`409`), `discardPreset()` on subject cancel, `gimbalSeq` ordering barrier for stale telemetry polls, `NO GIMBAL` status label.
4. **Package D (F4 Minor Closure)**: `PreviewWorker` persistent libjpeg encoder/buffers in `src/app/studio_bridge.cpp`; atomic JPEG capture `frame_pts_ns` pairing (APP15 marker) + bounded cache in `web/server.py`; `stitch_panorama.py` symlink/path-escape/PPM-stitch tests in `tests/test_field_tools.py`; preset limit/fault tests in `tests/test_studio_server.py`.
5. **Package E (`--no-gimbal` & Board-Only Benchmark)**: `web/server.py --no-gimbal` (never instantiates `SerialPort`, returns HTTP `403` for all motion paths); `scripts/field/bench_eco_and_pose.py` (stdlib-only, zero UART, verifies continuous `eco_10hz` mode, detects counter resets, reports premature EOF exit codes).
6. **Package F (`pocket_video_eval --detector-mode pose`)**: `src/app/video_eval.cpp`, `CMakeLists.txt` — initializes Re-ID gallery on `select_frame`, unifies Pose framing/servo/selector sequence, exports `pose_eval.frames()` for `tracks.csv` in pose mode, labels `tracking_export_source` vs `safety_replay_source`.
7. **Package G (Regression Tests)**: Added C++ tests (`tests/servo/test_visual_servo.cpp`, `tests/tracking/test_subject_selector.cpp`, `tests/tracking/test_appearance_reid.cpp`) and Python tests (`tests/test_gimbal_controller.py`, `tests/test_studio_server.py`, `tests/test_field_tools.py`) including 6,000-tick `FOLLOW` persistence simulation with zero yaw drift and zero unintended drops.

## 4. `L4-high` Audit & Remediation Closure
- **Initial Audit (`outputs/codex_f5_audit/last_message.md`)**: `FAIL` (`B1–B4`, `M1–M7`, `N1–N4`).
- **Remediation (`docs/workorders/F5_REMEDIATION.md`) + Re-Audit (`outputs/codex_f5_reaudit/last_message.md`)**:
  - `B1, B3, B4, M2, M3, M4, M7, N1, N3, N4`: **PASS** (plus C++17 static review clean).
  - Final 3 surgical fixes applied directly and verified locally:
    1. **`B2 / M1 / N2`** (`web/gimbal_controller.py`): `SerialPort.write(frame, validate=...)` now re-runs `commit_valid()` *after* `select.select()` right before `os.write()` (only for `isinstance(self.port, SerialPort)`, keeping mock ports clean). Verified by `test_serial_port_revalidates_after_select_before_os_write`: `1150 -> (FOLLOW, 3, "90 90 90")`, `1151 -> (FOLLOW, 0, "90 90 90")`, `1170 -> (OBSERVE, 0, "90 90 00")`, `1139 -> (OBSERVE, 0, "90 90 00")`.
    2. **`M5`** (`src/app/video_eval.cpp`): Pose mode exports `pose_eval.frames()` to `tracks.csv`/`detections.jsonl` and records `tracking_export_source` / `safety_replay_source` in `summary.json`.
    3. **`M6`** (`scripts/field/bench_eco_and_pose.py`): Mixed-mode ECO phases (any sample outside `eco_10hz`) now report `eco_verified=False` and `status="unverified_eco_mode"`.

## 5. Pending On-Board Verification (Once RDK X5 & Gimbal Are Powered On)
1. X5 native GCC 11.2.0 Release `-O3 -Wall -Wextra -Werror` build & full CTest (`27+` tests).
2. `python3 scripts/field/bench_eco_and_pose.py --bridge ./build/pocket_studio_bridge --phase-s 15 --out /tmp/f5_eco_bench` (`active_30hz` vs `eco_10hz` CPU/RSS/temp/latency).
3. `web/server.py --mode x5 --no-gimbal` camera-only smoke (confirm `403` on motion paths, `NO GIMBAL` HUD).
4. `pocket_video_eval --detector-mode pose` on open-source video samples on X5 (P3-A/B/C eye-line/face anchor metrics).
5. Live gimbal verification via `scripts/launch_studio.ps1 -Mode x5 -Port 8080 -AutoReconnect`: verify zero return-to-origin, zero deadzone hunting, and long-duration persistent `FOLLOW`.
