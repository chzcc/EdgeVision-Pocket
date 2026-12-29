# Stage G2 Review — Fast `ColorPipeline`, Real X5 `X5IspBackend`, VPU VUI Probe & Studio HW-ISP Controls

## 1. Status
- **Offline Tests**: `python -B -m unittest discover -s tests -p "test_*.py" -v` → **`Ran 157 tests in 7.955s — OK (skipped=11)`**; `node --check web/app.js` exit `0`.
- **RDK X5 Native Build & CTest**: GCC `11.2.0` aarch64 `-O3 -Wall -Wextra -Werror` **100% zero warnings** (all targets including `pocket_isp_probe` and `pocket_studio_bridge`); **CTest `30/30` (`100%`, `17.16 s`)**.
- **SSH Hygiene**: `~/.ssh/authorized_keys` restored to exact baseline SHA-256 `4f3c5ddb10752db53e72fb3a83aa4e9706a11a234173beb887f533b5759a53f3` (1 line); `cam-service.service = active`; all local temporary keys removed.

## 2. Measured Cortex-A55 `ColorPipeline` Speedup (`outputs/g2_x5_verify/isp_bench.json`)
| Benchmark (64 iterations, real RDK X5) | G1 Baseline P50 | G2 LUT P50 | P95 | Max | Speedup |
|---|---:|---:|---:|---:|---:|
| `grade_scanline_ycbcr_640x360` | `10.02 ms` | **`2.01 ms`** | `2.05 ms` | `2.10 ms` | **`5.0×` (`−79.9%`)** |
| `grade_nv12_planes_1920x1080` | `58.01 ms` | **`14.33 ms`** | `14.42 ms` | `14.45 ms` | **`4.05×` (`−75.3%`, fits 30 FPS `33.3 ms` budget!)** |
| `isp_3a_640x360` | `3.02 ms` | **`3.02 ms`** | `3.03 ms` | `3.04 ms` | — |
| `delta_e_2000` | `1.375 µs` | **`1.375 µs`** | `1.375 µs` | `1.458 µs` | — |

`L4-high` independently verified **14,820** arithmetic test cases (0 errors) and **256/256** NEON range-scaling codes (0 differences).

## 3. Live X5 Hardware ISP Probe (`outputs/g2_x5_verify/isp_probe_report.json`)
- **All 4 real SDK readouts succeeded**: `hist_ok = true`, `exposure_ok = true`, `awb_ok = true`, `cproc_ok = true` (`cproc_contrast = 1.0`, `cproc_saturation = 1.054729`), `detection_frames = 3`, **`leases_balanced = true`**.
- **Fail-closed verification worked as designed**: CPROC on X5 boots in `HBN_ISP_MODE_AUTO` (not `HBN_ISP_MODE_MANUAL`), so `X5IspBackend` safely reported `contrast_supported = false` / `saturation_supported = false` / `baseline_ready = false` without clobbering auto-tuning, and `isp_probe` returned `rc=1` rather than falsely claiming rollback passed.
- **Tracked G3 step**: add explicit opt-in `AUTO → MANUAL → restore AUTO` transition inside `X5IspBackend` + live `cproc` write/readback/rollback test.

## 4. Live VPU H.264 Recording & `ffprobe` VUI Finding (`outputs/g2_x5_verify/ffprobe_vui.txt`)
- Studio `--no-gimbal` recorded **`67` frames in `2.2 s` (`30.4 FPS`)** cleanly (`server_rc = 0`, `cam-service: active`).
- `hb_mm_mc_set_vui_config` returned `rc=-268435447` (non-fatal warning logged; recording unaffected).
- **`ffprobe` revealed a key color discovery**:
  - `codec_name=h264`, `width=1920`, `height=1080`, **`pix_fmt=yuvj420p`**, **`color_range=pc`** (`full-range`), `color_space/transfer/primaries=unknown`.
- **Tracked G3 step**: call `hb_mm_mc_set_vui_config` using the verified X5 codec parameter ordering (`video_full_range_flag = 1` or aligned with ISP grayscale card measurement), and re-verify `ffprobe` + preview-vs-recording `ΔE2000 <= 3.0`.

## 5. `L4-high` Audit Closure (`outputs/codex_g2_audit/last_message.md`)
- **`B1`** (`web/server.py` `/api/isp/hw/*` holding `self.lifecycle` during 2 s bridge ACK wait): **FIXED** — moved `HW_ISP_COMMANDS` outside `self.lifecycle` in `post()` so E-STOP/disarm is never blocked.
- **`B2`** (`src/media/x5_isp_backend.cpp` `manual_cproc` hardcoded `false`): **FIXED** — enabled exact `attr.mode == HBN_ISP_MODE_MANUAL` verified from X5 `/usr/include/isp_common.h`.
- **`M2`** (`src/app/isp_probe.cpp` reporting `passed=true` when rollback test requested but skipped): **FIXED** — `run_ok` requires `attempted && applied && rollback_verified` whenever `--test-write-rollback` is set.
- **`M1`** (`mc_video_vui_params_t.h264_vui`): verified by real GCC 11.2.0 `-Werror` X5 compilation (`vpu_recorder.cpp` compiled zero warnings).
