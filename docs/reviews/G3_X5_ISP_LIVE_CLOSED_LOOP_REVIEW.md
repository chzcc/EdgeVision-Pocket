# Stage G3 评审报告：X5 硬件 ISP AUTO↔MANUAL 闭环、VPU H.264 VUI 修复与色彩一致性验证

- **评审日期**: 2026-12-29
- **基线提交**: `472622f`（`main`）
- **工单**: [G3_X5_ISP_AUTO_MANUAL_VUI_AND_CONSISTENCY.md](../workorders/G3_X5_ISP_AUTO_MANUAL_VUI_AND_CONSISTENCY.md)
- **协作分工**: Antigravity（规划与实机闭环）+ Codex `L3-high`（`gpt-6.2-sol` 实现）+ Codex `L4-high`（`gpt-6.3-astra` 只读审计）
- **硬件环境**: RDK X5 V1.0（`192.168.1.130`，Ubuntu 22.04.5，Linux 6.1.83 aarch64，GCC 11.2.0）+ IMX415-FL2.8（CSI0）；全程 `--no-gimbal`，零物理云台运动。

## 1. 核心交付与 `L4-high` 审计闭环

1. **Package 1 — `X5IspBackend` 安全 `AUTO → MANUAL → 恢复原模式` 闭环**
   - `src/media/isp_controller.hpp`：新增 `IspHardwareBackend::restore_hardware_state()` 虚接口，在 `restore_all_baseline()`、失败回滚且无残留修改、以及重复 `snapshot_baseline()` 时强制执行 fail-closed 模式恢复，失败或抛异常即锁死（`locked_out() == true`）。
   - `src/media/x5_isp_backend.{hpp,cpp}`：兼容 X5 启动默认 `HBN_ISP_MODE_AUTO (0)`，写入前切 `HBN_ISP_MODE_MANUAL (1)` 并读回核验模式，恢复时还原初始模式并二次读回确认；新增只读 `ae_roi_ok / ae_zone_ok / nr2d_ok / nr3d_ok / wdr_ok` 与 `cproc_mode`。
   - `src/app/isp_probe.cpp`：核验 `initial_cproc_mode → active_cproc_mode(1) → restored_cproc_mode == initial_cproc_mode`；当初始为 `AUTO(0)` 时由 `IspController` 在 `MANUAL` 阶段完成基准值读回校验（避免恢复 `AUTO` 后硬件自动调节值覆盖造成误判），初始为 `MANUAL(1)` 时保持严格数值相等校验。
   - 新增单测 `tests/quality/test_isp_controller.cpp`。
2. **Package 2 — VPU H.264 VUI 修复**
   - `src/record/vpu_recorder.cpp`：针对 G2 实测 `rc = -268435447`（`HB_MEDIA_ERR_INVALID_PARAMS`），将 `configure_vui()` 移至 `hb_mm_mc_initialize()` 之后、`hb_mm_mc_configure()` 之前，并补齐 `sar_width/sar_height/vui_num_units_in_tick/vui_time_scale` 非零默认值防护与显式日志。
3. **Package 3 — AArch64 NEON `vqtbl4q_u8` 256 字节 Y-LUT 加速**
   - `src/quality/color_pipeline.cpp`：以 4 组 `uint8x16x4_t` 表配合 `vqtbl4q_u8` + `vorrq_u8` 实现 16 字节/拍位精确查表（表加载提到行循环外），并在 `uv_lut_` 路径加入 `__builtin_prefetch`。
   - 新增单测 `tests/quality/test_color_pipeline.cpp`，覆盖全 256 Y 码值、4 种预设、Limited/Full 组合及向量体+标量尾。
4. **Package 4 — 预览 JPEG vs VPU H.264 色彩一致性评测器**
   - 新增纯标准库 + `ffmpeg`/`ffprobe` 脚本 `scripts/field/measure_preview_record_iq.py` 与 13 项离线单测 `tests/python/test_measure_preview_record_iq.py`（补齐 `tests/python/__init__.py`）。
5. **Codex `L4-high` 审计发现与修复（6/6 闭环）**
   - **B1**: `/frame.jpg` → `/api/snapshot`（Studio 真实端点）。
   - **B2**: 录前检查 `GET /api/status`，若已在录像则拒绝启动/停止，避免打断他人会话。
   - **M1**: `X5IspBackend::write()` 与 `isp_probe.cpp` 强制校验激活模式 `active_cproc_mode == 1`。
   - **M2**: `POST /api/isp/profile` 后增加 `0.3 s` 异步生效等待。
   - **M3**: 录前记录 `before_names` 与本地文件集合，仅接受本次新生成的 `.h264`。
   - **N1**: 新增 `tests/python/__init__.py` 与 `sys.path` 引导，使标准 `unittest discover -s tests` 可自动发现 13 项新单测。

## 2. RDK X5 实机验证结果（全部来自原始日志）

| 验证项 | 实测结果 | 证据文件 |
|---|---|---|
| 本地 Python 单元测试 | `170` 项运行（含 13 项 G3 新测试 `0.042 s` 通过），`11` 项跳过；预设保存时序用例复测 `0.064 s` 通过 | 终端输出 |
| X5 GCC 11.2.0 `-Werror` 编译 | **`BUILD_RC=0`**，零告警 | `outputs/g3_x5_verify/isp_probe_build.log` |
| X5 原生 CTest | **`32/32`（`100%`，`17.28 s`）**，含 `isp_controller` 与 `color_pipeline` | `outputs/g3_x5_verify/ctest.log` |
| Cortex-A55 `ColorPipeline` 基准 | 1080p NV12: `58.01`（G1）→ `14.33`（G2）→ **`10.08 ms`（G3，`5.75×`，`−82.6%`）**；640×360 扫描行 **`2.01 ms`**；3A `3.02 ms`；`ΔE2000` `1.375 µs` | `outputs/g3_x5_verify/isp_bench/isp_bench.json` |
| 硬件 ISP `AUTO↔MANUAL` 闭环 | **`passed=true`、`close_ok=true`、`leases_balanced=true`、`locked_out=false`**；`cproc_mode`: **`0(AUTO) → 1(MANUAL) → 0(AUTO)`**；`baseline=1`、`target=1.01`、`readback=1.0099999904632568`、`rollback_verified=true`；9 项只读模块全 `true`（`hist/exposure/awb/cproc/ae_roi/ae_zone/nr2d/nr3d/wdr`） | `outputs/g3_x5_verify/isp_probe/isp_probe_report.json` |
| VPU H.264 VUI | **`VPU VUI configured color_code=6 full_range=0 get_rc=0`**（两条录像）；`ffprobe` 输出 **`pix_fmt=yuv420p`、`color_range=tv`、`color_space=smpte170m`、`color_transfer=smpte170m`、`color_primaries=smpte170m`** | `outputs/g3_x5_verify/step_b_pose_hygiene.log` |
| 预览 JPEG vs VPU H.264 ΔE2000 | `standard`: **`mean ΔE2000 = 2.085914`（PASS ≤ 5.0）**，`max = 3.684651`；`cinema_warm`: **`mean ΔE2000 = 2.295323`（PASS ≤ 5.0）**，`max = 4.583899` | `outputs/g3_x5_verify/step_a_vui_iq.log` |
| X5 BPU Pose 视频评测（`people.mp4`，60 帧） | `497` 检测、`13` 确认 ID、`3` 次遮挡恢复（最大 `28` 帧 / `966.67 ms`）、`1` 次 Re-ID 恢复；`eye_midpoint_ratio=65.79%`；`total_ms` P50 **`9.80 ms`**（`infer 9.35 ms`、`post 0.331 ms`）；3 组安全回放误授权/过期覆盖/复活均 **`0`** | `outputs/g3_x5_verify/pose_eval_people/summary.json` |
| X5 环境卫生 | `AUTH_SHA256=4f3c5ddb...a53f3`（`1` 行）、`CAM_SERVICE=active`、`NO_STRAY_PROCS`、`REMOTE_TAR_CLEAN` | `outputs/g3_x5_verify/step_b_pose_hygiene.log` |

## 3. 遗留与边界

- 所有可自动化的软件功能、性能/NEON 优化、硬件 ISP `AUTO↔MANUAL` 写读回闭环、VPU H.264 VUI 及预览/录像客观 ΔE2000 评估均已在真机完成。
- 仍待用户本人在场值守的物理现场项（Track B）：ColorChecker 实拍色差标定、Live Studio 监督 `FOLLOW` 云台跟拍、以及 P3–P7 真人出镜/手持三轴走动样片录制。
- 已知注记：`r_frame_rate=25/1` 为裸流 `ffprobe` 默认探测显示值（实际 PTS 与编码配置为 `30 FPS`）。
