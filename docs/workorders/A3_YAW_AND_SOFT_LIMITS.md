# 工单 A3（P1-C 收尾）：偏航点动、双轴软限位与外部停稳复核

> 状态：✅ 实机机载验证完成（见 [A3 评审](../reviews/A3_YAW_AND_COEX_REVIEW.md)：偏航 `10/10` `OBSERVED`、`179/179` 帧、`1,401` 对零 CRC 错误，60 s 真 `/dev/ttyS1` + 1080p VPU + BPU 共存 `6,000/6,000` 零超 20 ms；因无外部录像标注 `external_video: UNVERIFIED`）　·　阶段：Stage A　·　对应清单：[P1 串口协议与轴向验证](../tasks/P1_UART.md)

## 1. 背景与目标

- 俯仰轴（`pitch`）已完成台架 ±3°/s × 400 ms 正反各 5 次点动（[P1-C 评审](../reviews/P1_PART_C_REVIEW.md)），但偏航轴（`yaw`）尚未实动验证，且缺少独立外部录像核对停稳。
- **目标**：先离线为 `scripts/p1c/` 补齐受监管的 `--mode yaw`（`--supervised-yaw`）偏航点动与单测，完成 X5 只读串口环境核查（零打开 `/dev/ttyS1`），待操作者开启同步外部录像并确认后，再执行约 20 s 实机偏航点动。

## 2. 协议字段与安全边界

依据 XF(A5) V1.0.4 协议（`Tx::value` 顺序 `[roll(0), pitch(1), yaw(2)]`，单位 `0.1 deg/s`）：
- `pitch_cmd` 字节偏移 `8..9`（小端 `int16_t`），偏航模式下恒为 `0`；
- `yaw_cmd` 字节偏移 `11..12`（小端 `int16_t`），单位 `0.1 deg/s`（±3.0°/s 即 `±30`）；
- `roll` 轴控制字节与速度恒为零速/默认保持值，禁止改变其他轴控制位；
- 反馈软限位**仅读编码器相对角** `mtr_yaw` 与 `mtr_pitch`（**严禁使用姿态偏航 `cam_yaw` 做闭环或软限位**）。

安全门禁：
1. `--mode yaw` **强制要求 `--supervised-yaw`**，缺失时 CLI 必须拒绝退出（零打开串口）。
2. 首对正负脉冲（`cycle == 1`）结束后校验：
   - `hold_pos` 相对 `baseline` 的 `mtr_yaw` 位移显著（`|delta| >= MIN_RESPONSE`）；
   - `hold_neg` 反向位移显著且与正向符号相反；
   - 回位残差 `|residual| <= RETURN_TOLERANCE`（`0.30°`）；
   - 任一不满足立即中止并在 `finally` 中下发保持帧。
3. 偏航行程保护：`|mtr_yaw - initial_mtr_yaw| > YAW_EXCURSION`（`<= 300`，即 `3.0°`）立即中止撤权。
4. 保持既有 `static` 与 `pitch` 模式 100% 向后兼容。

## 3. 允许修改范围

- `scripts/p1c/axis_probe.py`
- `scripts/p1c/bench.py`
- `scripts/p1c/join_axis.py`
- `tests/test_p1c_axis.py`
- `tests/test_p1c_join.py`
- **严禁**：修改 `AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`docs/reviews/*`、`configs/hardware/hardware.yaml`；离线工单阶段严禁连接 SSH 或打开 `/dev/ttyS1`。

## 4. 验收门槛

- **离线工具阶段**：`python -B -m unittest discover -s tests -p 'test_*.py' -v` 全过（覆盖旧 `static`/`pitch` 用例与新增 `yaw` 字节偏移、零俯仰/滚转、首对回位校验、行程保护、缺 `--supervised-yaw` 拒绝、撤销/超时发零与 `join_axis` 偏航对齐用例）。
- **实机阶段（待用户口令启动外部录像后单独执行）**：正反各 5 次 `yaw` 脉冲方向一致、未授权轴非零指令 `0`、回位残差与外部停稳录像复核一致。
