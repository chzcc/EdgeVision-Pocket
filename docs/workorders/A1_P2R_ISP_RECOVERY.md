# 工单 A1（P2-R）：硬件 ISP 复启无帧根因排查与恢复

> 状态：✅ 已完成（见 [A1 评审](../reviews/A1_P2R_REVIEW.md)：补齐逆序解绑/`detach` + 1 s 进程间冷却后 12/12 启停、600s 18,010 对零缺号、实况 29.40 FPS，硬件 ISP 已恢复为主线；画面倒置待 C1 统一修正）　·　推荐档位：`L3-high`（两轮未定因再升 `L4-high`）　·　对应清单：[P2 图像与 BPU](../tasks/P2_MEDIA.md)

## 1. 背景与目标

- 已证实基线：硬件 ISP 首轮双路采集可稳定跑满 600 秒（18,010 对帧、缺号 0），但反复销毁重建后出现 **`P2-B-002`**（VIN 输出 2 帧，ISP/VSE 0 帧，出队返回 `-43 HBN_STATUS_NODE_DEQUE_ERROR`）；开机阶段还存在 **`P2-B-003`**（`cam-service` 晚 69–75s 就绪，导致早期 `isp_init` 返回 `-10`）。
- 180° 方向修正目前只在软件 RAW10 备用链路（`scripts/p2/raw_nv12.h`）生效；恢复硬件 ISP 后必须重验画面绝对方向。
- **目标**：定位 `P2-B-002` 根因并恢复硬件 ISP 3A 画质主线（至少达成常驻管线切消费者 10/10，理想达成完整销毁重建 10/10）。

## 2. 涉及文件

- 允许修改：`scripts/p2/source.c`、`scripts/p2/test_lifecycle.sh`、`scripts/p2/audit_lifecycle.py`、`scripts/p2/README.md`、`../outputs/edgevision-pocket/P2/B/<run-id>/`
- 禁止修改：`AGENTS.md`、`docs/ROADMAP.md`、`docs/tasks/*`、`docs/workorders/*`、`configs/hardware/hardware.yaml`、`/boot` 及任何系统开机配置。

## 3. 受控排查矩阵（串行独占 X5，单次仅改一个变量）

0. **前置条件检查**：确认 `systemctl is-active cam-service.service` 输出 `active`，记录 `/proc/interrupts`（isp / isp_mi / isp_fe / vse）、`/sys/class/vps/flow/*` 与 `dmesg` 基线。开机 `-10` 与运行后 `-43` 严格分栏记录。
1. **对照 1（厂商原样例）**：从健康启动运行官方 `single_pipe_vin_isp_vse` 连续 10 轮，确认问题是否在纯厂商样例中复现。
2. **对照 2（显式逆序解绑与销毁顺序）**：在 `scripts/p2/source.c` 清理路径核实板载头文件契约，补齐：
   - 消费者全量归还 `FrameLease` → `hbn_vflow_stop`（对照是否需要 `pause`）；
   - 逆序 `hbn_vflow_unbind_vnode`（`isp→vse` 再 `vin→isp`）；
   - `hbn_camera_detach_from_vin` → 关闭各节点 → 销毁 camera → 销毁 flow → `hb_mem_module_close`。
   - 逐轮记录每步返回码、ISP 中断增量、缓冲池 `FREE/REQ/PRO/COM/USED` 与首帧耗时。
3. **对照 3（常驻管线切消费者 vs 完整重建）**：
   - 若完整重建 10/10 通过，继续跑 600s 压力回归；
   - 若完整重建仍偶发挂死，对比“保持 VIN→ISP→VSE 常驻、仅反复启停检测/预览消费者与录像消费者”10/10 稳定性。
4. **方向核验**：硬件 ISP 恢复后优先验证 sensor/ISP/VSE 硬件 180° 翻转（而非 CPU 软转），保留首帧本机核对朝向与色彩。

## 4. 验收门槛与止损条件

- **理想通过**：硬件 ISP 完整销毁重建 **10/10**（两路非零帧且借还平衡、0 重复归还）+ 600s 零缺号 + 180° 方向确认。
- **可接受降级**：常驻管线切消费者 10/10 稳定、明确记录重建限制及触发条件，并在后续 Stage C1 以常驻采集守护线程落地。
- **1–2 天限时止损**：若证实属官方内核驱动固有缺陷且应用层两种方式均无法恢复，冻结原始证据并报告，补跑 180° 软件 RAW 完整回归作为过渡基线，**不阻塞 Stage B**。
