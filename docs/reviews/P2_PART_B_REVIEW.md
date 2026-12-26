# P2-B　预览背压与资源归还

**2026-12-25 · 重启后复验，P2-B 未通过**　X5 + IMX415，不控制任何轴。使用 [构建记录](../../../outputs/edgevision-pocket/P2/B/20261224T080137.810273Z-irv9f0qf/build.log) 中的 C 采集源码 51f23973…，单帧 FrameLease 持有 SDK 句柄，拷贝完成就归还。Python 只持有副本，同一时间最多一项同步推理。保留复制基线，未验证直接共享 SDK 内存给 BPU。

## 10 次阻塞

[首轮审计](../../../outputs/edgevision-pocket/P2/B/20261224T075545.209353Z-j2pu9lua/audit.json) 的最后一个阻塞未完整落在推理窗口内。另建目录，用 [profile.sh](../../scripts/p2/profile.sh) stress 运行 28 秒采集、26 秒检测。

- [10 次预览阻塞](../../../outputs/edgevision-pocket/P2/B/20261224T080409.131916Z-hifm4hqw/preview-stalls.csv) 均为 300.082 到 300.135 ms。[复核结果](../../../outputs/edgevision-pocket/P2/B/20261224T080409.131916Z-hifm4hqw/audit.json) 显示每个窗口检测与预览都采到 9 帧，其中每次都能找到对应 9 条检测记录，按收帧时间归窗。26 秒处理 766 帧，29.46 FPS，跳过 15 个序号，错误关联 0。
- [两路池](../../../outputs/edgevision-pocket/P2/B/20261224T080409.131916Z-hifm4hqw/pool.csv) 各借出并归还 839 次，最大持有 1，未归还、重复尝试、未完成任务均为 0。预览消费者处理 759 帧，替换旧帧 80 次。检测槽忙丢弃 15 次。两路 C 侧分别复制 575,424,000 和 2,322,432,000 字节。预览消费线程只读样本做校验，未连接显示器或编码器。
- [P2-B-001](../debug/P2_DEBUG_LESSONS.md#p2-b-001) 记录了首轮覆盖缺口与早期重复归还计数缺陷。新版在调用 SDK 前检测重复尝试，逐帧核对 release_rc。

## 退出与重复启动

| [首次测试](../../../outputs/edgevision-pocket/P2/B/20261224T075545.578348Z-_uydt31j/lifecycle.tsv) | 预期 | 实际 | 判定 |
|---|---|---|---|
| [VIN 后注入失败](../../../outputs/edgevision-pocket/P2/B/20261224T075545.578348Z-_uydt31j/fail-vin/lifecycle.csv) | 退出 1，关闭已开资源 | VIN、相机、内存依次释放，退出 1 | 退出路径通过 |
| [SIGTERM](../../../outputs/edgevision-pocket/P2/B/20261224T075545.578348Z-_uydt31j/sigterm/lifecycle.csv) | 两路有效帧、归还平衡、退出 143 | 按序停止并退出 143，未取得帧 | 未覆盖在流归还 |
| [连续 10 轮](../../../outputs/edgevision-pocket/P2/B/20261224T075545.578348Z-_uydt31j/round-01/pool.csv) | 每轮 5 秒，两路非空且归还平衡 | 0/10，均未取得有效帧 | 未通过 |

故障发生在长测、三轮检测及阻塞测试完成后。[部署记录](../../../outputs/edgevision-pocket/P2/B/20261224T080346.152703Z-nnb6grn_/deployment.log) 和 [复跑日志](../../../outputs/edgevision-pocket/P2/B/20261224T080346.152703Z-nnb6grn_/failure.log) 显示测试版本已放入板端用户目录，但启动时检测预热无帧。独立 P0 探针也复现。详见 [P2-B-002](../debug/P2_DEBUG_LESSONS.md#p2-b-002)。

## 12 月 25 日重启后验收

按 [test_lifecycle.sh](../../scripts/p2/test_lifecycle.sh) 在全新目录独占相机，各批次独立计分。板端可执行文件 [SHA-256](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/after-reboot.log) 与 [首次部署](../../../outputs/edgevision-pocket/P2/B/20261224T080346.152703Z-nnb6grn_/deployment.log) 一致。首批目录由主机在前一天预建，实际测试时间以启动日志为准。

| 条件 | 常规启停 | 异常退出与复跑 |
|---|---:|---|
| [刚开机，服务未就绪](../../../outputs/edgevision-pocket/P2/B/20261224T081509.979840Z-9j4z5a8l/lifecycle.tsv) | 0/10 | VIN 注入通过，ISP 初始化 −10，未能发送 SIGTERM |
| [相机服务就绪并单独重启服务](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/lifecycle.tsv) | 2/10 | VIN 注入通过。[SIGTERM](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/sigterm/pool.csv) 时两路各 29 借 29 还，退出 143。常规第 3 轮起无帧 |
| [再重启服务，每项前等待 2 秒](../../../outputs/edgevision-pocket/P2/B/20261225T044539.118610Z-gf8moxtg/lifecycle.tsv) | 0/10 | 持续无帧，SIGTERM 虽退出 143 但没有有效图像。[最终检测预热失败](../../../outputs/edgevision-pocket/P2/B/20261225T044539.501712Z-x485_ylm/detect.log) |

独立 5 秒 [恢复试采](../../../outputs/edgevision-pocket/P2/B/20261225T044333.891325Z-4y8vz2tt/pool.csv) 两路各 149 帧。服务就绪批次的 [前两轮合计](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/audit-lifecycle.json) 每路 298 借 298 还，重复归还、未归还与待处理均为 0。后续 8 轮零借零还不能算通过。[开流时驱动统计](../../../outputs/edgevision-pocket/P2/B/20261225T044539.118610Z-gf8moxtg/active-stats.log) 显示 VIN 2 帧，ISP 和 VSE 均为 0。两秒对照开始时系统已经处于故障状态，不能据此判断间隔对预防故障的效果。

**验收决定**　压力与有效在流退出有通过证据。持续无帧问题 [P2-B-002](../debug/P2_DEBUG_LESSONS.md#p2-b-002) 仍阻塞交付，开机就绪时序 [P2-B-003](../debug/P2_DEBUG_LESSONS.md#p2-b-003) 单列。维持 [P2 工单](../tasks/P2_MEDIA.md) 的 10 轮要求，停在 P2。
