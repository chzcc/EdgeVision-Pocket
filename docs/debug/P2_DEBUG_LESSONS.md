# P2　双路采集与 BPU 推理排障记录

以下记录限内部复核。运行编号见各证据链接。

## P2-A-001

**[BUG] 释放接口返回 void**　首次板端构建在 `source.c` 第 223–225、227 行报 `invalid use of void expression`。三个节点的 `hbn_vnode_close` 和流的 `hbn_vflow_destroy` 被当作整数状态传给审计函数，导致编译失败。[首次构建第 5–16 行](../../../outputs/edgevision-pocket/P2/A/20261224T022006.326928Z-_eb_utek/build.log#L5)

**修复与复测**　独立调用释放接口，返回后在 `rc` 列写 `void`。这只表示调用已返回。相同板端工具链重新构建退出码为 0。复测按实际返回类型检查日志，并用借还计数核对缓冲归还。[重建日志](../../../outputs/edgevision-pocket/P2/A/20261224T075535.926644Z-m5r8pek1/build.log) · [释放记录第 26–32 行](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/lifecycle.csv#L26)

## P2-A-002

**[BUG] 未用通道设置失败**　VSE 通道 0、1 的输出属性及缓冲池配置成功。给未用通道 2 提交全零属性时，`hbn_vnode_set_ochn_attr` 返回 −10。采集在启动前退出，已打开的节点进入释放流程。[首次初始化第 13–23 行](../../../outputs/edgevision-pocket/P2/A/20261224T022007.491058Z-mzsgup6d/lifecycle.csv#L13)

**修复与复测**　仅配置检测路 0（640×360）和预览路 1（1280×720）。5 秒复测两路各收到 149 帧，借出与归还各 149 次，缺号和未归还均为 0。后续启停复核保留每路配置返回码和借还计数。[双路初始化](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/lifecycle.csv) · [缓冲池统计](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/pool.csv)

## P2-A-003

**[?] 启动取帧返回 −43**　短测日志开头两路各报一次 `getframe rc=-43`，每路错误总数均为 1，随后均从帧号 0 开始连续收帧。流程正常退出。当前记录缺少失败调用的时间和耗时，−43 的含义待核实。[采集日志第 1–9 行](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/source.log#L1) · [逐帧记录](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/frames.csv) · [错误计数](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/pool.csv)

**区分实验**　核对本版 SDK 的错误码定义。重复启停时记录 `flow_start`、每次取帧起止时刻、返回码和首帧时刻。对照 40 ms 与更长等待窗口，区分首帧就绪前的等待超时和运行中重复失败。

**复测**　新版 [取帧日志](../../../outputs/edgevision-pocket/P2/B/20261224T080409.131916Z-hifm4hqw/capture.log) 显示两次 −43 均在本路取得第一帧之前，acquired=0，分别等待 41.047、40.689 ms，接近 40 ms 等待配置。之后两路各 839 帧且无缺号。当前可定位为启动窗口的取帧失败，未核实 SDK 对错误码的完整定义。

## P2-A-004

**[BUG] 再次启动时相机挂载返回 −217，原因待定位**　69 秒压力运行正常结束。约 12 秒后再次启动，传感器探测、两个输出池和两条节点绑定都成功，首个失败点是 [attach_camera](../../../outputs/edgevision-pocket/P2/A/20261224T075543.568646Z-vt8i5um4/lifecycle.csv)。内核在启动后约 382.57 秒记录 `camera_init_result cmd: falied wake` 和 `release client NULL`。没有启动检测进程，计入一次启动失败。

**复测**　未重启、未修改配置，约 31 秒后同一二进制重新挂载成功。[驱动日志](../../../outputs/edgevision-pocket/P2/A/20261224T075543.568646Z-vt8i5um4/driver.log) 可对照前一次释放、失败和下一次成功。当前证据无法区分传感器通信瞬态与 SDK 初始化时序。若复现，保留同一单调时间段的相机库与 I²C 日志，关联失败前停流间隔。不能据一次重试推导固定冷却时间。

## P2-B-001

**[NOTE] 第十次阻塞缺少完整推理窗口**　[首次审计](../../../outputs/edgevision-pocket/P2/B/20261224T075545.209353Z-j2pu9lua/audit.json) 显示采集路在 10 次阻塞期间各取得 9 帧，检测进程的最后一个计数是 `null`。69 秒源流按十一等分安排阻塞，最后一次跨过 60 秒检测窗口末尾。保留原始结果，另用 [profile.sh](../../scripts/p2/profile.sh) 的 stress 配置把 10 次阻塞放入完整观测区间。

**[BUG] 初版统计中的重复归还字段固定为零**　[初版](../../../outputs/edgevision-pocket/P2/A/20261224T075626.959166Z-8swc183b/source.c) 可核对实际借还和每帧释放结果，但该字段缺少独立计数。验收版使用 [FrameLease](../../scripts/p2/source.c) 保存活动状态，第二次归还请求计数并在调用 SDK 前失败。重复归还指标只使用新版启停和压力测试。

**复测**　[完整压力窗口](../../../outputs/edgevision-pocket/P2/B/20261224T080409.131916Z-hifm4hqw/audit.json) 覆盖所有 10 次阻塞，每个窗口各有 9 帧被检测处理，序号和源帧记录一致，两路均借还 839 次。新版池的重复尝试计数均为零。

## P2-B-002

**[BUG] 相机开流成功，VSE 两路持续无帧**　[首轮启停表](../../../outputs/edgevision-pocket/P2/B/20261224T075545.578348Z-_uydt31j/lifecycle.tsv) 中 VIN 初始化后注入失败按预期退出。随后 SIGTERM 收到 143，但没有拿到有效图像，十次正常启停也全部无帧。正常轮每路 58 次取帧错误。[检测预热失败](../../../outputs/edgevision-pocket/P2/B/20261224T080346.152703Z-nnb6grn_/failure.log) 是下游表现。注入与无帧先后发生，尚不能证明因果关系。

**定位**　[独立采集](../../../outputs/edgevision-pocket/P2/B/20261224T081116.852341Z-nph8s9w0/pool.csv) 不运行模型也复现。开流 3 秒读取 [DDR 模式统计](../../../outputs/edgevision-pocket/P2/B/20261224T081159.987725Z-lzefnm8b/stats.log)，VIN 输出累计 2，ISP 与 VSE 输出 0，VIN 池 2 个 USED、1 个 PRO。临时改用 [VIN 直连 ISP](../../../outputs/edgevision-pocket/P2/B/20261224T081159.987725Z-lzefnm8b/alt-stats.log) 后仍然没有 VSE 输出。部署保留原配置。没有把持续 −43 归为普通启动等待，也没有把零借零还判作通过。

**排查顺序**　先核对 flow_start 和第一张有效图像，再查看 /sys/class/vps/flow 下的 fps_stats、fmgr_stats 和 path_stat，最后查模型。首帧前一次等待与持续取不到图像要分开计数。

**对照**　同一故障现场复跑此前已验证的 [P0 单路 ISP 探针](../../../outputs/edgevision-pocket/P2/B/20261224T081331.941806Z-a3_ipd4l/isp-only.log)，不用 VSE 和 BPU，首帧等待 3 秒后仍为 `getframe[0]=-43`。样例进程退出码是 0。验收需要检查有效帧和逐帧归还结果，不能只看 shell 返回值。

**2026-12-25 重启后复现**　相机服务就绪，同一版二进制先完成了 149 帧双路试采。随后 [第二组复测](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/lifecycle.tsv) 的 SIGTERM 跑出两路各 29 帧，常规第 1、2 轮各 149 帧且全部归还。第 2 轮退出到第 3 轮开始探测相隔 227 ms，第 3 至 10 轮持续无帧。[服务状态](../../../outputs/edgevision-pocket/P2/B/20261225T044356.166709Z-bl03hkn4/service-after.log) 显示仍为 active，PID 4504 未变化。

**间隔对照**　再次单独重启相机服务，在每项测试前等待 2 秒。无帧在这一批启动时已经存在。[开流采样](../../../outputs/edgevision-pocket/P2/B/20261225T044539.118610Z-gf8moxtg/active-stats.log) 再次看到 VIN 输出 2 帧、ISP 和 VSE 均为 0，VIN 池 1 个 PRO、2 个 USED。只能确认该措施没有恢复已出现的故障，不能据此判断从健康状态开始拉长间隔能否预防故障。尚未区分驱动、ISP 状态及应用关闭顺序。下次应对照同一进程保持管线与反复销毁重建，比较首个失败轮次前后的 ISP 中断增量和缓冲队列。

## P2-B-003

**[BUG] SSH 已可登录，ISP 尚未就绪**　2026-12-25 [启动记录](../../../outputs/edgevision-pocket/P2/B/20261224T081509.979840Z-9j4z5a8l/after-reboot.log) 显示 X5 启动时间 12:41:38。开机第 36 秒运行同版程序，VIN 初始化成功，但 [常规第 1 轮](../../../outputs/edgevision-pocket/P2/B/20261224T081509.979840Z-9j4z5a8l/round-01/lifecycle.csv) 及其他 9 轮均在 isp_init 返回 −10。第 56 秒的 [独立复跑](../../../outputs/edgevision-pocket/P2/B/20261224T081510.332746Z-pf7jer2s/lifecycle.csv) 也失败。[内核](../../../outputs/edgevision-pocket/P2/B/20261224T081509.979840Z-9j4z5a8l/boot-driver.log) 同时记录 isp_set_state 返回 −22。该故障发生于开流前，与前一天开流后的持续 −43 分开记录。

**区分与恢复**　[服务日志](../../../outputs/edgevision-pocket/P2/B/20261225T044333.891325Z-4y8vz2tt/recovery.log) 显示 cam-service 在 12:42:47 才首次启动，比系统启动晚约 69 秒。检查时它已 active。单独重启该服务后，5 秒内两路各收到 149 帧。此次同时改变了等待时间和服务进程，无法断定手动重启是必要条件。以后先检查 `systemctl is-active cam-service.service`，再用两路非零有效帧判定就绪。勿把一次启动耗时写成固定等待值。未改开机配置。

## P2-B-004

**[BUG] 暂停并等待 160 ms 仍不能恢复硬件 ISP**　[服务就绪记录](../../../outputs/edgevision-pocket/P2/B/20261225T045247.807961Z-wk5jnig8/after-reboot.log) 表明开机后约 75 秒服务才变成 active。重启后 [SIGTERM](../../../outputs/edgevision-pocket/P2/B/20261225T045247.807961Z-wk5jnig8/sigterm/lifecycle.csv) 测得暂停到停流调用间隔 160.17 ms。异常退出两路各归还 29 帧，后续正常轮仍 0/10。[队列](../../../outputs/edgevision-pocket/P2/B/20261225T045247.807961Z-wk5jnig8/stall.log) 再次显示 VIN 2、ISP 0、VSE 0。[指定 ISP 上下文 1](../../../outputs/edgevision-pocket/P2/B/20261225T045606.594544Z-98_f7g_p/stats.log) 也未恢复。板载 [错误码定义](../../../outputs/edgevision-pocket/P2/B/20261225T044946.225192Z-onrp1bc1/headers.log) 将 43 定义为 HBN_STATUS_NODE_DEQUE_ERROR，单靠该值无法确认底层原因。

**[NOTE] 备用链路**　[VIN 独立取流](../../../outputs/edgevision-pocket/P2/B/20261225T045725.691794Z-zj14n6xu/probe.log) 连续 150 帧。绕过硬件 ISP 进行 RAW10 转换，VSE 输出仍使用实际 SDK 缓冲。串行版 5 秒只得到 [100 帧](../../../outputs/edgevision-pocket/P2/B/20261225T045946.913954Z-fdaupiar/pool.csv)，缺号 49。改用四线程分行并启用 O3 后 [149 帧](../../../outputs/edgevision-pocket/P2/B/20261225T050018.508663Z-ksf77anc/pool.csv)，缺号 0。两项优化一起生效，未单独归因。详见 [备用链路评审](../reviews/P2_RECOVERY_REVIEW.md)。原 P2-B-002 仍未关闭。

## P2-A-005

**[BUG] 两路画面同时倒置**　用户查看本机样张后确认应旋转 180°。原先仅比较预览和检测的相对方向，无法发现共同倒置。修正在 [RAW 转换](../../scripts/p2/raw_nv12.h) 内完成，VSE 两支路及推理共享同一坐标方向。[坐标检查](../../../outputs/edgevision-pocket/P2/B/20261225T050049.086658Z-yv65qxui/rotation-check.log) 覆盖 1280 和 1344 步幅，板端 [短测配置](../../../outputs/edgevision-pocket/P2/B/20261225T051415.016735Z-_gdprfo_/pipeline.yaml) 标明旋转角度。原长测归档保留倒置版本标识，实拍样图限本机。

## P2-C-001

**[BUG] NumPy ABI 冲突**　默认解释器优先加载用户目录的 NumPy 2.2.6。按 NumPy 1.x 编译的 SDK 扩展导入时出现 `_ARRAY_API not found` 和 `numpy.core.multiarray failed to import`。[导入错误第 53–66 行](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/sdk.log#L53)

**修复与复测**　使用 `/usr/bin/python3 -s` 跳过用户目录，加载 NumPy 1.26.4 并保留系统安装的 `hbm_runtime`。对照组 `-S` 跳过整个 site 初始化，找不到该模块。复测参考推理退出码为 0。启动时核对解释器、NumPy 版本和模块路径。[解释器对照第 1–16 行](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/python-probes.log#L1) · [参考推理](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/reference-bpu.log)

## P2-C-002

**[BUG] 打印官方预处理结果失败**　诊断脚本在第 8 行直接读取外层字典值的 `shape`，触发 `AttributeError`。官方预处理按模型名、输入名两层组织张量。切换解释器后仍能复现该打印错误。[异常第 118–123 行](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/reference-ok.log#L118) · [官方接口第 120–138 行](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/ultralytics_yolo11.py#L120)

**修复与复测**　检查形状时先取 `inputs[model_name][input_name]`，推理时向 `forward` 传入完整字典。参考探针完成推理并输出 4 个人物框。30 个回归输入中，官方和自研结果的 64 个人物框全部配对，最小 IoU 为 1.0。[参考输出](../../../outputs/edgevision-pocket/P2/C/20261224T021710.329639Z-eu5e4blf/reference-bpu.log) · [同图核对摘要](../../../outputs/edgevision-pocket/P2/C/20261224T022007.116162Z-r_6i8ih0/compare-summary.json)

[返回索引](INDEX.md)
