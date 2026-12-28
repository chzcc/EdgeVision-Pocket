# RDK X5 相机与 BPU 人物检测

本目录在 X5 上原生运行。IMX415 使用 `-s 11`，VIN → ISP → VSE 输出 640×360 检测帧和 1280×720 预览帧。YOLO11n 在 BPU 核 0 上推理，Python 处理输入和检测框。相机采集、预热和计时由同一轮运行管理。

## 部署与构建

在主机的 `EdgeVision-Pocket` 目录执行。将 `sunrise@X5` 换成已配置的 SSH 目标。只上传本目录的脚本和源文件。

```bash
board=sunrise@X5
remote=$(ssh "$board" 'umask 077 && mktemp -d "$HOME/edgevision-p2-src.XXXXXXXX"')
scp scripts/p2/{build_source.sh,source.c,raw_nv12.h,detect.py,compare.py,run_live.sh,run_raw.sh,profile.sh,test_lifecycle.sh,audit_lifecycle.py,audit_capture.py,report_detect.py} "$board:$remote/"
echo "$remote"
ssh "$board"
```

下列命令在 X5 上执行。将 `src` 设为上一步打印的绝对路径。板上需要官方多媒体 SDK、示例 Makefile 及其已编译的公共和传感器对象文件、`aarch64-linux-gnu-gcc`、`make` 和相机及 BPU 设备访问权限。使用系统 Python 3.10 和 `-s -B`，避免用户目录里的 NumPy 覆盖板载版本。对照还需要 SciPy。

```bash
set -euo pipefail
umask 077
src="$HOME/edgevision-p2-src.XXXXXXXX"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -s -B -c 'import cv2, numpy, hbm_runtime, scipy; print(cv2.__version__, numpy.__version__)'
build=$(mktemp -d "$HOME/edgevision-p2-build.XXXXXXXX")
cd "$build"
cp "$src"/{detect.py,compare.py,run_live.sh,run_raw.sh,profile.sh,test_lifecycle.sh,audit_lifecycle.py,audit_capture.py,report_detect.py} .
PATH="/usr/bin:$PATH" bash "$src/build_source.sh" 2>&1 | tee build.log
test -x ./source
echo "$build"
```

每次构建用新目录。`build_source.sh` 从板载 `single_pipe_vin_isp_vse.c` 提取 VIN 和 ISP 初始化函数生成 `p2_vendor.inc`，用 `make -nB all` 取得 SDK 的编译和链接参数。编译使用 `-Wall -Werror -O3 -pthread -fopenmp`，链接时复用 SDK 对象文件。需有 GCC OpenMP 运行库。若缺少对象文件或示例函数布局改变，先核对板载 SDK 版本。

## 单图与相机复跑

当前机位使用 `bash "$build/run_raw.sh" 60`。它选择 IMX415 RAW10 → 四线程 CPU 转 NV12 → VSE，输出统一旋转 180°。要复现启停、压力或长测，在下列脚本运行前执行 `export P2_SOFT_ISP=1 OMP_WAIT_POLICY=PASSIVE`。不设置 P2_SOFT_ISP 时仍走原硬件 ISP，连续重开存在无帧风险。GBRG 与 [D-Robotics IMX415 驱动中的 GB 起始配置](https://github.com/D-Robotics/x5-libcam-sensor/blob/main/imx415/imx415_utility.c#L291-L293) 一致，尚未做实物色卡标定。

X5 开机后先执行 `systemctl is-active cam-service.service`。本机出现过 SSH 已连接而相机服务尚未启动的情况。等输出 active，确认相机空闲，再运行下列相机命令。若仍无帧，先从结果目录中的 capture.log、lifecycle.csv 和 pool.csv 判断卡在 ISP 初始化还是开流后的取帧。排障记录见 P2-B-002 和 P2-B-003。

复测资源释放时，在 X5 的空目录中运行以下命令。部署同一版本的 test_lifecycle.sh，预留约 90 秒独占相机。验证第 1 项失败注入、第 2 项 SIGTERM 和后续 10 个有效采集轮次。lifecycle.tsv 应记录 12 项通过。

```bash
umask 077
work=$(mktemp -d "$HOME/edgevision-p2-lifecycle.XXXXXXXX")
cd "$work"
bash "$src/test_lifecycle.sh" "$build/source"
python3 -B "$src/audit_lifecycle.py" "$work" >checked.json
```

每轮关闭时先归还帧并等待预览线程退出。hbn_vflow_pause 成功后等待 160 ms，再调用 hbn_vflow_stop。硬件 ISP 按 ISP→VSE、VIN→ISP 的顺序解绑，随后解除 camera 与 VIN 的连接。软件 ISP 只需解除相机连接，再停止独立 VSE。初始化中途失败时只清理已成功建立的连接。每个调用的返回码或 void 标记写入 lifecycle.csv。

测试脚本逐轮启动新进程，遇到失败即停止。轮间等待 1 秒，给 IMX415 留出重新上电的时间。若 attach_camera 返回 -217，按 HB_CAM_SENSOR_POWERON_FAIL 检查传感器初始化。board.log 记录开流前、预览启动后和退出后的中断及队列状态，以及每轮中断增量和 dmesg。checked.json 中的 first_frame_ms 从 flow_start 成功到分支首帧接收计时。首帧前短暂出现 -43 时，结合两路帧数和中断增量判断是否持续无帧。

现有 audit_capture.py 的关闭顺序检查要求 flow_stop 后直接关闭节点，新增解绑和 detach 会触发该检查。复核时用 audit_lifecycle.py 检查新顺序，并核对采集审计中的帧计数、配对与借还记录。

独立审计会读取每轮的 frames.csv、pool.csv、lifecycle.csv 和总表。检查 checked.json 中 ok 为 true，rounds_passed 为 10，两路有效帧非零且借还相等。原始失败批次也可以用同一命令复算。

在板端使用上一步的 `build` 路径。单图命令使用官方 `kite.jpg`，输出人物框及分段耗时。BPU 加载或运行失败时命令返回非零。

```bash
demo=/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11
/usr/bin/python3 -s -B "$build/detect.py" --image "$demo/kite.jpg"
bash "$build/run_live.sh"
```

相机运行前确认当前只有这一轮采集使用 IMX415。脚本可从任意目录启动，默认检测 60 秒。短测用 `bash "$build/run_live.sh" --seconds 5`，允许 1 至 595 整秒。以下命令依次运行三轮，遇到失败即停止。

```bash
for round in 1 2 3; do
    bash "$build/run_live.sh" --seconds 60 || break
done
```

每轮在 `$HOME/edgevision-p2.XXXXXXXX` 创建独立私有目录，打印实际路径。脚本用 `P2_SECONDS=65 P2_STALL_PREVIEW=0 ./source -s 11` 采集默认轮次，检测进程使用 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 和 `/usr/bin/python3 -s -B detect.py --live --seconds 60`。多出的 5 秒留给启动和预热。检测先推理 3 个不同帧，从预热后第一个新帧的接收时刻开始计时。启动等帧上限为每次 10 秒，计时期间连续 2 秒失流会使本轮失败。

正常退出或收到 HUP、INT、TERM 时，脚本等待子进程退出，清理 `latest.nv12` 和两支路的 6 张原始 NV12 快照。带框 JPG 和日志保留在板端。遇到异常先查 `capture.log` 和 `detect.log`。强制终止或断电可能留下原始帧。

## 预览阻塞与长时采集

在 X5 上选择一种模式，每次使用新的空目录。`profile.sh` 和 `source`、`detect.py` 放在同一构建目录。下例先做阻塞测试，切换到长时采集时将 `mode` 改为 `baseline`。

```bash
mode=stress
run=$(mktemp -d "$HOME/edgevision-p2-$mode.XXXXXXXX")
cd "$run"
echo "$run"
bash "$build/profile.sh" "$mode"
/usr/bin/python3 -s -B "$build/audit_capture.py" "$run" "$run"/round-*
/usr/bin/python3 -s -B "$build/report_detect.py" "$run"/round-*
```

- `stress` 采集 28 秒，预览线程分 10 次各阻塞 300 毫秒。相机进程启动后立即启动一轮 26 秒检测。用审计报告核对每次阻塞是否落在检测窗口内及期间的有效帧数。
- `baseline` 连续采集 600 秒，关闭阻塞注入。检测连续运行 3 轮，每轮预热后计时 60 秒。最后一轮结束后脚本等待相机采满 600 秒。

相机日志和原始 NV12 快照位于本轮根目录。`round-1` 等子目录通过 `latest.nv12 → ../latest.nv12` 读取同一采集槽，各自保存检测结果、JPG 和 `resources.csv`。原始证据及图像均保留在板端。脚本遇到子进程失败或收到 HUP、INT、TERM 时停止剩余进程并保留已有文件。

每轮约每秒采样一次。`uptime_s` 取 `/proc/uptime` 首列，`bpu0_ratio` 取 `/sys/devices/system/bpu/bpu0/ratio`。检测和采集进程的 `rss_kb` 取 `/proc/<pid>/status` 中的 `VmRSS`，`utime`、`stime` 取 `stat` 第 14、15 列的累计 CPU 时钟滴答。缺失值留空。资源记录包含预热和退出阶段，`report_detect.py` 分别汇总全轮和检测窗口。

## 结果与复核

| 文件 | 读法 |
| --- | --- |
| `detections.jsonl` | 每行一次推理。用 `seq` 对齐 `frames.csv` 中的 detection 支路，再核对 `frame_id`、`timestamp_raw` 和 `rx_ns`。 |
| `summary.json` | `status` 为 `complete` 或 `incomplete`。核对 `model_sha256`、`warmup_frames`、`window_start_ns` 和 `elapsed_seconds`。 |
| `first.jpg`、`middle.jpg`、`last.jpg`、`best.jpg` | 首帧、窗口过半后的首帧、尾帧及最高置信度帧。`samples` 记录各文件的序号。整轮无人框时 `best_score` 为 null，省略 `best.jpg`。 |
| `frames.csv`、`pool.csv`、`lifecycle.csv`、`pipeline.yaml`、`preview-stalls.csv` | 两路帧元数据、借还计数、资源生命周期、采集配置和预览阻塞记录。默认复跑关闭阻塞注入。 |

`rx_ns` 是采集端的 `CLOCK_MONOTONIC` 纳秒时间，`timestamp_raw` 保留 SDK 原值。`seq` 是检测支路采集序号，`frame_id` 是相机帧号。单槽通过共享锁保护拷贝，消费者跳过已处理序号。`skipped_sequences` 统计相邻推理序号间的缺口，可能来自覆盖或发布时的锁竞争。相机本身的缺号查看 `pool.csv` 中的 `missing`。

`persons` 中每项含 `class_id=0`、原图像素坐标 `xyxy=[左,上,右,下]` 和 `score`。空数组代表这一帧没有达到阈值的人物框。`person_frames` 按帧计数。`fps` 为计时内推理帧数除以窗口秒数，包含空结果帧。完整轮次按 60 秒计，建议每轮至少 15 FPS。失败轮次的时间只覆盖已记录帧。

`timing_ms` 分为预处理 `preprocess`、同步运行 `bpu`、取出返回张量 `readback` 和后处理 `postprocess`。HBM 的 `run()` 已包含内部读回，单独的 `readback` 只测 Python 字典取值和数组视图。实时汇总用 NumPy 计算 P50、P95、P99。同图对照采用最近秩分位数。计时不含等帧、单槽拷贝、写日志和保存 JPG。

对于 `run_live.sh`，将 `run` 设为本轮实际目录，使用板端日志复核采集、借还和检测帧关联。

```bash
run="$HOME/edgevision-p2.XXXXXXXX"
/usr/bin/python3 -s -B "$build/audit_capture.py" "$run" "$run"
```

## 固定模型及官方依赖

板端记录使用 OpenCV 4.10.0、NumPy 1.26.4、DNN 1.24.5、HBRT 3.15.55.0，模型构建器 1.24.3。以下命令在 X5 校验模型、依赖和对照图的 SHA-256。官方多媒体示例也列入校验，以便追踪采集构建。

```bash
cd /app/pydev_demo
sha256sum -c - <<'SHA256'
1cbe63d90aecaf094349b8ec3199a000c7041ed7a62b5aee163673d3047024c4  02_detection_sample/02_ultralytics_yolo11/yolo11n_detect_bayese_640x640_nv12.bin
a5e456453b7856e557f411e61cf2426cb4b63810768192b38f9d818a270c17f3  02_detection_sample/02_ultralytics_yolo11/ultralytics_yolo11.py
cd58f1df0794437c87cc1ddc8b574b78d5c075f4309f999189ce95caba493f3c  utils/preprocess_utils.py
1ddec55f97e158157ce56d39b81e931cdaa8a4bbaf6891a900c25b371e9cd2cb  utils/postprocess_utils.py
a8e304fd71414f85a98275d8e9de9a18f10f4e6b02a5aabf984b44f0aeb73121  utils/common_utils.py
0bc868732f8cc3f4ca7b8840658981a1d958f96017cf7d0f251b9b730474f3fc  utils/draw_utils.py
87410f52f79cc256c3949b48a3548632c07c8e9943468ef8caa6250f6643be8e  02_detection_sample/02_ultralytics_yolo11/kite.jpg
89e7b49868f13b01877cab869a16a51a8ea2ce9af97ecf7d07900e2209ef38ef  05_open_instance_seg_sample/01_yolo_world/dog.jpeg
53c9f26d927b507fb3b9b68005fd8dd3ba329a0528f9c1f51acbde55e9525462  01_classification_sample/02_mobilenetv2/zebra_cls.jpg
5e9ea4c888bc307c7eaa5d10bd0d8bc5cd8e2739c73502015ff50fe048d99a89  /app/multimedia_samples/sample_pipeline/single_pipe_vin_isp_vse/single_pipe_vin_isp_vse.c
SHA256
```

模型元数据的 `images` 输入为 NV12，逻辑形状 `[1,3,640,640]`。运行时传入连续 uint8 `[1,960,640,1]`，前 640 行是 Y，后 320 行是交错 UV。单图以双线性插值等比缩放，尺寸向下取整，居中补 BGR 127，再将 I420 转为 NV12。相机帧直接补边，上下各 140 行 Y 取 125，UV 上下各 70 行取 128。

| 步长 | 分类输出 | 框回归输出 |
| --- | --- | --- |
| 8 | `output0` [1,80,80,80] | `480` [1,80,80,64] |
| 16 | `494` [1,40,40,80] | `502` [1,40,40,64] |
| 32 | `516` [1,20,20,80] | `524` [1,20,20,64] |

六路输出均为未量化的 NHWC float32。每个位置取 80 类中得分最高的类别，保留 person 且 sigmoid 置信度 ≥ 0.35 的候选。四边分别用 16 个分布区间的 softmax 期望解码。按分数降序执行 NMS，IoU ≥ 0.45 时抑制重叠框，最后还原并裁剪到原图范围。

## 复做同图对照

在板端新建空目录。脚本读取板载官方模型和示例，两条路径各自处理相同的 BGR 字节。官方示例初始化时把 NMS 设为置信度阈值，`compare.py` 显式将双方 NMS 设为 0.45。

```bash
umask 077
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
comparison=$(mktemp -d "$HOME/edgevision-p2-compare.XXXXXXXX")
cd "$comparison"
/usr/bin/python3 -s -B "$build/compare.py" 2>&1 | tee compare.log
cat compare-summary.json
```

`compare.csv` 记录原图和 BGR 哈希、变换参数、两侧人物框、分数距阈值的差值及配对差异。检查 `failed_sample_ids`、`unmatched_reference`、`unmatched_custom` 和 `score_minus_threshold` 可定位边界分歧。通过条件为 30 张独立字节输入、至少一个参考人物框、全部人物框一一配对且 IoU ≥ 0.98。基线记录为 64 对框，最低 IoU 1.0。复做时核对 `compare-summary.json` 中的模型、源文件哈希及 `negative_candidates_unavailable`。

样本由 `kite.jpg` 的 22 个视图、6 张纯色图和 2 张板载负例候选组成。缺少候选图时脚本以纯色图补足，须另记输入变化。该对照衡量两套实现的一致性，样本缺少人工标注，无法据此估计真实场景的精度、召回率或跨场景表现。实时链路保留 SDK 数据拷贝和单槽快照，实时结果只反映实际推理过的帧。
