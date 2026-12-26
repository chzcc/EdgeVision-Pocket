# 资料索引与复用边界

> 本地资料按工作区相对路径链接。型号以实物为准，接口以安装镜像和 SDK 版本为准。

## 先飞硬件与协议

- [云台相机套装用户手册 XF(A5) V1.0](<../../先飞云台/云台相机套装用户手册-XF(A5)V1.0.pdf>)。印刷页 1–2 对照云台，页 4 核实镜头，页 17–18 核实模式，页 22–24 对照安装结构。图中不同选配不能证明实际订购型号。
- [套装规格表](../../先飞云台/云台相机套装规格表.pdf)与[先飞产品页](https://www.allxianfei.com/gimbal-camera-set.html)。C-20T 为三轴，C-20D 有两种两轴布局。标称范围不作为本机的软限位。
- [先飞私有协议 XF(A5) V1.0.4](<../../先飞云台/云台私有协议-XF(A5)V1.0.4.pdf>)。印刷页 1–8 为通信、状态和 CRC，页 9–10 为坐标，页 22–24 为数据包示例。对照[离线样例校验](../../outputs/edgevision-xf-plan/protocol-examples.log)。
- 先看[硬件与环境表](ENV_REPORT.md)中链接的原始样本。旧方案中双轴为先前假设，本版不把该假设当验收依据。

## X5 原厂参考

- [RDK 40Pin 串口说明](https://developer.d-robotics.cc/rdk_x_doc/Basic_Application/01_40pin_user_sample/uart)。本机接线、设备节点及独占条件见[环境登记](ENV_REPORT.md)。

- [X5 多媒体 sample_pipeline](https://developer.d-robotics.cc/sdk_doc/versions/latest/samples/sample_pipeline.html)。从单路 VIN、ISP、VSE 入手，分别查看 VPU 编码与 BPU 推理样例。分类例程只用于验证通路。
- [X5 Model Zoo 指南](https://github.com/D-Robotics/model_zoo_doc/blob/main/docs/rdk_x5_guide.md)与[姿态估计示例](https://developer.d-robotics.cc/rdk_x_doc/en/Basic_Application/pydev_demo_sample/RDK_X5/pose_sample)。先复核输入预处理、输出坐标和模型版本，再替换实现。
- [ISP AFM 统计接口](https://developer.d-robotics.cc/x5_sdk_doc_v2.0.0/multimedia_development/14-ISP_AF_zh_CN.html)。15×15 统计数据可用于评价清晰度。可读取统计不代表镜片能电动移动。
- [DJI 智能跟随交互说明](https://support.dji.com/help/content?customId=zh-cn03400006830&documentType=artical&lang=zh-CN&paperDocType=paper&re=CN&spaceId=17)仅作拍摄操作参考。项目验收使用本机输入与实测成片。

## EdgeVision-RK 已有工程

- [FrameBuffer](../../EdgeVision-RK/src/common/frame_buffer.hpp)与[有界队列](../../EdgeVision-RK/src/common/bounded_queue.hpp)用于理解帧生命周期。队列停止后仍可能排空，撤销运动不能等队列排完。
- [ByteTracker](../../EdgeVision-RK/src/tracking/byte_tracker.cpp)与[跟踪用例](../../EdgeVision-RK/tests/test_tracker.cpp)用于验证交叉与跳帧。原预测按更新次数推进，需要单独验证不等间隔输入。
- [M5 长稳汇总](../../outputs/edgevision-m5-part-c/soak-12h-summary.md)与[M6 原始扫频表](../../outputs/edgevision-m6-part-c/4/frequency-sweep.csv)用于参考实验方法。旧平台的吞吐、延迟和量化数据不作为 X5 结果。

[返回路线图](ROADMAP.md)
