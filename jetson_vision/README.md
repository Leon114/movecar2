# Jetson 视觉识别

从本项目已验证的电脑视觉客户端迁移，当前入口使用 **MaixCAM Pro 采集 → USB 网络 → Jetson 识别 → USB 坐标回传 MaixCAM Pro**。

实机 NCM 地址：MaixCAM `10.184.132.1`，Jetson `10.184.132.100`；备用 RNDIS 相机地址 `10.184.133.1`。默认使用 USB，不依赖电脑热点传图。电脑热点目前仅用于远程管理 Jetson。

2026-11-29 帧率优化：相机应用 1.0.3 支持 JPEG 和原始 NV21。USB 默认使用未压缩 NV21、Jetson OpenCV 2 线程，省去相机 JPEG 编码和 Jetson JPEG 解码；320×240、原 HSV 阈值、面积门限和色环算法保持。每帧仍回传结果并等待相机 ACK，不通过跳帧增加显示帧率。头部 `jpeg_bytes` 是兼容旧协议保留的字段名，在 NV21 模式代表原始数据长度（320×240 时为115200字节）。

相机升级源文件在 `maixcam_app`，设备旧版本备份在 `/root/maixcam_vision_backup_20261129_fps`。旧客户端不指定传输格式时仍使用 JPEG；Jetson 图形窗口针对已知 USB 地址选择 NV21，其他地址选择 JPEG。无界面入口可增加 `--wire-format jpeg --threads 1` 回到原参数。

在 Jetson 桌面打开“Jetson 视觉识别”，先在 MaixCAM 屏幕启动“电脑协同视觉”应用，再在窗口填写当前相机 IP，点击“开始识别”。本机 IP 可留空，停止按钮释放采集会话。相机默认端口为 9100，原相机应用和传输协议不变。

识别模式包括绿色物料、红绿蓝物料、三个色环定位、红绿蓝物料加色环。显示同帧坐标、FPS 和 Jetson 收到相机 ACK 的往返周期（等待图像、解码、识别、坐标回传及 ACK 返回；不包含曝光和已有缓存帧龄）。色环需同时检出三个圆，按左、中、右排序；原算法不判断色环颜色。默认只保存最近三次汇总，不保存样张或逐帧历史。

程序目录 `/home/nvidia/vision_project`，启动命令 `~/vision_project/launch.sh`。默认不开启开机自动识别，桌面窗口提供开始/停止开关。

## 不接显示器运行

相机保持在“电脑协同视觉”的 WAITING/运行界面，不切换到其他相机应用。在 Jetson 上执行 `~/vision_project/run_usb_headless.sh`，不需要 DISPLAY、HDMI、桌面窗口或电脑热点传图。停止时在另一终端执行 `~/vision_project/stop_usb_headless.sh`，会在当前帧回传和 ACK 完成后退出。默认持续识别绿色物料；增加 `--mode colors_circles` 可运行三色加色环。

无界面运行默认不输出逐帧日志、不保存历史画面，仅在正常停止后覆盖 `maixcam_pc/results_usb_live/results.json` 汇总文件。切换到桌面识别前先停止无界面程序，避免两个客户端争用相机。这里只提供运行入口，尚未设置开机自启或 H7 命令控制；相机应用退出或 USB 断线后需重新启动会话。

JetPack 4 的 Python 3.6 兼容代码位于 `maixcam_pc`，原检测算法位于 `maixcam_upstream_test/TransportCAR_OSS_1.0.py`，SHA256 为 `5aacbed3906bd8e5ef455ea9f940ce85425fa2a3872f0fd8fbec9dd7d5499976`。来源和许可证见同目录 `source.json`、`LICENSE.upstream.txt`，作者为西安理工大学工程训练中心开源团队，许可 CC BY-NC-SA 4.0。

系统 OpenCV 4.1.1 不支持原色环算法使用的 `HOUGH_GRADIENT_ALT`。项目私有目录 `maixcam_pc/.packages` 使用 ARM64 OpenCV 4.5.5.64 与 NumPy 1.19.5，系统库保留。画面由 Tk 显示，OpenCV 不创建窗口；最新帧缓存在 `/dev/shm`，使用文件锁保护 ARM64 进程间访问。

`selftest.py --gui` 使用生成的红绿蓝测试图验证算法、完整软件收发、跨进程预览、停止开关和历史记录上限。色环排序使用注入的候选圆验证。它不代表实拍准确率、物理串口验证或真实无线延迟。

本部署不自动连接 STM32，不运行原开源车控状态机。已有的 MaixCAM 串口转发需按之前的接线和应用设置单独启用。
