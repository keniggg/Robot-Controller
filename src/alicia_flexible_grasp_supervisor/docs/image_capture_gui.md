# 上位机图像采集

在当前部署工作树 `.worktrees/protocol-v3-upgrade` 的上位机中，打开“图像采集”标签页。
此页只订阅上位机现有 RGB 话题，不打开独立相机管线，不发布机械臂命令。
普通 GUI 与加载同一个 MainWindow 的模式选择 GUI 均包含此页。

1. 在“物体名称”中输入名称，例如“杯子”。支持中文和空格，首尾空白会去掉。
2. 等待实时 RGB 彩色画面，点击“采集图像”。
3. 首次保存时自动创建 `/home/zhuyupei/alicia_ws_full/杯子`，依次保存
   `001.png`、`002.png`、`003.png`。PNG 保留原始分辨率和像素，不包含预览缩放或检测叠加。
4. 输入新的物体名称，例如“纸盒”，页面数量立即切换为该目录的数量；
   若是全新目录，首次采集从 `001.png` 开始。
5. 切回已有名称或重新启动上位机时，扫描已有编号并继续保存，不覆盖原图。
   数量表示该目录现有编号 PNG 文件的实际数量；存在编号缺口时，从最大编号之后继续。
   超过 999 张后使用 `1000.png` 等名称。

示例：

```text
/home/zhuyupei/alicia_ws_full/
├── 杯子/
│   ├── 001.png
│   └── 002.png
└── 纸盒/
    └── 001.png
```

界面同时显示当前保存目录、采集数量、下一张文件名和保存成功/失败信息。
未输入有效名称、尚未收到图像、图像流超时或正在保存时，采集按钮不可用。
名称不能是 `.`、`..`，不能包含 `/`、`\` 或控制字符。
保存出错时数量不增加，修复存储问题后可以重试；不改写到其他根目录。

写盘使用一个后台 worker，每次只允许一张在途图像，按钮在完成后恢复。
写盘期间可以修改名称，但已经点击的那张仍保存到点击当时的目录；
完成回调不会把旧物体的数量显示到新物体名下。
临时文件写完并同步后才以最终名称发布，重名时继续编号。

只有页面可见时才订阅 RGB，不订阅深度话题。隐藏页面后注销订阅并清空缓存，
重新进入页面时必须收到新帧；预览仅保留最新消息，避免逐帧信号堆积。
超过默认两秒没有新图像时，保留画面供查看并禁止采集，显示图像流超时。

配置位于 `config/gui_config.yaml`：

```yaml
gui:
  image_capture_root: "/home/zhuyupei/alicia_ws_full"
  image_capture_max_frame_age_sec: 2.0
```

RGB 话题复用 `/gui/camera_topic`，预览刷新率复用 `/gui/camera_display_hz`
（本页最高 30 Hz）。此功能新增的 RGB 图片保存在上述专用根目录，
不改变已有独立 RGB-D 场景、ROS 日志或实验记录的保存位置。
Python 源码由现有 `devel/lib/alicia_flexible_grasp_supervisor/main_gui.py`
wrapper 加载，无需为此次界面修改重建机械臂驱动。

仅启动 RGB-D 相机和上位机时，可以使用专用入口：

```bash
source devel/setup.bash
roslaunch alicia_flexible_grasp_supervisor image_capture.launch
```

该入口只声明 `supervisor_camera` 和 `alicia_supervisor_gui` 两个节点，
自动打开“图像采集”页，不加载机械臂驱动、MoveIt、感知或抓取节点。
运行前需按实验存储约定绑定本次 SSD 日志环境；本次实际运行使用项目内
`.runtime/start_image_capture_only_20261110.py`，会核验 SSD 身份、可写性、
剩余空间及本地保留策略，记录实例和源码来源，并在存储身份失效时停止其拥有的进程。

## 2026-11-10 离线验证

- 新增保存逻辑 8 项、实际 Qt 页面与 ROS Image 消息交接 7 项、整体界面布局 5 项通过。
  覆盖原分辨率及 RGB 颜色读回、新名称重置、旧目录续号、中文名称、编号缺口、
  1000 张编号、并发不覆盖、非法名称、写入失败、切名时的在途保存、超时和页面订阅生命周期。
- 相关已有界面 10 个测试文件最终共 144 项通过；加上上述 20 项，共 164 项通过。
  所有测试输入均为离线数据或模拟 ROS 端点，没有连接真实设备。
- 相关回归启动前实际可用 CPU affinity 为 12，CPU 配额无限制，可用内存约 10.83 GiB，
  load average 约 0.35/0.60/0.58，I/O pressure avg10 为 0；采用最多 8 个 worker，
  每文件独立临时目录、ROS 目录、网络隔离守卫与 JUnit 清单。
  首轮 10 文件耗时 1.492 秒，9 文件的 83 项通过，1 文件在导入时遇到依赖不兼容。
- 该文件使用用户目录 NumPy 1.24 与系统 SciPy 1.3.3 时，导入报
  `numpy has no attribute typeDict`。仅对其复验进程设置 `PYTHONNOUSERSITE=1`，
  使用系统 NumPy 1.17.4 / SciPy 1.3.3 后，61 项全部通过，实测进程耗时 1.12 秒。
  未修改系统包、生产依赖或控制逻辑。逐文件 JUnit 数量与唯一用例核对无重复，
  首轮冻结源码 SHA256 前后相同；各进程峰值 RSS 最高 181068 KiB。
- 使用合成 RGB 色条生成了整个上位机的离线界面预览，确认新增标签页、中文名称、
  计数及保存路径显示正常；1120×720 最小窗口下十个标签均可见。
  这不代表真实相机已连接或已完成实机采集验收。
- 本次未启动 ROS 节点、相机、机械臂或实际桌面上位机。实际使用需在相机正常发布 RGB
  后打开更新的上位机，进入“图像采集”页操作。

相关测试：`tests/test_image_capture_store.py`、`tests/test_image_capture_widget.py`、
`tests/test_gui_layout_contract.py`。详细临时验证资料位于
`/tmp/alicia-image-capture-validation`；这里记录可长期阅读的问题和验证摘要。

## 2026-11-10 用户要求后的实际启动

用户明确要求启动上位机、RGB-D 和图像采集模块，机械臂不使能。
已在实际 X11 桌面启动上述两个节点和 ROS 核心，
`/supervisor_camera` PID 130915，`/alicia_supervisor_gui` PID 130918。
本轮为相机与界面启动，没有执行冷启动检查。
新增自动打开采集页后，6 项界面布局测试通过。

最初 USB 未连接，真实相机启动报 `No device connected`，RGB/深度计数均为零；
节点保持等待，没有切换模拟画面。用户随后接入相机，系统识别到
USB `8086:0b5b` RealSense D405。3.111 秒观察中收到 62 帧 RGB 和 62 帧深度，
实测约 19.90/20.17 Hz，均为 653×489 校正画布，编码分别为 `bgr8` 和 `16UC1`。
真实桌面截图确认“图像采集”标签页已显示现场 RGB。
校验时仅有相机、GUI、rosout 三个常驻 ROS 节点，
没有机械臂驱动或运动服务；前后两段观察均没有收到 `/demonstration` 或 `/joint_commands` 消息。
没有查询机械臂温度，没有发布使能、失能或运动命令。

两秒负载采样中，相机 CPU 48.4%、RSS 195.70 MiB，
GUI CPU 19.5%、RSS 248.06 MiB；这里的 CPU 100% 对应一个逻辑核。
采集页始终使用本轮确认的 `/home/zhuyupei/alicia_ws_full` 根目录。
实际桌面截图还观察到用户已在“纸盒”目录保存编号图片；助手未点击采集按钮。

本轮日志及逐次验收回执：
`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/image_capture_only_20261111T025200Z_5978f5`。
目录中的 `invocation.json` 绑定 SSD UUID、源配置及源码 SHA256；
`initial_acceptance.json`、`connected_camera_acceptance.json`、`final_acceptance.json`
分别记录未接设备、接入后图像流及最终实例核验；`gui_capture_live.png` 为实际桌面截图。
目录名使用 UTC 时间，对应用户本地 2026-11-10。
