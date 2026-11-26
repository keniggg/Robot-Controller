# 独立双视角 RGB-D 手动采集

2026-10-22 分阶段诊断修订：默认入口已改为连续取帧诊断，操作方式见 [picture 中的新说明](/home/zhuyupei/alicia_wa_full/picture/rgbd_diagnostics_tool/README.md)。以下为上一版单帧工具的格式和检查历史；旧单帧交互仅可显式使用 `--legacy-single`，不用于本轮分阶段验收。旧数据不修改。本轮新增源码、报告、日志、测试和采集目录全部位于项目 picture。

检查日期：2026-10-22。工具为 `tools/dual_view_rgbd_capture.py`，不参与原抓取流程。

## 当前环境与保存位置

- 当前系统是 **VMware Ubuntu**（`systemd-detect-virt=vmware`、DMI 为 VMware Virtual Platform），ROS Noetic，Python 3.8。
- 当前项目实际路径为 `/home/zhuyupei/alicia_wa_full`。已有 `picture` 可写。
- 本工具获用户本次授权使用的默认目录为 **`/home/zhuyupei/alicia_wa_full/picture/dual_view_rgbd`**，位于 `/dev/sda5` 的 ext4 文件系统，检查时约 43.4 GiB 可用。
- `/home/alicia_wa_full`、WSL 的 `/home/lv/grasp6d_ws` 在当前系统均不存在。未发现已挂载的 VMware HGFS、9p、CIFS、NFS、vboxsf 或 drvfs 共享文件系统；`/mnt/hgfs` 不存在。**当前目录不能视作 WSL 中的同名目录。** 本次未建立共享、网络服务或修改共享权限。
- SanStand 已挂载为 exFAT，检查时约 13 GiB 可用。工具源码和本说明留项目；本次工具离线验证日志留 SanStand 的 maintenance。本次采集数据使用用户明确允许的项目 picture，未变更全局实验存储策略。
- 数据目录自带 `.gitignore`，不自动上传、搬迁或删除。每次写文件前检查输出文件系统身份与空间，不回退到其他目录，不运行旧记录清理。

## 已运行的数据来源

相机进程为 `/supervisor_camera`，当前运行的是 `.worktrees/protocol-v3-upgrade` 中的实现。工具只使用 ROS 订阅，不创建 RealSense pipeline，不打开 USB、串口或机械臂 SDK。

| 内容 | 当前来源与实测 |
|---|---|
| RGB | `/supervisor/camera/color/image_raw`，`sensor_msgs/Image`，`bgr8`，653×489，step=1959 |
| 深度数值 | `/supervisor/camera/depth/image_raw`，`16UC1`，653×489，step=1306；不是 `/depth/preview` |
| 图像 frame_id | RGB 与深度均为 `camera_link`。此项目用此名称承载相机图像坐标；不凭名字套用其他相机的坐标约定 |
| 深度单位 | 运行时 SDK 深度传感器提供 `9.999999747378752e-05 m/单位`，约 0.1 mm/单位；不可套用常见的 1 mm 默认值 |
| 内参 | 当前无 RGB/深度 `CameraInfo` 发布者，虽存在 `camera_info_topic` 配置。使用 `/camera/runtime_profile/geometry_intrinsics`，来源 `sdk_color_rectified_pinhole_canvas` |
| 当前 K | fx=395.7682800292969，fy=395.6027526855469，cx=324.9961242675781，cy=250.833984375；输出畸变模型 none，系数为零 |
| SDK 原采集尺寸 | 640×480；校正后的 653×489 应使用输出内参，不能使用旧配置或 SDK 原始尺寸的 K |
| RGB/深度关系 | SDK 深度对齐到 color 后，RGB-D 成对校正到共同针孔画布；保存完整运行时 alignment、rectification、原 SDK 内参及外参 |
| 上游处理 | 空间滤波、距离裁剪，当前 unknown 模式还有条件性区域时域处理。保存收到的原编码/数值不等于获得未经处理的传感器原始 Z16；无法逆转上游处理 |
| 发布时钟 | 实测 RGB 与深度消息同戳；相机代码声明 `host_read_completion`，不是校准后的曝光时刻；相机当前配置 15 FPS |
| 实际关节反馈 | `/alicia_d/accepted_joint_states`，发布者 `/alicia_d_driver_node`，frame_id=`sdk_measured`。驱动仅在接受真实 SDK 反馈包时发布；不使用命令位置或 `/joint_states` 心跳代替新反馈 |
| 动态 TF | `/tf`，发布者 `/robot_state_publisher`，该实例订阅 accepted_joint_states |
| 静态 TF | `/tf_static`，来自 `/robot_state_publisher` 和 `/handeye_transform` |

已只读验证图像时刻的 `base_link ← camera_link` TF 可查询。工具每次保存重新查询图像时间的 TF，允许 TF 插值，**不回退到最新 TF**。输出方向明确为：

```text
p_base = T_base_from_camera @ p_camera
```

矩阵平移单位为米，保留请求时间、返回时间（TF 内部浮点转换可能出现纳秒舍入）和原 TransformStamped。

当前 `/handeye/calibration_file` 为：

```text
/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/candidate_models/expanded_metric_20260929/d405_expanded_metric_candidate_eye_on_hand.yaml
SHA256: 637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c
```

启动日志确认 `/handeye_transform` 由该文件发布 **tool0 ← camera_link** 静态变换。文件自身仍带有 REVIEW-ONLY CANDIDATE 注释，不能仅凭已经加载认定精度验证通过。当前运行时 `/robot_description` SHA256 为 `7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0`。每份实际采集会重新保存所读标定文件、SHA256、模型 URDF 和 TF 发布者证据，避免仅记文件名。

## 操作方式

当前相机已经运行，**无需启动相机或整套流程**。在已 source ROS Noetic 的终端运行：

```bash
cd /home/zhuyupei/alicia_wa_full
python3 -B tools/dual_view_rgbd_capture.py
```

它立即开始订阅，只在内存中保留有界消息缓存，然后等待输入。不会自动拍摄。可先输入 `status` 查看实时来源。

```text
save A     明确保存本次指令之后到达的一个 RGB-D 视角为 view_A
save B     在同一场景目录保存 view_B
new        换一个唯一的新场景名称，不拍摄
status     只读查看状态，不拍摄
quit       退出
```

保持同一场景，第二个观察位置由用户另行安排；本工具不产生机械臂动作或夹爪命令。按 Enter 的空行不会保存，单独输入 A/B 也不会保存。

如需实时预览，可使用：

```bash
python3 -B tools/dual_view_rgbd_capture.py --preview
```

需有图形 DISPLAY。预览窗口的 **A/B** 键分别明确保存视角，N 换新场景，Q 退出。深度伪彩色只在窗口显示，不作为深度数据保存。窗口会显示接收年龄，旧图像仍须通过保存时的时效检查。

若进程退出后继续同一场景，可显式指定 `--scene scene_实际名称`。同一 `view_A` 或 `view_B` 已存在时一律拒绝覆盖，包括此前写到一半的目录；需新建场景重拍。

只读检查，不保存任何视角：

```bash
python3 -B tools/dual_view_rgbd_capture.py --inspect
```

若相机后续不再发布，本工具不会启动相机，只会报告缺少新消息。本次因为相机已运行，不需要额外启动命令。以后如需启动，应先核对当时独立相机入口及配置，向用户说明副作用并等待确认；不能以启动完整 bringup、sensors 或自动抓取流程替代。

## 保存格式与完整性

首次明确保存后才建立场景/视角目录：

```text
picture/dual_view_rgbd/
  scene_UTC时间_唯一编号/
    view_A/
    view_B/
```

每个视角包含：

- `rgb.npy`、`depth.npy`：收到的像素数组，保留原 dtype、字节序、通道顺序和浮点位模式，不缩放深度。`rgb.png` 是正常 RGB PNG，供查看。
- `rgb.rosmsg`、`depth.rosmsg`：完整 ROS 消息序列化，包括 header、encoding、step、字节序、行填充和原始 data。它们是无损原消息副本；`definitions/` 保存对应消息定义。未知编码仍保存 `.rosmsg` 并标注数组不可用。
- `metadata.json`：每条消息的时间戳（精确整数纳秒及 secs/nsecs）、frame_id、接收时刻、发布者、尺寸、编码、深度缩放、对齐/校正说明、同步误差、问题列表、实际关节状态、图像时刻的相机到基座变换。
- `joint_state.rosmsg` 及可获得的 CameraInfo、TF 原消息；缺失时在 metadata 中明确为空，不伪造 CameraInfo 或位姿。
- `handeye_calibration.yaml`、`robot_model.urdf`：采集时读取的标定文件及模型，版本以 SHA256 标识。`parameters_before.json`、`parameters_after.json` 保存前后参数与来源，用于发现采集期间几何或标定改变。
- `collector_source.py`：该次实际使用的独立工具源码。
- `STARTED.json`、`manifest.json`：每个数据文件写入后 fsync，并读回核对 SHA256；只有最后写成 manifest 才表示文件保存完成。只有 STARTED 没有 manifest 的目录应视为中断保存，不能当成完整视角。

RGB-D 默认源时间差预算为 30 ms，实际关节最近样本预算为 50 ms，图像默认年龄不超过 750 ms。每次保存仅候选用户指令之后到达的新图像；若缺少新 RGB 或深度，3 秒后停止该次保存。存在新观测但不同步、时钟/关节/TF/内参/标定缺失时可保留原始观测并列明不完整原因。参数内参只有在发布者、话题、尺寸、frame、几何生效时间和前后几何版本一致时才标为绑定。

若运行相机的 `/camera_read_diagnostics` 中存在与该 RGB-D 时间戳及几何版本**精确相符**的读帧诊断，则保存其中设备帧号、设备时间、时钟域和当帧处理证据；不使用其他帧的诊断冒充该帧信息。参数中的区域时域处理状态仅为延迟遥测，不能单独证明当帧处理状态。

**本工具从不自动标为已验证可配准。** 同一 scene 只是用户场景标签；标定精度、物体静止、跨视角场景一致与重叠度尚需后续验证。软件不会生成物体掩膜，也不会读取 demo 掩膜。

## 后续送入 WSL

当前没有经核实的共享路径。采集后可由用户选定已有文件传输方式，把完整 scene 目录复制到 WSL `/home/lv/grasp6d_ws` 下的自选数据目录；不要只复制 PNG。目标端按每份 `manifest.json` 校验完整性。此工具不主动传输、不建服务、不修改权限。

在 WSL 即使没有 ROS，也可读取数值数组：

```python
import json
import numpy as np
from pathlib import Path

view = Path('scene_实际名称/view_A')
metadata = json.loads((view / 'metadata.json').read_text())
rgb_original_order = np.load(view / 'rgb.npy', allow_pickle=False)
depth_original_values = np.load(view / 'depth.npy', allow_pickle=False)
geometry = metadata['camera_geometry']
if geometry['depth_scale_confirmed']:
    depth_m = depth_original_values.astype(np.float64) * geometry['depth_scale_m_per_unit']
# 仍须核对 quality.issues、标定/位姿与同步信息；这不执行配准。
```

## 验证范围

离线回归为 `tools/tests/test_dual_view_rgbd_capture.py`，使用合成消息，无 ROS 节点或硬件发布。覆盖 uint16/大端/行填充、float32 NaN 位模式与 float64 精度、ROS 消息恢复、未知编码、时效/同步、内参版本绑定、深度缩放冲突、TF 方向与无效值、禁止覆盖、文件系统变化、缺失位姿时保留原始数据、manifest 读回和手动触发边界。

只读 live 检查仅订阅现有流，验证接收和来源；没有调用现场 save。实际首帧写入、图形窗口交互与跨视角配准验收仍等待用户触发。

本次最终验证：**19 项离线用例全部通过**，按 ImageTests（6）、AssociationTests（3）、StoreTests（4）、CaptureTests（6）四组受控并行运行；合成数据临时目录独立，位于实际目标 ext4，验证后由测试清理。测试组实际墙钟耗时分别为 0.20、0.17、0.17、1.53 秒，单进程峰值 RSS 约 67.5 MiB。只读订阅检查耗时 3.15 秒（含 2 秒观察等待），CPU user/system 为 0.74/0.45 秒，峰值 RSS 约 65.1 MiB。未测量真实保存延迟，不宣称真实采集或配准已验证。

完整记录位于 SanStand：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/dual_view_rgbd_tool_validation_20261022T093236Z`。首轮目录防护测试因 exFAT 不支持符号链接失败，原失败日志保留；改在用户指定实际采集文件系统 ext4 执行后通过，没有跳过该用例。
