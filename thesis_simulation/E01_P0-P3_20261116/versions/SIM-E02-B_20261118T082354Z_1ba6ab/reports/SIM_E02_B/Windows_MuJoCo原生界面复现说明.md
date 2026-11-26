# SIM-E02-B MuJoCo 原生界面回放

本包包含 SIM-E02-B 封存相机与代理模型、7 个试验时间点的物理状态来源及原生 MuJoCo Viewer 脚本。Viewer 以被动模式打开保存状态，执行用于求取显示位置的 mj_forward。它不执行 mj_step，不连接硬件。

## Windows 系统

解压 ZIP 后，在解压目录打开 PowerShell。使用支持 MuJoCo 3.2.3 的 Windows Python 环境。原研究使用同版本 MuJoCo。已经安装时直接运行：

```powershell
py -3 -B .\scripts\native_mujoco_replay_b.py --root . --preset release_loss
```

如果使用 Conda 或虚拟环境，以其 python 命令代替 py -3。在当前 Python 环境中缺少包时，可安装固定版本：

```powershell
py -3 -m pip install mujoco==3.2.3 numpy
```

## Windows 的 WSLg 环境

项目原有 WSLg 原生界面流程见 `mujoco_wsl_digital_twin_plan.docx` §3.4 与 §8.1–8.2。该方案利用 MuJoCo 官方窗口及被动回放模式。以下步骤复用该接口，将窗口状态固定在指定的封存物理步。

1. 将 ZIP 解压到 Windows 本地。打开能够显示 WSLg 窗口的 WSL Ubuntu，并进入解压目录的对应挂载路径。
2. 在已有 MuJoCo 3.2.3 环境中运行：

```bash
python3 -B ./scripts/native_mujoco_replay_b.py --root . --preset release_loss
```

3. 在 Windows 桌面截图工具中捕获这个 WSLg MuJoCo 窗口。也可以选择表中其他预设。

## 保存原生窗口截图

准备就绪后用 Alt+Print Screen 捕获当前模拟器窗口，再保存到指定目录。同一终端会显示实际平台、仿真时间、步骤与源哈希。需留证时可以加 `--receipt native_view_receipt.json`。每次请使用新文件名。

| preset | 状态 | 仿真时间 |
| --- | --- | ---: |
| left_only | 仅左接触 | 4.800 s |
| right_only | 仅右接触 | 4.134 s |
| near_bilateral | 近同时建立后双侧接触 | 4.048 s |
| release_loss | 有限释放后的接触丢失 | 5.918 s |
| release_recontact | 再闭合的首个重获接触 | 7.216 s |
| dynamic_yolo_positive | 联合试次腕部动态检测最后一个正帧 | 6.000 s |
| later_contact_yolo_unavailable | 同试次后续右侧接触，已调度漏检 | 10.200 s |

动态视觉两个预设默认固定腕部相机，其余默认查看近景自由视角。可传 `--camera free` 查看三维姿态。真实存档的原始 YOLO 判定与掩码已在研究文件中独立封存。原生 Viewer 负责物理模型可视化，当前不执行 YOLO。

用 `--validate-only` 验证状态回放和模型载入。Model XML、模型资源及连接相同的既有研究记录位于解压目录。Linux 原生 Viewer 的验证与窗口截图另有平台标识。Windows 或 WSLg 截图须由相应桌面上的 Viewer 实际启动后留存。
