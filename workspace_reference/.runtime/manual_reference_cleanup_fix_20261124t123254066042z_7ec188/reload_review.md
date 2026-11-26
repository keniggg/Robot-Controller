# 控制进程重建的独立只读核对

结论：现有执行脚本、落地回执及重启回执相互一致，记录的是**旧失败上下文封存后的新进程、新控制周期重建**，不是旧 lease 通过修复完成了正常清理。新周期仍保留实测响应确认要求，不能据启动请求宣称关节使能已验证。

本审查没有访问 ROS、服务、设备或进程接口，没有运行脚本或测试，没有修改正式源码或 SSD；唯一新增文件为本说明。

## 已读取并复算的证据

SSD 根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/manual_reference_cleanup_fix_20261124t123254066042z_7ec188`。

| 证据 | SHA256 |
|---|---|
| 主项目 `reload_original_nodes.py` | `35ac06fa8a197dfe24663d457c3d895df345485e3b85d90a86d7db6eedc3c82b` |
| `SOURCE_LANDED.json` | `d465cc6d62baa759ab4154350c79a134cbef4c531f87fcd36794fb8ca90098d4` |
| `RELOAD_STARTED.json` | `044e1304fa1d925724cb89ea84850d0e56c6b9805ba669478027a799d70fa7da` |
| `RELOAD_COMPLETED.json` | `c412312e5f83842132603992a83bc0f05136b27980158ec5ee53ed68f72be87a` |
| `unchanged_control_parameters.json` | `fa00d72a265a5d6c0f19753d642adc561dc6aa28c5d3d2ea4f6968f9ac5e7bdf` |

`SOURCE_LANDED.json` 保留正式源修改前哈希 `ab8515aa7a7a4c5174f5408e70ab0b6a4143abe9b95bf1a5b18d45c1d273c323`、落地后哈希 `d83d6b017e87ba630726944411c7d10e6da758c6d085891b303d55efd17770c5`，以及原字节备份路径、权限保留、既有差异保留及暂存区未变声明。该回执的 `source_written_not_runtime_loaded` 是落地阶段状态；之后的重启回执才记录新 gateway。

## 实际执行与保留范围

原 driver/HW/gateway PID 为 `7969 / 7970 / 7979`，回执中的新 PID 为 `54514 / 54595 / 54677`。driver 和 HW 的 `STARTED.json` PID 与完成回执一致；驱动、硬件原可执行文件分别绑定为 SHA256 `394343de03762ed0deb5d35c83bd8a65a9343155338203e54f476ef91c127202`、`06d93cbe8c9bca8db7aedfb92defcb09a2c79fc0d4ff1569c3c5ff046f2c3657`。

实际脚本先确认任务空闲、GUI 手动和无活动控制器目标，再依次正常关闭原 HW 与 driver。`start_original()` 使用原进程 argv、环境和 cwd，仅把 `__log` 与 `ROS_LOG_DIR` 改到本次 SSD 目录；没有重新加载完整 bringup 或覆盖手眼、模型、相机配置。

随后执行原 `controller_loader_once.py alicia_controller hand_controller`，`loader_result.json` 退出码 0；完成回执两控制器均为 `running`。该原加载器没有 stock spawner 的退出 stop/unload 钩子。最后脚本正常关闭原 gateway，并等待原 launch 的 respawn 新实例；Catkin wrapper 明确通过 `exec(compile(...))` 加载本正式源码绝对路径。

完成前脚本对以下 9 个保留节点逐项执行 `node(name)==original`，比较 PID、start ticks、URI、argv 和 cwd；成功写入完成回执表示这些断言通过：

- `/supervisor_camera`、`/alicia_supervisor_gui`、`/move_group`、`/robot_state_publisher`。
- `/grasp_task_node`、`/grasp_mode_router`、`/remote_grasp6d_node`、`/unknown_tabletop_perception`、`/handeye_transform`。

脚本保存并在完成前逐项比较 `/robot`、`/handeye`、`/alicia_d_driver_node`、`/bessica_d_hw_interface`、`/alicia_controller`、`/hand_controller` 六组参数字典。比较失败会写 `RELOAD_FAILED.json` 而不写成功回执。模型 SHA256 仍为 `636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342`；30 组手眼文件仍为 `684bb794650fd5aef72c6568feca4ee92cb4d020abe6d1fa3568d6ece2be921c`。温度监控仍关闭、轮询频率仍为零。

上述“保留”的运行时依据是当次脚本的成功检查及回执；本独立审查没有再次联网读取节点或参数，也不把它写成重新进行的现场核验。相机仍会更新其动态状态，未将保留 PID 误写成其每个动态诊断值不变。

## 旧 lease 与新控制周期的区分

`RELOAD_STARTED.json` 保存旧两端 `phase=6`、`REFERENCE_MANUAL_CLEANUP_SOURCE_CHANGED`、旧 binding、请求序号 44 和旧 epoch `1795516593649300786`。完成回执的新 epoch 为 `1795523835734973266`，新两端为 `phase=0`、`code=LEGACY`、`output_gated=false`。

这是新 C++ 对象的初始 LEGACY 状态及新 Python gateway 对象；既没有旧 lease 的 RELEASE_COMMIT 成功证据，也没有候选 no-op 在真实清理事务中执行成功的证据。完成回执的 `distinction` 已明确保留这个边界，且 `physical_grasp_started=false`、`motion_service_called=false`。

## 初始 DISABLED 日志不等于发失能命令

`driver/console.log` 前三行依次为：

1. 时间 `1795523835.730561614`：`DISABLED:NOT_REQUESTED`。
2. `1795523835.734931173`：原 `auto_torque_on_startup` 开启，说明将请求正向扭矩使能。
3. `1795523835.735055229`：`PENDING:POSITIVE_ENABLE_REQUESTED`。

`actuation_confirmation.hpp:579–580` 定义新对象缺省软件状态为 DISABLED、原因 NOT_REQUESTED；`alicia_d_driver_node.cpp:192–201` 在连接串口及 startup 正向使能前先发布这个软件状态。此处文本不是 torque-off 的协议发送回执。执行脚本没有发布 `/demonstration`、失能或关节目标，也没有调用对应动作服务。

正常 driver 析构仅停止参数工作线程并断开串口；`SerialCommunicator::disconnect()` 停读取线程并关闭串口，没有 torque-off 写入。此结论是已查源码和原执行调用链的行为核对，不等同于用串口抓包重新验证整个系统绝无其他发送者。

## 当前仍需满足的条件

完成回执记录的使能状态仅为 `PENDING:POSITIVE_ENABLE_REQUESTED`。新周期请求、静止关节数据与历史旧周期确认都不能代替本周期实测运动响应。应沿原手动／响应确认流程取得新周期证据后，再考虑用户批准的那一次抓取；本审查不放宽门控、不制造确认、不声明抓取或恢复事务实机验证通过。
