# 后续一次固定视角，只采不动（未执行）

当前候选未部署、默认关闭、采集预算未确认。以下仅是未来命令和协议。本轮不创建控制目录、实采场景或 confirmed 计划，不启动/连接 ROS、相机、机械臂。

开始前须另行授权候选部署并核对实际加载版本；现有 camera owner 已启动且本来就在 async 模式，实际模式/预设必须是 unknown/high_accuracy，不能为录制切换。控制程序须处于已核对的静止保持状态，视角固定，TF/TF_static、原 SDK 命令与 accepted 反馈完整且资格新鲜。此脚本不设置自动模式、不发布运动或制动命令，也不能替外部控制程序保证不会运动；发现命令/资格变化仅停止记录。

将用户明确给出的“纳入的 owner read 尝试数 N”和“最长秒数 T”保存为本目录新的 `fixed_view_plan.confirmed.json`：保持 pending 文件不变，复制字段后只在有明确确认时填 `confirmation="confirmed"`、`source_read_attempts=N`（1..2000）、`max_duration_sec=T`（0<T<=600）。30+150 仍只是一项未确认建议；read 尝试数不是成功帧数。warmup/analysis 分界和筛选须另列确认，不由 N 自动推断。

候选部署及预算完成后，准确的一次命令为：

```bash
/usr/bin/python3 -I -B /home/zhuyupei/alicia_wa_full/tools/experiments/rgbd_passive_wiring_20261027T062204Z/request_fixed_view_once.py --plan /home/zhuyupei/alicia_wa_full/tools/experiments/rgbd_passive_wiring_20261027T062204Z/fixed_view_plan.confirmed.json --control-directory /home/zhuyupei/alicia_wa_full/picture/rgbd_recorder_control --session-name fixed_view_A_20261027_once --allow-recording-request
```

场景名必须为尚不存在的新目录；若该名字已存在，另取唯一名字，不能覆盖。数据物理根为 `/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions`。control-directory 必须已经由另行批准的启用流程建立；命令不创建它、不部署 hook、不修改 ROS 配置/运行锁。不存在 confirmed 文件、仍为 pending、无正确 producer status 或静止条件不满足时，在发票据前返回 78。新请求只写同机录制控制文件，不建立 ROS 或网络连接。

停止纳入新 read 的条件：达到明确 N；到达 T；SDK read 拒绝/异常（包括滤波进入或可能更新后异常）；现有资格失效；连续 SDK 命令 name/position 变化；owner、实际模式/预设、固定配置或几何/profile 变化；边界参数读回缺失或前后不同；观察队列/快照越界、写入/校验故障、发布 drop/failure；显式 stop 票据；owner stop 或模式转换。自然 reset 被登记，不能因此推断初始状态已知。

截止后已在途 read 完成其阶段记录，排空已纳入输入的发布和 writer；生产相机继续的 read 不补入这次窗口。发布终态缺失最多等到 T+2 才以超时证据封口；客户端等待到 T+5 后仅写 `stop_<request_id>.json` 并返回 2，不能声称已停止设备或已封口。SDK 阻塞 wait 可能使 owner 延迟处理票据。磁盘故障可能令 FAILED 回执也写不出；缺 master seal 继续视为未完成。

正常输出为一个新场景中的 `source_tape/`、`observations/`、`result.json`、`manifest.json` 与 `SEALED.json`；代码为 0 要求 `capture_accepted=true`。故障现场可以有完整可验 seal，但仍返回 2。30+150、精确滤波回放、真实精度和机器人成功率均不由 seal 确认。

需提前人工结束记录时，只创建与当前 request_id 精确匹配的 stop JSON（只影响 recorder）。不得发送停止/重启节点、失能关节、切换预设或新运动命令来替代录制停止。运行说明与结果应另写外盘新实验目录，保留源码 README。
