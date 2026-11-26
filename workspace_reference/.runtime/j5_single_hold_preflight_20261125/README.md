# J5 单次持位现场前置核对

通过正在运行的驱动的只读接口查询一次版本，并收到带新源时间戳的控制器回包。当前设备固件原始版本为 `613`，硬件原始版本为 `110`。按公开协议的显示方法分别为 6.13 和 1.10。 [版本回执](DEVICE_INFO.json) · [Alicia-D 公开协议](https://docs.sparklingrobo.com/docs/alicia-d-series/protocol/doc_00_intro#固件版本4字节小端序)

同一控制周期的被动采样持续 3 秒，收到 30 条实测反馈。J5 为 −0.703°，观察到的位置写入为 0。驱动同时报告 `feedback_ready=true`、`motion_enabled=false` 和 `UNCONFIRMED:ENCODER_FEEDBACK_NOT_READY`。静止反馈只能说明该观测窗口内近零姿态没有变化，无法判断设备持有某次下发的目标或扭矩真实状态。 [被动采样](PASSIVE_IDLE.json)

官方 SDK v6.1.0 的两个原始方法使用假传输和合成关节反馈验证。正常到位时发一次位置请求并读取三次关节。等待超时时也只发一次，并报告失败。位置写入失败时前置退出。测试没有打开任何设备，固件在单次下发后是否持续保持位置仍待实测。 [官方 SDK 源码](https://github.com/Synria-Robotics/Alicia-D-SDK/blob/v6.1.0/alicia_d_sdk/api/synria_robot_api.py#L239-L263) · [离线验证结果](SDK_MOCK_RESULT.json)

短时实机验证需要现场当前姿态的空载安全支撑和原流程确认的可运动状态，并须由一个串口所有者完成。初次持位范围限于实测静止姿态。必须记录唯一的实际位置写入、随后连续的原始编码器数据和是否发生漂移。即使近零姿态通过，也只证明该短时工况，故障姿态能否稳定仍需同姿态对照。
