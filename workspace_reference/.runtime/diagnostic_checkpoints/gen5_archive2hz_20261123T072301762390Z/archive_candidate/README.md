# 仅供独立固定板诊断的连续 RGB 归档候选

36 个原始文件仍在原目录，并在 original/ 逐字节封存。candidate/ 以原受审模块为基础，两处旧 Python 文件有差异，另有一份新的留存规则模块和更新后的绑定清单。wider_board_step.py、底层收包与缓存、定容异步录包器、全部运动与守卫函数字节或对应语法树已核对。原始控制和现场参数未改。

连续 RGB 与其配对证明以唯一源帧计，先满足原来的 RGB、quality、TF 精确配对和 pose_ok 条件，再按源时间与本机单调入选时刻各至少相距 500000000 ns 留存，等于边界时入选。乱序旧帧略过，重复回调按唯一源帧去重。限频发生在全图序列化前，其他每帧消息及快照保留原路。关键几何快照的原始彩色和 Z16 图不受连续帧策略限制，其他原有录制话题不受 2 Hz 上限约束。

每步收尾会生成 continuous_rgb_retention.json。eligible_unique、selected、两类 skipped、written_rgb、written_provenance 与未配对 RGB 分开登记，连同原 writer 的 archive_complete 判读。每个保存的证明只在相应 RGB 确认写入后写盘。写 RGB 失败时不会留下成功的孤立证明；写证明失败时允许已写的孤立 RGB 留在失败包中，并明确报告其源戳。该包不可标为完整。完整性目前经合成数据及实际诊断类路径验证，设备 CPU/IO、实机调度和时限仍需实测。

测试用真实 ROS 消息序列化和原异步 writer，以记录字节的替身代替磁盘 bag。原几何快照函数从相同未抽稀的缓存取图。设备、网络和 ROS 节点都未启动。14/14 项通过。测试夹具开发时修正了平台识别子进程白名单及模拟 bag 方法的参数名，正式复核见 offline_stdout.txt。完整来源、SHA256 和最小差异见 file_binding.json、candidate/source_binding.json 和 archive_only.patch。

复算时从正式工作树加载 devel/setup.bash，再以 OPENBLAS_NUM_THREADS=1、PYTHONNOUSERSITE=1、ROS_MASTER_URI=http://127.0.0.1:1 运行 /usr/bin/python3 -B /tmp/gen5_continuous_rgb2hz_iqFFwnRY/test_archive.py。仅运行测试脚本；正式现场或静止对照不由本次离线测试启动。

若运行本身有异常且配对不全，收尾只在 writer_summary 登记 retention_failure、archive_complete=false，保留原 failure 字段优先级，并让原 wider_board_step 的 finally 继续写出 terminal。专门夹具用该入口的完整 try/except/finally 原代码验证原异常对象和 terminal.reason 均保留。上版候选回执和旧实现单独存于 superseded_close/。
