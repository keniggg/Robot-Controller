# CARTON-02 相机与坐标系审计

30 帧来自同一台 Intel RealSense D405，序列号 260522277974，固件 5.17.0.10，采集 SDK 2.56.5。三个 burst 各 10 帧且相互独立，记录跨度为 A 0.598217 s、repeat 0.599721 s、B 0.598480 s。每段内七项记录关节位置的范围均为 0。设备 RGB-D 配对时差 A 0.304–0.304 ms、repeat 0.304–0.304 ms、B 0.304–0.304 ms。保存的 ROS 时间是主机读取结束时刻，设备配对与 TF 绑定均可复核，独立曝光时钟未经标定。

|域|画布|内参与物理含义|
|---|---|---|
|SDK 原生 RGB|640×480|fx=395.7683、fy=395.6028、cx=317.9961、cy=244.8340 px，inverse Brown Conrady|
|SDK 原生深度|640×480|Z16，fx=fy=389.4534、cx=321.0119、cy=245.6292 px，Brown Conrady 系数全零，深度光学系|
|Aligned 深度|640×480|SDK 向彩色流配准，沿用原 RGB 像素域。传递原生 Z16 计数，像素投影到彩色域后轴向深度仍有近似|
|Rectified 深度及 RGB|653×489|fx=395.7683、fy=395.6028、cx=324.9961、cy=250.8340 px，零畸变的针孔模型|
|Processed|653×489|后处理与未滤波矫正层分开保存，沿用矫正域 K，处理状态见逐帧 metadata|

深度比例尺 0.000099999997 m/count。使用绑定到历史采集的 SDK 数值函数重算源像素射线与最近中心落点，重算的正向映射、RGB 反向映射和 RGB 支持位图与记录 SHA256 一致。横纵舍入上限分别为 0.499999 与 0.499995 px。Aligned→Rectified 深度整帧逐值一致 **30/30**，RGB 离线重建整帧逐值一致 **30/30**，单个通道最大差 0 count。各阶段结果与像素掩码见 results/camera。

矫正深度格总数 319317，其中 **307200** 个有 aligned 源格，**12117** 个为结构性空白。彩色支持域另一套位图共有 **315676** 个格。支持范围内为零的深度另记为缺失，它可能已在 SDK 配准阶段产生。本次保留了原生、aligned、rectified 与 processed 各阶段的数值有效域。在本批近距原生有效点上，按记录 SDK 刚体变换估计，原生 Z 与同点彩色光学 Z 的差最大约 1.500 mm。该量只描述轴向参数化，RGB 与深度边缘的真实配准精度仍无独立标靶结果。

光学轴为 x 右、y 下、z 前，ROS camera_link 为 x 前、y 左、z 上。右乘列向量，矩阵以目标坐标系 from 源坐标系命名。用归档 tf_static 与图像时间两侧的 tf_dynamic 恢复 base_link→关节链→tool0，并乘记录的手眼与轴系矩阵。重算链路与元数据矩阵元素最大差 1.22e-15。A 与 repeat 首帧相对位移约 0.000000 mm、转角约 0.000000°，A 到 B 约 162.19 mm、23.74°。A→B 的计算方向为 inverse(T_base_from_B) @ T_base_from_A。手眼 YAML 与归档 TF 同源，记录仍标记 not_independently_verified、registration_verified=false。链路自洽支持用这些矩阵复算，无法给出实测外参准确度或独立六自由度位姿。

本轮证据表明三组在软件上使用同一套 K 与畸变/矫正配置，未发现源像素到矫正格的漏转换。独立外参、实机 RGB-D 边缘配准与曝光时钟标定仍缺失。轴系与对齐传值规则见 [RealSense SDK 投影说明](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0)、[librealsense 2.56.5 对齐源码](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/proc/align.cpp)。
