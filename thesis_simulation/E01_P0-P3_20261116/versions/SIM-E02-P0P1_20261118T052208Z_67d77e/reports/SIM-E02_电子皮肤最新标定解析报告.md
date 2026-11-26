# SIM-E02 最新电子皮肤标定解析

**P0 BLOCKED。资料支持匿名样品整面测试的离散查表。当前设备和通道的标定转换仍不可用。**

## 输入实物证据

Ubuntu 的 Desktop 目录为空，在家目录根找到唯一同名候选 /home/zhuyupei/电子皮肤标定数据.png。以该 PNG 作为用户所述标定结果分析。文件 19,769 字节，1345×225 RGB，mtime 为 2026-11-17 01:58:41.968094（UTC−08:00）。mtime 不证明测试日期。原件与 SSD 副本 SHA256 均为 f77a1f8832194ccd0be0a381ee17193dde7ab29c2f27205c098c59cb790c2f1d。图像解码器、只读复制位置与复核见 inputs/tactile_calibration_original。

## 实际可读关系

图片题头「力校准压力点」，行组「整面测试」。N 标签出现在参考载荷列。两个样品行的响应值逐格照录，行值没有独立单位和具体被测量名称。表中没有设备原始信号。

|样品|0.5 N|1 N|2 N|3 N|5 N|7 N|10 N|12 N|16 N|20 N|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|样品1|0.5|1.1|1.87|2.8|5.1|7.2|10.2|12.3|16.2|19.6|
|样品2|0.5|1|2|2.7|5.2|7.4|10.7|12|16.6|20.6|

精确查表只接受「样品名 + 表中已有参考点」。20 个单元均复验，样品2在 16 N 对应 16.6。没有据此转换 N、mN、ADC 或压力。未列出的参考点和左右别名均被拒绝，任何采集、插值、外推和运行域仍缺设备标定依据。可由 CSV 对应像素框回看原图，0.5–20 N 是已列参考点的跨度，非连续测量量程。

## 新旧证据对照

|参数|历史证据|最新 PNG|最终采用|
|---|---|---|---|
|左右通道数|旧设备配置各60路、两块独立|无数量或侧别|unknown|
|地址及编号|旧配置左2右1。SDK 保持载荷包顺序，索引0–59。旧 GUI 显示点号为索引加1|仅样品名，无法绑定设备|unknown|
|空间、安装和法向|旧 12×5 是软件展开。两套非矩形 GUI 示意在59/60点相差一行。实际毫米坐标、左右方向、镜像和法向未独立验证|无坐标或安装资料|unknown|
|输入输出及单位|旧 SDK 按索引可扣零。历史 mN 口径中的 50 g／93.95 mN 已标记无效夹具|只有参考载荷 N，行值单位无|设备原始值、响应单位与 tactile_value_si 均 unknown|
|逐通道、逐侧和全局公式|本轮只保留旧源码证据|任务样品整体匿名，未提供系数或端到端公式|三种操作模型均 unavailable|
|滞回、饱和、坏点、漂移、零点噪声|当前未与旧会话绑定|无加载/卸载或序列和通道信息|unavailable|
|采样率和时间戳|120 Hz 是旧读数配置，19.93 Hz 是旧标定会话局部实测|无时间戳或读数配置|当前 configured_rate_hz 和 measured_rate_hz 均 unknown|

旧证据只列于历史比较文件。最新 tactile_channel_map.json 为空映射，没有为左右或任何物理坐标填入旧值。历史证据来源如下。

- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/config/tactile.yaml，SHA256 dd007ad7229d0132495b9cb79ea44f49b621dd043686317f5f99b9d1c636176c
- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/tactile_array_view.py，SHA256 e6aa8efb19d822f46abf63a04cbbcf84d3979bfe09095d89be0a5060cc4780bb
- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/tactile_skin_node.py，SHA256 08c26f7311fc0a4e0e0d15d793a04f7c3ccbf419a9814df70c3d56a73de8d8b5
- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/Electronic-Skin-ML/tactile_sdk/protocol/modbus_rtu.py，SHA256 9bfd8525811dcd252220a1ee51b0e8ed2b9e3430c64e5c08e914e65a437c96b7
- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/Electronic-Skin-ML/tactile_sdk/api/pressure_api.py，SHA256 8fde0bc581dc089f4a95f52c259682997fe091df3bb0e6c999b727ea2c00845d
- /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/operations/2026-11-05-tactile-calibration.md，SHA256 e3dcdac384cd1a65bd07602cafeba4df1f9bad8da271b168a03c8cdf6487f0e3
- /home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-E01-01_20261118T043732Z_87707d/results/SIM_E01/statistics/tactile_layout_provenance.json，SHA256 bba3c8aca07e592b0c468425451bc56516d384c89b488e96c834531a9e0be835

## 现有抓取力的覆盖范围

只读核对 SIM-E01 的 3,492 份封存文件。两次试次均有 10,247 条稠密物理记录和 317 帧。每次单侧峰值左 **0.338644 N**、右 **0.338345 N**。所保存的单侧正力均低于 PNG 的最低参考点 **0.5 N**。两侧相加的峰值 0.676989 N 没有对应到单片整面标定载荷。继续接入需要零载和当前单侧低载段的参考记录，以及与实际受力面积有关的标定条件。
