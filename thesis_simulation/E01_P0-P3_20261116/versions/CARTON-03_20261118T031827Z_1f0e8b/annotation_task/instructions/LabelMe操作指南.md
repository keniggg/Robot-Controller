# CARTON-03 LabelMe 操作指南

## 启动与保存位置

1. 在 Ubuntu 图形会话中打开终端，进入 CARTON-03 版本目录。
2. 运行启动脚本。

       bash scripts/launch_labelme.sh

3. 确认打开的是 annotation_task/images/。确认标注输出为 annotations/round_01/，即 LabelMe 的“输出目录”或“标注文件夹”。完成并保存第一帧后，检查同名 JSON 的实际位置。图像目录保持只存原始 PNG。
4. 若终端提示缺少 LabelMe 或图形显示，查看启动脚本给出的本版本安装与显示指引，再从 Ubuntu 图形会话重试。有独立环境时使用其启动入口。保持本机全局 Python 与现有 Conda 环境。

## 标注顺序

文件列表按字母排序时，完成 A 后手动选择 repeat_000000.png。

| 顺序 | 起始图 | 结束图 | 帧数 |
|---:|---|---|---:|
|1|A_000000.png|A_000009.png|10|
|2|repeat_000000.png|repeat_000009.png|10|
|3|B_000000.png|B_000009.png|10|

## 一帧的操作

1. 从文件列表选择图像。使用普通多边形和点工具，关闭 AI 辅助及继承上一张形状的功能。
2. 选择“创建多边形”或“多边形”工具，点选可见轮廓，回到起点闭合并选择 carton_visible。另画 ignore_region 标记无法判断的局部边界。可选物理角点采用点工具。
3. 检查形状和标签后用 Ctrl+S 保存。保持 PNG 和 JSON 基名相同。例如，A_000000.png 对应 annotations/round_01/A_000000.json。
4. 打开 annotation_task/annotation_status.csv，按本帧 image_id 填可见状态、原因、置信度、ignore_region_present 和备注。确认 JSON 已保存后将 annotation_completed 置为 true。保留索引行、标题及标识列。
5. 重新打开一帧已完成图像，核对轮廓能从对应 JSON 载入，再处理其余帧。

复核后无可见形状的帧仍需留 JSON。对于 not_visible，在应用的图像标记区选 reviewed_no_carton 后保存。对完全无法判断且无形状的 uncertain 帧，选 reviewed_uncertain 后保存。若应用无法保存无形状帧，将该行保持 false，记录问题并继续完成其余可标帧。图像标记表示人工已检查该帧，具体可见状态及判断依据填在 CSV。

## 用 LibreOffice Calc 编辑状态表

以 UTF-8、逗号分隔方式打开 CSV。将 image_id、burst_id、frame_id 作为文本导入，尤其保留 000000 等前导零。保存时继续使用 CSV 和 UTF-8，检查扩展名和表头，保留全部 30 行。布尔值使用小写 true 或 false。

[LabelMe 官方用法与示例](https://github.com/wkentaro/labelme#usage)
