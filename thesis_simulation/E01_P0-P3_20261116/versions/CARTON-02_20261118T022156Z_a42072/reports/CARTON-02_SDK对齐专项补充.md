# CARTON-02 SDK 板端深度到彩色对齐专项

在相同 SDK 2.56.5 参数、固定点原始深度和历史深度到彩色外参下，用 NumPy 复现 SSE 对齐数值路径。30/30 帧的 640×480 aligned 深度逐点完全一致。该路径将两角投影到目标画布，逐栅格选最小的原始非零 Z16 计数。当前 RGB 内参的 inverse Brown Conrady 在 SSE 深度到彩色分支不施加，RGB 矫正的反向重采样则施加。两套连续像素投影在历史 A 四角相差约 0.071–0.238 px，在历史 B 四角分别相差 0.021、1.157、1.679、0.400 px。此量化展示实际软件模型差异的局部尺度，实机 RGB-D 配准精度仍缺标靶验证。 [SDK 2.56.5 SSE 实现](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/proc/sse/sse-align.cpp) · [SDK 2.56.5 标量投影实现](https://github.com/realsenseai/librealsense/blob/v2.56.5/src/rs.cpp#L3699)

分支只在深度对齐时补用目标 RGB inverse Brown Conrady，沿用原始 Z16、SSE 栅格取整与覆盖优先级、矫正索引、历史 K、手眼矩阵、人工四角与 ROI。采用原拟合器重算 A/B 各 10 帧。首帧 A→B 的四个投影点分别变化 0.010、0.024、0.026、0.039 px，十组配对的最大变化是 0.252 px。首帧 B 四角残差从 16.476、16.304、8.584、11.406 px 变为 16.485、16.327、8.565、11.371 px。B 短边中位数 28.12264 mm 变为 28.12547 mm，帧内配对差中位数 +0.00308 mm。A 短边中位数 25.25232 mm 变为 25.27472 mm，帧内配对差中位数 +0.01188 mm。两视点短边差仍约 2.85 mm。

此单因素对照表明，可重放的 SDK 畸变处理差异在现有固定 ROI 内对平面拟合和跨视点残差的贡献较小。手眼绝对误差、真实对象是否移动、边界测量与标点误差仍可共同影响结果。每帧记录、投影向量、原始文件哈希和诊断配置存于 results/camera/sdk_sse_alignment_audit.json 与 sdk_alignment_sensitivity.json。
