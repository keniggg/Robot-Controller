# CARTON-02 复现与交付索引

本目录为 E01 父工程的独立版本。输入冻结清单记录 CARTON-01、P3-R、源 RGB-D 和关键生产文件路径与 SHA256。所有新增记录保存在此版本。原始 RGB-D 仍保留在各自来源。

## 阅读和追溯

- 六份验收报告和 SDK 对齐补充报告位于 reports。
- 逐点残差和扰动配置位于 results/reprojection，候选角点、几何面、点云及印刷特征位于 results/cross_view 与 datasets/geometry。
- 单一观测接口、关联数据表和测试配置位于 results/tracking。results/failure_cases/b_detector_stage.json 是另行追加的定向推理审计。
- 每帧四个审查面板和 LabelMe 兼容空模板位于 annotations/manual_review。几何轮廓先验、冻结分割与真实人工语义 GT 设置独立状态。
- 论文 PNG/PDF 在 figures/thesis_png、figures/thesis_pdf。图表登记到 carton02_figure_manifest.json，每个图文件均通过 carton02_data_lineage.csv 联到输入、分析代码和参数。
- `sha256sum -c --quiet SHA256SUMS` 从本版本根核验交付文件。results/delivery_validation.json 和 results/figure_rebuild_validation.json 保存已执行的验收读回。

## 从存档数据重建论文图

环境为 Ubuntu Python 3.8.10、NumPy 1.24.4、OpenCV 4.13.0、Matplotlib 3.7.5、Pillow 10.4.0，图表采用 Noto Sans CJK。已运行两次独立进程并固定 PNG/PDF 元信息。以下命令要求新的输出目录。

```bash
carton02_root='/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/CARTON-02_20261118T022156Z_a42072'
cd "$carton02_root/logs"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B "$carton02_root/scripts/figures_carton02.py" \
  --root "$carton02_root" --out "$carton02_root/results/figure_rebuild_new"
```

## 各阶段复现入口

对相机、几何与跟踪重算，使用同一父工程下的新版本，先核验 SSD 后复制 scripts 和输入冻结配置。各脚本显式指定 `--root` 与 `--prior`，输入为原始文件或 CARTON-01 冻结结果。已封口目录须保留，使用新的版本和日志路径。顺序为 camera_audit.py、measure_geometry.py、carton02_tracking.py，两个 SDK 专项脚本按 sdk_sse_audit.py、sdk_alignment_sensitivity.py 的次序运行，使用同一相机支持位图。

predictor_diagnostic.py 只接收 `--root`，复核 10 张 B 原图及 A 首帧、repeat 漏检末帧。冻结 CPU 模型、原图画布、置信度 0.50、NMS IoU 0.45 和输入 640。每张图只调用一次冻结预测器。重新运行台账时须沿用验证过的 SSD 绑定。静态 tracker 复用 CARTON-01 保存的 30 帧预测，诊断结果仅回答模型阶段问题。

几何重算沿用历史 A、B 角点。repeat 点位独立点选、参考 A 的角点编号，仍待复核。留出 SIFT 特征用于同图对内的二维诊断。替代的 SDK 畸变计算保留为独立分支，所有原始深度和生产配置未改动。

## 资源记录

下表为本次实际独立阶段的墙钟和峰值 RSS。每阶段使用明确工作目录、单线程几何或受限 CPU 推理。原始输出和工具计时在 logs。

|任务|墙钟 s|峰值 RSS MiB|
|---|---:|---:|
|相机审计|2.88|178.7|
|几何重算和留出匹配|7.33|372.1|
|定向 CPU 预测复核|7.43|476.3|
|静态回放及 30 帧复核包|1.88|76.3|
|SDK SSE 复现|3.46|108.5|
|SDK 独立畸变敏感性|4.44|123.0|
|12 张 PNG/PDF 论文图生成|14.96|270.0|
