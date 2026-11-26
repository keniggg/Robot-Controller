# CARTON-01 复现实验说明

本版本根目录下的正文、模型、试次、核验记录与图表由 SHA256SUMS 固定。逐文件检验可在本版本目录执行 `sha256sum -c SHA256SUMS`。主清单为 `carton_experiment_manifest.json`、`carton_model_manifest.json`、`carton_figure_manifest.json`、`carton_data_lineage.csv`。

## 直接重建论文图

从当前版本现有结果重建，输出使用不存在的新目录。已有独立重建副本在 results/carton_figure_delivery_rebuild，哈希核验在 reports/figure_rebuild_validation.json。

```bash
cd '/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/CARTON-01_20261118T012933Z_fba230'
carton_root=$PWD
cd "$carton_root/logs"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 python3 -B "$carton_root/project/build_figures_delivery.py" "$carton_root" \
  --sim-index datasets/carton_sim_v3/index.json \
  --sim-predictions datasets/carton_predictions/simulation_v3_verified/predictions.json \
  --provenance project/carton_static_render_v3/provenance.json \
  --summary results/yolo_domain_comparison_v3_verified/summary.json \
  --out "$carton_root/results/carton_figure_rebuild_new"
```

## 分析与推理依据

- 真实索引在 datasets/carton_real/index.json。冻结脚本 project/predict.py 从父工程 D405 核验清单建立拷贝并在原画布执行推理。SDK 原生和其余历史深度留原路径，results/geometry/geometry_source_manifest.json 给出处和校验值。
- 几何输入与点选在 results/geometry。measure_visible_geometry.py 读取指向历史采集的固定路径，输出位于脚本目录。重算时先复制脚本与 geometry_config.json 到新的独立目录再运行，保留原始输出。点选仅用作可见面几何，三维尺寸测量等级 C。
- 固定 MuJoCo 3.2.3、EGL、离屏画布 653×489。project/render_v3.py 使用冻结父场景和当前版本几何结果。可用新 --run-suffix 渲染以免覆盖，参数样例在下方。追溯日志显示 EGL 与 ARB_clip_control 警告，结果采用本机理想浮点深度。
- 固定权重 SHA256 8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6 和原 wrapper。配置 CPU、imgsz 640、conf 0.50、IoU 0.45。首次读回成功结果见 datasets/carton_predictions/real/runtime.json 与 datasets/carton_predictions/simulation_v3_verified/runtime.json。实际运行 Ultralytics 8.4.80。固定几何输入、纹理和光照，无随机退化抽样。
- 若重跑全部推理，用同一父工程 versions 下一个新独立版本。复制 storage_binding.json、运行脚本、冻结配置、源清单和几何输入，创建空 datasets/carton_real、datasets/carton_predictions、source_snapshot、logs 和 results。先执行 project/predict.py ROOT real，再生成该版本的 v3 仿真数据，再用 project/predict_verified.py ROOT simulation --sim-index datasets/carton_sim_v3/index.json --output-name simulation_v3_verified，最后用 project/evaluate_verified.py ROOT 计算对照。ROOT 传绝对路径。脚本以目录存在检查阻止覆盖。
- v1 缺 skin 显示组、v2 纹理误翻转、初次 v3 命名输出实际读 v2，均保留为失败证据。有效结果随 v3_verified 路径及输入 SHA256 冻结。

```bash
cd "$carton_root/logs"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 python3 -B "$carton_root/project/render_v3.py" \
  --root "$carton_root" --run-suffix v3_rebuild_new \
  --geometry-results "$carton_root/results/geometry/geometry_results.json" \
  --geometry-config "$carton_root/results/geometry/geometry_config.json"
```

## 捕获范围

图片与推理只覆盖单对象候选、真实静态短 burst 和条件仿真。screenshots/carton 存原始画面副本和人工几何标记图。动态阶段未启动，没有 CARTON-01 动态抓取录像。仿真真值仅用于离线评价。
