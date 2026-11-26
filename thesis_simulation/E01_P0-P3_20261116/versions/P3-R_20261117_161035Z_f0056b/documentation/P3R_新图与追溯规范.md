# P3-R 新图与追溯规范

所有产物只写新version。运行入口：

```bash
python3 -B scripts/rebuild_all_figures.py --root <新P3-R根>
```

默认写新root/figures及其本地figure_manifest.json、data_lineage.csv。`--output-dir <新root内派生目录>`只生成测试副本，不改根索引。CLI先核对parent_binding、canonical旧锚点、SSD身份/rw/空间及deadline_policy；MPLCONFIGDIR限制在新root。不要用旧root的重建入口生成新结果。

物理数据由experiment_manifest.json的全局files绑定；预测由results/vision/manifest.json独立files与input_files绑定；退化由独立results/degradation/manifest.json（或results/degradation_manifest.json）绑定。工具逐项读取SHA，每个实际raw文件、被用到的预测/GT必须已经在manifest声明，不接受“重新算一个哈希就当历史未变”。原始文件不修改。

trial支持raw_dir、processed_dir、ground_truth_dir或gt_dir、physics_path、config_path、model_path/model_id、screenshots_dir、videos_dir。物理processed/metrics.json为逐帧列表；raw/observations.jsonl绑定六位frame_id的RGB/depth/scene路径。GT/frames.jsonl的mask_path指向含target_visible_mask、target_projected_mask的npz。预测metrics含实际prediction_status、fresh/scheduled、NPY预测mask路径、帧龄、失视时长和单独evaluation字段。GT只参与离线评价。

新图分别覆盖平台场景、实际S0–S4图像、dense动力学开口/左右仿真接触力、可见性与FOV、深度质量、预测mask与隐藏mask、离线IoU/完整6D误差可用性、帧龄与连续失视、退化适用域、未覆盖阶段。不存在的阶段和指标输出NOT OBSERVED/MISSING/UNAVAILABLE面板，不能以真值补成算法输出。图9当前适用域说明不等于A/B/C均已执行，数值对照须另有本轮退化manifest。

图表manifest记录直接输入和各试次完整来源角色、原始/处理/GT/预测/物理步/模型/配置SHA、实验及预测manifest SHA、脚本SHA、Git、Python及绘图库版本、处理规则、PNG/PDF SHA。data_lineage逐图逐来源列出trial/object/metric/config/commit，未归某trial的共享运行材料独立列出。脚本源副本保存到figures/source。

PNG/PDF固定绘制metadata时间，便于同环境重建字节比较。生成时刻保留在manifest，不要求manifest的时间字段字节相同。只允许删除可重建的派生测试副本，不能删除新原始记录/旧图/旧manifest；新重建回执必须绑定当前脚本及当前canonical图片，不沿用旧P3的11图通过回执。

截止/暂停中途已生成的完整图片记录在manifests/partial_figures.json，rebuild_result标PAUSED；不得把部分图片存在算完整重建PASS。
