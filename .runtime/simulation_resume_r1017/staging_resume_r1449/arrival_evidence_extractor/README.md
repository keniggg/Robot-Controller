# 只读 arrival 证据提取器

`extract_arrival_evidence.py` 只读取observer已有JSON/NPY，不导入生产或SV算法，不运行重放、TF、特征或物理。来源固定为 `C/source_manifest_r1471.json`，SHA `5d9cb0422da508855c5fa795bb2808feba02a822981ad056c008c71643eacfbb`。configuration里的observer/node来源声明必须与该清单完全匹配。

用法（`P` 是本轮physics目录）：

```text
python3 -B extract_arrival_evidence.py --capture P/production_graph/perception_process/arrival_input_capture --output 新的摘要.json
```

输出文件必须不在capture输入内，采用exclusive create，不覆盖已有文件；不指定output则仅输出JSON摘要。没有网络或设备接口。

摘要包含：

- 每个实际freeze的source_ns/source_id/绑定，原函数引用、deadline、输入原RGB/mask/valid和raw_depth/内参/transform/plane的NPY引用SHA及C顺序数组字节SHA，source声明摘要与实际数组摘要是否相等；原异常type/message或原返回摘要。容器SHA与数组SHA分开标记。
- 首个实际matcher拒绝的原result字段和对应实际输入record。matcher输入按同frame_index/source_ns的实际调用顺序配对，缺输入时明确missing，不借用相邻帧。
- 首个observe原异常及原evidence；另列首个confirmed=False返回。**正常第1/2个合格样本也会confirmed=False，不能当成拒绝。** 没有实际拒绝时输出null，不制造失败。
- observer原complete/errors、drop/inflight/unsealed/thread_alive，以及提取器自己核验的record/NPY引用完整性。原partial记录可具有有效引用，但不算complete_observation。

所有列入封口receipts的record与其NPY引用均检查SHA、路径范围和读取前后文件身份；选中摘要的数组才解码为数值以计算像素SHA。总读取/单文件大小有界，禁止pickle。大数组与序列化bytes不打印，深/大result字段显式省略。工具不独立验证整次run的kernel执行审计，结果不能代替完整任务review。

`selfcheck_structure.py` 仅生成小型synthetic JSON/NPY检查格式：有效字段、缺输入不推断、数组篡改、固定来源不匹配、partial、未够3帧不误称拒绝。原5项记录在structural_selfcheck；修正pending分类后的6项记录在structural_selfcheck_v2。它们不是算法回放/验收。

后续只读字段与有限重放选择条件见 `REPLAY_FIELDS.md`；目前未选择真实case或运行重放。
