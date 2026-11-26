# RGB有效区None：调用边界问题与两行候选

两次实际freeze调用（record0002→0003、0037→0038）都完整保存了 `rgb_valid: null`，原异常均为 `MeasuredFaceUnavailable(measured_face_source_inputs_invalid)`。这不是缺少记录；它定位到一个可复用的接口契约不一致。

`rectification_rgb_valid_mask` 在没有rectification契约时返回None，当前相机确为未启用rectification。高层FrozenObservationAppearance把None解释为“没有额外RGB padding排除区”，生成全True bool域；低层extract_measured_face和freeze_reference则要求显式数组，None经np.asarray后无法通过形状/dtype检查。因此建议在camera语义已明确的原caller处补齐显式有效域，保留两个低层严格合同。

候选只增加：

```python
if valid is None:
    valid = np.ones(reference['image_shape'], dtype=bool)
```

此位置位于rectification_rgb_valid_mask之后、原freeze_measured_face之前；同一个valid继续传给freeze和FrozenObservationAppearance。`image_shape` 在原holdreference创建时明确来自 `rgb.shape[:2]`，是(H,W)，本次为(489,653)，不是RGB三维shape。显式valid对象不改、不转换；包含False的有效区、错误shape/dtype、rectification缺失契约、源/所有权/时效失败继续按原检查拒绝。

[caller_none_to_explicit_rgb_valid.patch](caller_none_to_explicit_rgb_valid.patch) 与 `caller_candidate.py.txt` 只是独立文本候选，actualSV/生产源码1471保持不动。12项正负/记录复现设计见ANALYSIS.json，未执行测试或算法。修复此接口并不代表face几何/外观路径必然通过；当前任务若通过原直方图路径，也不能当作备用路径修复已通过。

本轮冻结support1480的diag31把rgb_valid非None当完整性条件，和此次忠实记录的None不适配。应在事后独立修订中检查key存在、允许精确literalNone，并将真实invalid参数原样保存；不能把参数合法性或算法通过当取证完整性。当前运行、冻结判据与历史结果均不修改，也不将其误记为丢数据。
