"""Join actual diagnostic-stage probes with the archive: missing clocks remain empty."""
import csv
from input_custody import D,csvout
import json
from statistics import median
def table(n):
    with (D/n).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def main():
    archive=[r for r in table('latency_audit.csv') if r['origin']!='DETECTOR_DIAG_this_run']
    d=table('results/diagnostics/timing.csv')
    by={r['frame_id']:r for r in table('detector_stage_audit.csv')}
    names=['model_instance_first_predict','decode_ms','preprocess_ms','model_forward_ms','postprocess_ms','native_nms_ms','prototype_mask_ms','wrapper_mask_restore_ms','prediction_depth_ms','warmup_ms']
    for r in archive:r.update({k:None for k in names})
    for r in d:
        archive.append(dict(origin='DETECTOR_DIAG_this_run',frame_id=r['frame_id'],scheduled=True,call_ms=r['diagnostic_call_ms'],
             capture_to_consume_ms=None,capture_ms=None,detector_state=by[r['frame_id']]['status'],substage_timers='instrumented offline, nested and overlapping',**{k:r[k] for k in names}))
    csvout(D/'latency_audit.csv',archive)
    stats=json.loads((D/'results/timing_and_history.json').read_text())
    ns=stats['original_yolo']
    warm=stats['historical_explicit_warmup_ms'];pre=stats['same_process_preflight_ms']
    lines=['# 冻结检测器耗时与可观察边界','',
       f"原 REAPPEAR 同进程先进行了真实图像预热（检测调用 {warm:.3f} ms）和零步进预检（{pre:.3f} ms），之后复用同一个检测器。正式 475 次调用的中位数为 {ns['median_ms']:.3f} ms，P95 为 {ns['p95_ms']:.3f} ms，P99 为 {ns['p99_ms']:.3f} ms，最大 {ns['max_ms']:.3f} ms。正式调度检测的 475 次曝光，从采集至消费完成的中位数为 500.467 ms。全体 1,424 个曝光的对应中位数为 275.390 ms。",'',
       f"CONTACT-VISION 在 f1391 的离线新增调用实际耗时 {stats['B_first_predict_f1391_ms']:.3f} ms。该 B 进程先加载权重（构造计时 {stats['B_constructor_s']*1000:.3f} ms），复用原检测消息，直到 f1391 才首次执行 predict。计时跨越原检测调用；当时没有分别记录解码、模型前向和后处理，无法把 1,416.553 ms 精确分摊。",'',
       '本轮 24 次诊断采用独立 CPU 实例。预热方法在首次调用进入 1 次，CPU PT 路径模型预热前向为 0。共 24 次曝光模型前向。每个步骤的单调时钟见 latency_audit.csv。下表是本轮观测，单位 ms。','',
       '| 曝光／范围 | 完整调用 | 图像解码 | 预处理 | 模型前向 | 后处理 | NMS | 原生掩码生成 |','|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in [d[0],next(row for row in d if row['frame_id']=='1391')]:
        vals=[r[k] for k in ('diagnostic_call_ms','decode_ms','preprocess_ms','model_forward_ms','postprocess_ms','native_nms_ms','prototype_mask_ms')]
        lines.append('| f'+r['frame_id']+' | '+' | '.join(f'{float(v):.3f}' if v else '未调用' for v in vals)+' |')
    lines+=['',f"本轮后续 23 次诊断调用的中位数为 {median(float(r['diagnostic_call_ms']) for r in d[1:]):.3f} ms。钩子采集增加了诊断开销。后处理包含 NMS 与有结果时的掩码生成，计时区间有包含关系，不能相加。两个独立进程在 f1391 的耗时只用于区分测量条件。对在线交付的测量取原正式归档。"]
    (D/'reports/处理成本分析.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__': main()
