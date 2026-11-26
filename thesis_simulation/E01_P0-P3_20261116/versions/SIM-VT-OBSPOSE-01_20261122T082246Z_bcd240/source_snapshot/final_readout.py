"""Read outcome ledgers and build the formal-denominator tables for a stopped protocol."""
import csv,hashlib,json
from pathlib import Path
D=Path(__file__).resolve().parents[1]
H=D.parent/'SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910'
def read(p):return json.loads((D/p).read_bytes())
def write(p,v):(D/p).write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def table(name,fields,rows):
    with (D/name).open('w',encoding='utf-8-sig',newline='') as f:
        out=csv.writer(f);out.writerow(fields);out.writerows(rows)
def main():
    stop=read('audit/stop_decision.json')
    p0=read('audit/detector_p0_receipt.json')
    settled=read('raw/independent_settled/settling_result.json')
    source=read('audit/init/independent_camera_settled/readback.json')
    ab=read('results/geometric_settled_readback.json')
    assert [k for k,v in ab['match']['checks'].items() if not v]==['A']
    assert not 0.20<=ab['A']['fov_ratio']<=0.24 and ab['B']['fov_ratio']>=0.90
    assert settled['passed'] and settled['steps']==128 and settled['stable_window_step_end']-settled['stable_window_step_start']+1==101
    assert source['passed'] and source['integrated_readback_bit_exact'] and source['exposures']==0
    assert not list((D/'raw/physics').iterdir()) and not list((D/'raw/vision').iterdir())
    table('results/exposure_manifest.csv',['frame_id','pose','physical_source_group','source_step','sim_time_s','rgb_path','rgb_sha256','depth_path','depth_sha256','K','pose_world','exposure_wall_ns'],[])
    table('results/detector_stage_audit.csv',['frame_id','pose','decoded','finite','full_max','target_matched_count','target_matched_max','confidence_pass','nms_kept','nonempty_mask','valid_anchor','mask_iou','precision','recall','prediction_depth_ratio'],[])
    fields=['pose','n_exposures','n_detector_calls','full_max_score','matched_max_score','confidence_pass_rate','nms_retention','instance_mask_rate','legal_anchor_rate','mask_iou','pixel_precision','pixel_recall','valid_target_depth_fraction','observed_frame_projection_fraction','reason']
    table('results/ab_metrics.csv',fields,[[tag,0,0]+[None]*(len(fields)-4)+[stop['reason']] for tag in 'AB'])
    table('results/formal_latency.csv',['pose_or_scope','stage','n','median_ms','p95_ms','p99_ms','max_ms','reason'],
          [[tag,name,0,None,None,None,None,'formal detection comparison was never opened'] for tag,names in [('process',['formal_model_load','warmup_first_prediction']),('A',['decode','preprocess','forward','nms','instance_mask','full_call']),('B',['decode','preprocess','forward','nms','instance_mask','full_call'])] for name in names])
    matrix=[
       ('NEW_INITIALIZATION','PASS','Fresh MjData gravity settlement, 128 physical steps, 101 stationary samples, exact 146-value reconstruction.','audit/init/independent_camera_settled/readback.json'),
       ('CAMERA_POSE_A','BLOCKED','24.92781% at settled target exceeds the 24% upper registration limit.','results/geometric_settled_readback.json'),
       ('CAMERA_POSE_B','PASS','97.61049% at settled target in zero-step FK; no executed hold.','results/geometric_settled_readback.json'),
       ('WORKING_DISTANCE_MATCH','PASS','Static pair, range delta 2.99266 mm and axial delta 2.45254 mm, each <=3 mm.','results/geometric_settled_readback.json'),
       ('PROJECTED_SCALE_MATCH','PASS','Static equivalent linear scale ratio B/A 0.996274.','results/geometric_settled_readback.json'),
       ('ORIENTATION_MATCH','PASS','Relative target-fixed-frame viewing ray 0.998744 degrees; camera SO(3) 0.998000 degrees.','results/geometric_settled_readback.json'),
       ('NATIVE_PLANNING','PARTIAL','Both frozen nominal scene legs planned and retimed; settled-state execution route not commissioned after crop stop.','plans/native_selected_AB/static_native_summary.json'),
       ('COLLISION_GUARD','PARTIAL','Continuous nominal scene paths certified; only static endpoint checks available in the settled scene.','plans/native_selected_linear_bound/continuous_result.json'),
       ('RGBD_CAPTURE','BLOCKED','0 formal exposures.','results/exposure_manifest.csv'),
       ('YOLO_DETECTION','BLOCKED','0 formal forward calls.','results/detector_stage_audit.csv'),
       ('CONFIDENCE_FILTER','BLOCKED','0 formal input exposures.','results/detector_stage_audit.csv'),
       ('NMS','BLOCKED','0 formal input exposures.','results/detector_stage_audit.csv'),
       ('INSTANCE_MASK','BLOCKED','0 formal input exposures.','results/detector_stage_audit.csv'),
       ('DETECTION_QUALITY','BLOCKED','No formal mask or target-matched score denominator.','results/ab_metrics.csv'),
       ('LATENCY','BLOCKED','No formal runtime latency sample.','results/formal_latency.csv'),
       ('ARTIFACT_REPRODUCIBILITY','PASS','Scientific recount, source hashes, figure rebuilds and independently extracted archives.','handoff/双包独立解压回执.json')]
    table('results/status_matrix.csv',['item','status','scope','evidence'],matrix)
    write('results/acceptance.json',{**stop,'new_state_scope':'Independent physically settled source and bit-exact readback','historical_reference_exposures':p0['decoded_rgbd_pairs'],'actual_steady_samples':settled['terminal_stable_samples'],'statuses':{x[0]:x[1] for x in matrix}})
    nom=read('plans/geometric_selected_pair.json')
    measurements=[]
    for label,record in [('registered nominal geometry',nom),('actual settled target and static endpoint FK',ab)]:
        for tag in ('A','B'):
            o=record[tag];a=record['match']
            measurements.append([label,tag,o['fov_ratio'],o['full_area_px2'],o['in_frame_area_px2'],o['range_m'],o['axial_m'],o['width_px'],o['height_px'],*o['target_center_uv_px'],a['orientation_deg'],a['target_view_deg'],a['equivalent_linear_scale_ratio'],None,None,'no formal exposure'])
    table('results/projection_vs_detection.csv',['scope','pose','geometry_fraction','full_envelope_px2','in_frame_area_px2','range_m','axis_depth_m','complete_width_px','complete_height_px','target_center_u','target_center_v','pair_camera_rotation_deg','pair_target_view_deg','pair_scale_B_A','measured_max_score','measured_anchor','score_status'],measurements)
    x=json.loads((H/'results/timing_and_history.json').read_bytes())
    report=f"""# 接口计时与正式 A/B 的统计分母

正式曝光、正式检测和正式预热的样本数均为 0。模型载入、预热、解码、预处理、前向、NMS、实例掩码生成和总耗时的中位数、P95、P99 与最大值均不可估计。空值保存在 `results/formal_latency.csv`。P0 对归档权重的读取与加载只用于身份核验，没有执行预测。预备沉降用时 {settled['wall_s']:.3f} s（墙钟），对应物理时间 {settled['simulated_seconds']:.3f} s。

历史参考来自 DETECTOR-DIAG 的 `latency_audit.csv` 与 `results/timing_and_history.json`。REAPPEAR 的 475 次已预热检测中位数 {x['original_yolo']['median_ms']:.3f} ms，P95 为 {x['original_yolo']['p95_ms']:.3f} ms，P99 为 {x['original_yolo']['p99_ms']:.3f} ms，最大值 {x['original_yolo']['max_ms']:.3f} ms。历史 f1391 的额外检测为该回放进程的首次实际预测，耗时 {x['B_first_predict_f1391_ms']:.3f} ms。15 Hz 的名义周期为 66.67 ms。本轮没有测得新的检测或端到端时延。
"""
    (D/'reports/时延与计算成本.md').write_text(report)
if __name__=='__main__':main()
