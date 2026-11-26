"""Index the sealed figures, physics, observations, predictions and supervision."""
import csv
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]


def read(path):
    return json.loads((root/path).read_bytes())


def rows(path):
    return [json.loads(line) for line in (root/path).read_bytes().splitlines()]


def ref(path):
    return {'path':str(path),'sha256':hashlib.sha256((root/path).read_bytes()).hexdigest()}


def save(name,data):
    with (root/name).open('x',encoding='utf-8') as stream:
        json.dump(data,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


save('figures/figure_manifest.json',{
    'experiment':root.name,'simulation_derived':True,'figure_count':5,
    'manifests':[ref('figures/static_figure_manifest.json'),ref('figures/dynamic_figure_manifest.json')],
    'rebuilds':[ref('audit/static_figure_rebuild.json'),ref('audit/dynamic_figure_rebuild_receipt.json')]})
result=read('raw/physical/observation_result.json')
save('experiment_manifest.json', {
    'task':'SIM-VT-APPEARANCE-01','version':root.name,'source_group_id':result['source_group_id'],
    'new_independent_source_groups':0,'simulation_derived':True,
    'decision':ref('results/acceptance.json'),'traceability':ref('audit/evidence_ledger.csv'),
    'model':ref('models/frozen_scene/model.xml'),'native_admission':ref('plans/native_admission.json'),
    'frozen_reference':ref('plans/reference_trajectory.json'),'source_state':ref('evidence/observed_start.json'),
    'vision_configuration':ref('configs/observation_vision.json'),'rendering_configuration':ref('configs/effective_render_config.json'),
    'protocol':ref('configs/protocol.json'),'static_observations':ref('diagnostics/prediction/prediction_index.jsonl'),
    'static_evaluations':ref('supervision/matrix/scored_index.jsonl'),'static_per_pair':ref('diagnostics/paired_comparisons.json'),
    'formal_run':ref('raw/physical/observation_result.json'),'formal_executed_steps':ref('raw/physical/trajectory.jsonl'),
    'formal_observations':ref('raw/physical/vision/frames.jsonl'),'formal_frozen_detector':ref('raw/physical/vision/detections.jsonl'),
    'formal_track_and_quality':ref('raw/physical/vision/tracking_q1.jsonl'),
    'formal_supervision':ref('supervision/p4_evaluate/supervision/frames.jsonl'),
    'formal_evaluation':ref('results/p4_tracking/appearance_tracking_metrics.json'),
    'gray_black_comparison':ref('results/gray_black_comparison.json'),'figures':ref('figures/figure_manifest.json'),
    'screenshot_index':ref('audit/wrist_screenshot_index.json'),
    'dependency_and_asset_source':ref('audit/locked_inputs.json'),
    'physical_source_identity':ref('audit/physical_source_manifest.json'),'integration_count':result['real_mj_step_calls'],
    'formal_m0_m6':'HOLD','data_lineage_csv':'data_lineage.csv'})
with (root/'data_lineage.csv').open('x',encoding='utf-8-sig',newline='') as f:
    doc=csv.writer(f)
    doc.writerow(['scope','artifact_class','source_group_id','exposure_id','source_step','sim_time_s',
                  'physical_model_sha256','appearance_config_sha256','path','sha256'])
    for row in rows('supervision/matrix/scored_index.jsonl'):
        keys=(row['source_group_id'],row['exposure_id'],row['source_step'],row['simulation_time_s'],
              row['model_sha256'],row['appearance_config_sha256'])
        for key in ('rgb','depth','support','captured_state','predicted_mask','offline_visible_mask','offline_projected_mask'):
            if row[key] is not None:
                doc.writerow(['static_zero_step',key,*keys,row[key]['path'],row[key]['sha256']])
    formal={x['frame_id']:x for x in rows('raw/physical/vision/frames.jsonl')}
    def keys(row):
        return (result['source_group_id'],row['frame_uid'],row['source_step'],row['source_time_s'],
                row['capture_model_sha256'],row['appearance']['config_sha256'])
    for row in formal.values():
        for key in ('rgb','depth','support','capture_state'):
            doc.writerow(['formal_physical',key,*keys(row),'raw/physical/vision/'+row[key+'_path'],row[key+'_sha256']])
    for index,namespace,class_key in (('detections','raw/physical/vision','detector_prediction'),
                                          ('tracking_q1','raw/physical/vision','tracker_prediction')):
        for item in rows(f'{namespace}/{index}.jsonl'):
            if item['mask'] is not None:
                kind=class_key if index=='detections' else class_key+'_'+item['method']
                doc.writerow(['formal_physical',kind,*keys(formal[item['frame_id']]),
                                f"{namespace}/{item['mask']['path']}",item['mask']['sha256']])
    for item in rows('supervision/p4_evaluate/supervision/frames.jsonl'):
        for label in ('visible_mask','projected_mask'):
            record=item[label]
            doc.writerow(['formal_offline_scoring',label,*keys(formal[item['frame_id']]),
                            f"supervision/p4_evaluate/{record['path']}",record['sha256']])
