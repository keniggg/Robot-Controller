"""Join the prespecified candidate prefix and actual isolated receipts."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil


def read(p):
    return json.loads(p.read_bytes())


def save(p, value):
    with p.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def run(root):
    def ref(path):
        return dict(path=path.relative_to(root).as_posix(), sha256=hashlib.sha256(path.read_bytes()).hexdigest())

    sources = root/'configs/candidate_sources.json'
    config = read(sources)
    p1 = root/'raw/p1/p1_result.json'
    if read(p1)['status'] != 'P1_CONTRASTS_PASS':
        raise ValueError('Historical comparisons still block P2')
    rows = []
    selected = None
    for case in config['candidates']:
        name = case['candidate_id']
        group = root/'raw'/('p2_'+name+'_geometry')
        geom_path = group/'candidate_geometry_receipt.json'
        if not geom_path.is_file():
            raise FileNotFoundError('Missing completed prescribed candidate '+name)
        geom = read(geom_path)
        if geom['candidate_id'] != name or geom['physics_steps'] or geom['ctrl_writes'] or geom['native_plan_queries']:
            raise ValueError('Geometry record exceeds the static candidate scope')
        if geom['candidate_sources_sha256'] != ref(sources)['sha256'] or geom['p1_reproduction_sha256'] != ref(p1)['sha256']:
            raise ValueError('Unbound geometry result')
        if not read(group/'isolation_result.json')['passed']:
            raise ValueError('Original isolation has not passed for '+name)
        entry = dict(candidate_id=name, historical_source_group_id=case['trial_id'],
            historical_frame_id=case['frame_id'], historical_step=case['source_step'],
            historical_time_s=case['source_time_s'], historical_confidence=case['historical_detection_confidence'],
            native_geometry=geom['status'], geometry=ref(geom_path),
            camera_goal_position_error_m=geom.get('camera_goal_position_error_m'),
            camera_goal_rotation_error_rad=geom.get('camera_goal_rotation_error_rad'),
            native_robot_world_min_m=geom.get('native_candidate_world_distance_m'),
            native_self_min_m=geom.get('native_candidate_self_distance_m'),
            status='GEOMETRY_NOT_ADMITTED')
        if geom['status'] == 'CANDIDATE_GEOMETRY_PASS':
            preview = root/'raw'/('p2_'+name+'_preview')
            evaluation = root/'raw'/('p2_'+name+'_score')
            for stage in (preview, evaluation):
                if not read(stage/'isolation_result.json')['passed']:
                    raise ValueError('Original isolation has not passed for '+str(stage))
            q = evaluation/'candidate_qualification.json'
            scored = read(q)
            frame = json.loads((preview/'vision/frames.jsonl').read_bytes().strip())
            rgb = preview/'vision'/frame['rgb_path']
            if (scored['native_geometry_sha256'] != ref(geom_path)['sha256']
                    or scored['raw_rgb_hash'] != ref(rgb)['sha256']
                    or scored['candidate_state_sha256'] != geom['candidate_state_sha256']
                    or scored['new_mj_steps'] or scored['ctrl_write_calls']):
                raise ValueError('Static scoring provenance differs')
            entry.update(status=scored['status'], frozen_detection_status=scored['frozen_detection_status'],
                mask_iou=scored['mask_iou'], visible_carton_px=scored['visible_carton_px'],
                projected_carton_px=scored['projected_carton_px'], preview_rgb=ref(rgb), qualification=ref(q),
                preview_run_id=frame['run_id'], preview_frame_id=frame['frame_id'],
                preview_source_step=frame['source_step'], preview_sim_time_s=frame['source_time_s'],
                effective_stage='candidate_preview', counts_as_formal_exposure=False,
                raw_legacy_phase_flag=frame['formal_run_exposure'])
            if entry['status'] == 'CANDIDATE_QUALIFIED':
                selected = q
        rows.append(entry)
        if selected:
            break
    if selected:
        shutil.copyfile(selected,root/'plans/selected_candidate.json')
    summary = dict(status='CANDIDATE_QUALIFIED' if selected else 'HISTORICAL_GEOMETRY_MIGRATED_BUT_VISUAL_GATE_BLOCKED',
        candidates=rows, prescribed_candidate_count=len(config['candidates']), actual_candidate_count=len(rows),
        geometric_passes=sum(r['native_geometry']=='CANDIDATE_GEOMETRY_PASS' for r in rows),
        current_scene_qualified=sum(r['status']=='CANDIDATE_QUALIFIED' for r in rows),
        current_scene_static_previews=sum('preview_rgb' in r for r in rows),
        p3_authorized_by_this_gate=bool(selected), formal_exposures=0,
        source_list=ref(sources), new_mj_steps=0, control_write_calls=0)
    save(root/'results/p2_summary.json',summary)
    values=('candidate_id','historical_source_group_id','historical_frame_id','historical_step','historical_time_s',
        'historical_confidence','native_geometry','camera_goal_position_error_m','camera_goal_rotation_error_rad',
        'native_robot_world_min_m','native_self_min_m','visible_carton_px','projected_carton_px',
        'frozen_detection_status','mask_iou','status')
    with (root/'results/p2_candidate_table.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=values)
        writer.writeheader()
        writer.writerows({k:r.get(k) for k in values} for r in rows)
    print(summary['status'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
