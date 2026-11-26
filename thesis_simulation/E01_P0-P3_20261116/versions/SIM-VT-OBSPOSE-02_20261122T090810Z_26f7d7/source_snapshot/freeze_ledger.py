"""Join robot and camera geometry by actual six-joint endpoint and freeze the evidence manifest."""
import csv
import json
import re
from urllib.parse import unquote
from archive_recovery import D,P,R,Y,I,read,table,save,geom_module,set_scene,sha
from compare_designs import rows

def main():
    g=geom_module()
    trace=D/'raw/independent_settled/trajectory.jsonl'
    last=json.loads(trace.read_bytes().splitlines()[-1]);set_scene(g,last)
    native=rows('kinematics/native_candidate_audit.csv')
    full=[]
    for n in native:
        q=json.loads(n['q_rad']);o=g.physical(g.np.array(q))
        vector=g.np.array(o['target_to_camera_unit_world'])@g.d.xmat[g.pr.body].reshape(3,3)
        full.append(dict(candidate_id=n['candidate_id'],role=n['role'],q_rad=q,finger_actual_m=json.loads(n['measured_finger_m']),
            tool_pose_FCL=json.loads(n['T_base_tool0_row_major']),target_center_world_m=last['target_pos_m'],
            target_to_camera_unit_target_frame=vector.tolist(),camera_world_m=o['camera_world_m'],
            camera_world_from_optical=o['rotation_world_from_optical_cv'],distance_m=o['range_m'],axial_m=o['axial_m'],
            full_hull_uv_px=o['full_projection_polygon_px'],bbox_width_px=o['width_px'],bbox_height_px=o['height_px'],
            in_frame_area_px2=o['in_frame_area_px2'],full_area_px2=o['full_area_px2'],fraction=o['fov_ratio'],
            fcl_valid=n['native_endpoint_valid'],world_clearance_m=n['world_clearance_m'],self_clearance_m=n['self_clearance_m'],
            collision_pairs=n['actual_collision_pairs'],planning_state=n['path_status'],native_endpoint_sha256=n['endpoint_sha256']))
    assert len(full)==67 and len({r['candidate_id'] for r in full})==67
    save('kinematics/registered_endpoint_catalog.json',dict(scope='counterfactual FK on the real terminal state; independent FCL reads',units='radians, metres, pixels',candidates=full))
    required=['audit/input_recovery.csv','audit/camera_reuse.json','audit/figure_rebuild.json','geometry/geometric_input_verification.csv',
              'raw/independent_settled/trajectory.jsonl','raw/independent_settled/physically_settled_initial_state.json',
              'raw/independent_settled/measured_camera_audit.json','audit/init/independent_camera_settled/readback.json',
              'configs/design_search.json','configs/B_search_interior.json','configs/strict_window_line_refinement.json',
              'figures/figure_manifest.json','plans/native_directed_paths.csv','kinematics/registered_endpoint_catalog.json',
              'kinematics/native_candidate_audit.csv','kinematics/native_acceptance.json','source_snapshot/README_Windows手动交接.md']
    required+=sorted(str(p.relative_to(D)) for d in ('results','reports','geometry') for p in (D/d).glob('*') if p.is_file())
    required+=sorted(str(p.relative_to(D)) for p in (D/'source_snapshot').glob('*.py'))
    reports=[p for p in (D/'reports').glob('*.md')]
    broken=[]
    for f in reports:
        for ref in re.findall(r'\[[^\]]+\]\(([^)]+)\)',f.read_text()):
            if ref.startswith(('https://','http://','#')):continue
            link=(f.parent/unquote(ref.split('#')[0])).resolve()
            if not link.is_file():broken.append([f.name,ref])
    assert not broken,broken
    decision=read(D/'results/decision.json')
    obj=dict(task='SIM-VT-OBSPOSE-02',version=D.name,study='settling-robust near-contact wrist projection design; native path precheck',
             previous_versions=[p.name for p in [P,Y,R,I]],prior_hash_ledgers={p.name:sha(p/'SHA256SUMS') for p in [P,Y,R,I]},
             original_model_sha256=sha(R/'models/frozen_scene/model.xml'),previous_protocol_sha256=sha(P/'configs/geometric_match_protocol.json'),
             sources='audit/input_recovery.csv',scientific_decision=decision,endpoint_catalog='kinematics/registered_endpoint_catalog.json',
             candidate_endpoint_count=len(full),formal_motion=False,diagram_manifest='figures/figure_manifest.json',
             file_sha256={n:sha(D/n) for n in sorted(set(required))})
    save('experiment_manifest.json',obj)
    print('Verified',len(reports),'reports with local links;',len(full),'endpoints;',len(obj['file_sha256']),'primary files')
if __name__=='__main__':main()
