"""Portable readback of the core evidence in a previously extracted OBSPOSE archive."""
import csv, json, math, hashlib
from pathlib import Path
def stats(root):
    def load(rel):return json.loads((root/rel).read_bytes())
    def csv_rows(rel):
        with (root/rel).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    stage=load('results/acceptance.json')
    historic=csv_rows('results/historical_controls.csv')
    assert {int(x['frame_id']) for x in historic}=={303,304,411,975,1391,*range(1411,1424)}
    assert len(historic)==18 and sum(map(lambda r:int(r['finite_decoded']),historic))==113400
    assert sum(r['legal_anchor']=='True' for r in historic)==4
    actual=csv_rows('results/exposure_manifest.csv')
    assert len(actual)==stage['formal_exposures']
    assert len({r['frame_id'] for r in actual})==len(actual)
    compare=load('configs/geometric_match_protocol.json')
    bound=load('results/proposal_A_bound.json')
    upper=(bound['max_area_inside_px2']+.01)/(bound['max_area_inside_px2']+.01+max(0.,bound['min_area_outside_px2']-.01))
    assert abs(upper-bound['conservative_upper_with_roundoff'])<1e-12
    assert upper<compare['B_min_fov'] and compare['A_bottom_fov_range'][0]<=bound['reference_fraction']<=compare['A_bottom_fov_range'][1]
    assert len(csv_rows('results/status_matrix.csv'))==16
    nominal=load('plans/geometric_selected_pair.json')
    actual_pair=load('results/geometric_settled_readback.json')
    assert all(nominal['match']['checks'].values())
    assert {k for k,v in actual_pair['match']['checks'].items() if not v}=={'A'}
    for pair in (nominal,actual_pair):
        for name in ('A','B'):
            pose=pair[name]
            assert math.isclose(pose['in_frame_area_px2']/pose['full_area_px2'],pose['fov_ratio'],abs_tol=1e-12)
            assert pose['q_rad']==nominal[name]['q_rad']
    assert compare['A_bottom_fov_range'][0]<=nominal['A']['fov_ratio']<=compare['A_bottom_fov_range'][1]<actual_pair['A']['fov_ratio']
    assert min(nominal['B']['fov_ratio'],actual_pair['B']['fov_ratio'])>=compare['B_min_fov']
    settle=load('raw/independent_settled/settling_result.json')
    restore=load('audit/init/independent_camera_settled/readback.json')
    trace=(root/'raw/independent_settled/trajectory.jsonl').read_bytes()
    assert hashlib.sha256(trace).hexdigest()==settle['trajectory']['sha256']
    steps=[json.loads(line) for line in trace.splitlines()]
    assert [r['step'] for r in steps]==list(range(stage['preparatory_mujoco_steps']+1))
    assert all(r['active_support'] and not r['unexpected_pairs'] for r in steps[1:])
    stable=[r['step'] for r in steps if r['stable_sample']]
    assert stable==list(range(settle['stable_window_step_start'],settle['stable_window_step_end']+1))
    assert len(stable)==stage['actual_steady_samples']==steps[-1]['stable_streak']
    assert actual_pair['target_pos_m']==steps[-1]['target_pos_m']
    assert restore['passed'] and restore['integrated_readback_bit_exact'] and not restore['new_mj_step_calls']
    for name,sha in [('plans/geometric_selected_pair.json',actual_pair['frozen_pose_sha256']),
        ('audit/init/independent_camera_settled/observed_start.json',actual_pair['settled_source_sha256']),
        ('raw/independent_settled/physically_settled_initial_state.json',restore['original_state']['sha256'])]:
        assert hashlib.sha256((root/name).read_bytes()).hexdigest()==sha,name
    f=load('figures/figure_manifest.json')
    assert len(f['figures'])>=5
    for record in f['figures']:
        for a in record['artifacts']:
            file=root/a['path']
            if file.exists():
                assert hashlib.sha256(file.read_bytes()).hexdigest()==a['sha256'],file
    if stage['formal_trials']==0:
        assert stage['formal_exposures']==stage['formal_yolo_forwards']==stage['formal_mujoco_steps']==0
        assert not csv_rows('results/detector_stage_audit.csv')
        assert all(r['n_exposures']=='0' for r in csv_rows('results/ab_metrics.csv'))
        assert all(r['n']=='0' for r in csv_rows('results/formal_latency.csv'))
    return dict(formal_trials=stage['formal_trials'],formal_exposures=len(actual),formal_yolo_forwards=stage['formal_yolo_forwards'],
        historical_reference_frames=len(historic),historical_candidates=113400,local_A_conservative_projection_upper=upper,
        preparatory_steps=len(steps)-1,terminal_stable_samples=len(stable),
        settled_fractions={n:actual_pair[n]['fov_ratio'] for n in ('A','B')},failed_match='A',
        new_initial_state=stage['new_state_scope'],formal_M0_M6=stage['formal_M0_M6'],figure_groups=len(f['figures']))
if __name__=='__main__':
    import sys
    root=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1]
    print(json.dumps(stats(root),ensure_ascii=False,indent=2))
