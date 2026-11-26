"""Reconcile scientific eligibility with native planning on the same measured world."""
import csv
from archive_recovery import D,P,read,save,sha,table

def rows(file):
    with (D/file).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))

def get_native():
    edges={}; endpoints={}
    for fp in sorted((D/'plans').glob('*/route_summary.json')):
        result=read(fp)
        assert result['full_measured_source']['sha256']==sha(D/'audit/init/independent_camera_settled/observed_start.json')
        assert result['planning_only'] and result['physics_steps']==0
        if not read(fp.parent/'isolation_result.json')['passed']: continue
        for e in result['edges']:
            base,target=e['begin'],e['end'];key=(base,target)
            if key in edges:continue
            e=dict(e,filename=str(fp.relative_to(D)))
            if e['accepted']:
                e['world_min_mm']=min(v['continuous_world_lower_m'] for v in e['bounded_linear_geodesics'])*1000
                e['self_min_mm']=min(v['continuous_self_lower_m'] for v in e['bounded_linear_geodesics'])*1000
            edges[key]=e
        endpoints.update(result['endpoints'])
    return edges,endpoints

def main():
    window=read(D/'results/window_summary.json')['poses']; ref=read(D/'results/refinement_window.json')
    nominations=read(D/'geometry/finalists.json')
    a=nominations['A_id']; strict=ref['candidate']; op=next(v['candidate_id'] for v in nominations['candidates'] if v['role']=='operational_B90_margin')
    best=next(v['candidate_id'] for v in nominations['candidates'] if v['role']=='strict_final_step_best')
    ed,ends=get_native()
    main=ed[('start','A')]; sr=ed[('A',strict)]; oroute=ed[('A',op)]
    nominated=read(D/'geometry/B_candidate_details.json'); pr=read(D/'geometry/refinement.json')
    m1=pr['match'];m3=nominated[op]['match']
    proof=read(D/'geometry/new_A_upper_bound.json')
    a_low=window[a]['stable']['min_ratio'];a_hi=window[a]['stable']['max_ratio']
    rel=read(D/'plans/fcl_main_A_pairs/route_summary.json')
    checks=read(D/'raw/independent_settled/settling_result.json')
    def measured(id,role,bandidate,st_min,st_max,match,path,reason):
        return dict(scheme=id,mode=role,A_id=a,B_id=bandidate,A_min=a_low,A_max=a_hi,B_min=st_min,B_max=st_max,
                    B_terminal=pr['B']['fov_ratio'] if id=='scheme1' else nominated[bandidate]['B']['fov_ratio'],
                    B_conditional_upper=proof['conservative_upper_with_roundoff'] if id=='scheme1' else None,
                    range_diff_mm=match['range_delta_mm'],axial_diff_mm=match['axial_delta_mm'],SO3_deg=match['orientation_deg'],
                    target_view_deg=match['target_view_deg'],linear_scale_ratio=match['equivalent_linear_scale_ratio'],
                    horizontal_shift_px=match['delta_center_u_px'],vertical_shift_px=match['delta_center_v_px'],
                    geometry='PASS',joint_reach='PASS' if ends[bandidate]['mechanical_limits'] else 'BLOCKED',
                    native='PASS' if main['accepted'] and path['accepted'] else 'BLOCKED',
                    settled_window='PASS',world_path_lower_mm=path.get('world_min_mm'),self_path_lower_mm=path.get('self_min_mm'),
                    native_receipt=path['filename'],interpretation=reason)
    s1=measured('scheme1','strict_partial',strict,ref['stable_min'],ref['stable_max'],m1,sr,'matched partial coverage contrast; small change only')
    s3=measured('scheme3','operational_near_full',op,window[op]['stable']['min_ratio'],window[op]['stable']['max_ratio'],
        m3,oroute,'improved geometric framing under a changed wrist configuration; distance, scale and view also change')
    s2={k:'' for k in s1}
    s2.update(scheme='scheme2',mode='strict_90',A_id=a,A_min=a_low,A_max=a_hi,B_conditional_upper=proof['conservative_upper_with_roundoff'],
              geometry='BLOCKED',joint_reach='NO_FEASIBLE_B_FOR_FIXED_A',native='NOT_APPLICABLE',settled_window='BLOCKED',
              interpretation='necessary geometry excludes >=0.90 for frozen A; no trajectory exists for that target condition')
    assert min(s1['B_min'],s3['B_min'])>=.2 and ref['n_match_near_stable']==101
    assert window[op]['stable']['B_at_least90']==101 and s2['B_conditional_upper']<.90
    decision='scheme3' if s3['native']=='PASS' else ('scheme1' if s1['native']=='PASS' else None)
    table('results/schemes.csv',[s1,s2,s3])
    native_rows=[]
    labels=[('start','A','Start to A'),('A',best,'A to terminal best'),('A',strict,'A to strict B'),
            ('A',op,'A to operational B'),('previous_A','corrected_A','Prior A micro-correction')]
    for begin,end,legend in labels:
        e=ed[begin,end]
        native_rows.append(dict(label=legend,begin=begin,end=end,native_pass=e['accepted'],endpoint_world_mm=ends[end]['world_min_m']*1000,
            self_endpoint_mm=ends[end]['self_min_m']*1000,continuous_world_mm=e.get('world_min_mm'),continuous_self_mm=e.get('self_min_mm'),
            native_receipt=e['filename'],planning_only=True))
    table('results/selected_path_evidence.csv',native_rows)
    save('results/decision.json',dict(task='SIM-VT-OBSPOSE-02',planned_only=True,decision='GEOMETRY_AND_NATIVE_PRECHECK_COMPLETE',
        preparatory_steps=checks['steps'],formal_steps=0,formal_trials=0,rgbd_exposures=0,yolo_forwards=0,renders=0,
        hardware=0,robot_carton_contact=0,gripper_close=0,tactile_captures=0,training=0,formal_M0_M6='HOLD',
        recommended_scheme=decision,recommended_B=op if decision=='scheme3' else strict if decision else None,
        A_id=a,stable_samples=101,near_distance_m=nominations['A']['range_m'],conditional_upper=s2['B_conditional_upper'],
        terminal_only_B_best=nominated[best]['B']['fov_ratio'],full_window_finite_best_min=s1['B_min'],
        achieved_B_is_lower_bound=True,formal_observation_permission=False,new_independent_source_groups=1,
        distinct_dynamics_profiles_in_parent_and_new=1,new_state_identity=checks['snapshot']['sha256'],
        evidence={n:sha(D/n) for n in ['configs/design_search.json','geometry/new_A_frozen.json','geometry/refinement.json','raw/independent_settled/trajectory.jsonl',
            'geometry/new_A_upper_bound.json','results/window_summary.json','results/refinement_window.json','results/schemes.csv','results/selected_path_evidence.csv']}))
    print(decision,strict,op,[(r['label'],r['continuous_world_mm']) for r in native_rows])

if __name__=='__main__':main()
