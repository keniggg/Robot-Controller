"""Per-step conditional FK on the actual newly settled object, with separate world and camera states."""
import csv
import json
from archive_recovery import D,P,read,save,sha,table,geom_module,set_scene

def main():
    g=geom_module()
    src=D/'raw/independent_settled/trajectory.jsonl'
    rows=[json.loads(k) for k in src.read_bytes().splitlines()]
    parent_rows=[json.loads(k) for k in (P/'raw/independent_settled/trajectory.jsonl').read_bytes().splitlines()]
    assert [r['step'] for r in rows]==list(range(len(parent_rows)))==list(range(129))
    deterministic_fields=['robot_qpos','target_pos_m','target_quaternion_wxyz','simulated_seconds','active_support','support_force_up_n','stable_sample']
    assert all(all(a[k]==b[k] for k in deterministic_fields) for a,b in zip(rows,parent_rows))
    nomination=read(D/'geometry/finalists.json')
    old=read(P/'plans/geometric_selected_pair.json')
    aux=read(D/'geometry/aux_far.json')
    ids={nomination['A_id']:nomination['A_q_rad'],**{v['candidate_id']:v['q_rad'] for v in nomination['candidates']},
            'old_far_A':old['A']['q_rad'],'old_far_B':old['B']['q_rad'],'aux_far22':aux['corrected']['q_rad']}
    roles={name:[n['role'] for n in nomination['candidates'] if n['candidate_id']==name] for name in ids}
    roles[nomination['A_id']]=['near_A']
    metrics={k:[] for k in ids};details={}; allrows=[]
    for r in rows:
        set_scene(g,r)
        models={name:g.physical(g.np.array(q)) for name,q in ids.items()}
        for name,p in models.items():
            main_a=nomination['A_id'] if not name.startswith(('old_','aux_')) else 'old_far_A'
            cmp=g.match(models[main_a],p)
            box=p['box_uvuv']; w,h=g.pr.k[-2:]
            nonsupport=[x for x in p['static_geom_contacts'] if set(x[:2])!={'target_obb','carton_work_support_geom'}]
            row=dict(step=r['step'],sim_s=r['simulated_seconds'],stable=int(r['stable_sample']),id=name,z_mm=1000*r['target_pos_m'][2],
                ratio=p['fov_ratio'],height_px=p['height_px'],width_px=p['width_px'],
                full_area_px2=p['full_area_px2'],in_frame_area_px2=p['in_frame_area_px2'],center_v_px=p['target_center_uv_px'][1],
                center_u_px=p['target_center_uv_px'][0],range_mm=p['range_m']*1000,axial_mm=p['axial_m']*1000,
                bottom_only=int(box[0]>=-.5 and box[1]>=-.5 and box[2]<=w-.5 and box[3]>h-.5),
                strict_similarity=int(all(c for k,c in cmp['checks'].items() if k not in ('A','B'))),
                pair_delta_range_mm=cmp['range_delta_mm'],pair_delta_axial_mm=cmp['axial_delta_mm'],
                pair_delta_rotation_deg=cmp['orientation_deg'],pair_delta_view_deg=cmp['target_view_deg'],
                pair_equivalent_scale_ratio=cmp['equivalent_linear_scale_ratio'],pair_deltau_px=cmp['delta_center_u_px'],
                pair_deltav_px=cmp['delta_center_v_px'],unexpected_static_contacts=len(nonsupport))
            metrics[name].append(row);allrows.append(row)
        if r['step'] in (0,28,128):
            details[str(r['step'])]=dict(poses=models,actual_target_position_m=r['target_pos_m'],actual_target_quaternion_wxyz=r['target_quaternion_wxyz'],
                                     actual_fingers_m=r['robot_qpos'][6:8],actual_arm_rad=r['robot_qpos'][:6])
    t='geometry/per_step_conditional_projections.csv'
    table(t,allrows);save('kinematics/phase_endpoint_states.json',details)
    def summary(part):
        vals=[x['ratio'] for x in part]
        return dict(n=len(vals),min_ratio=min(vals),max_ratio=max(vals),bottom_only_count=sum(x['bottom_only'] for x in part),
                    A_in20_24=sum(.20<=v<=.24 for v in vals),A_in21p5_22p5=sum(.215<=v<=.225 for v in vals),
                    B_at_least90=sum(v>=.90 for v in vals),similarity_pass=sum(x['strict_similarity'] for x in part),
                    any_unexpected_contacts=sum(x['unexpected_static_contacts']>0 for x in part),
                    max_range_mm=max(x['pair_delta_range_mm'] for x in part),max_z_mm=max(x['pair_delta_axial_mm'] for x in part),
                    max_so3_deg=max(x['pair_delta_rotation_deg'] for x in part),max_view_deg=max(x['pair_delta_view_deg'] for x in part))
    report={}
    for name,series in metrics.items():
        report[name]=dict(roles=roles[name],nominal=series[0]['ratio'],terminal=series[-1]['ratio'],
             observed_all=summary(series),transient=summary(series[1:28]),stable=summary(series[28:]),
             margin_to_A_edges_pp=min(min(x['ratio']-.2,.24-x['ratio']) for x in series[28:])*100,
             margin_to_B90_pp=min(x['ratio']-.90 for x in series[28:])*100)
    save('results/window_summary.json',dict(trajectory_sha256=sha(src),old_trace_sha256=sha(P/'raw/independent_settled/trajectory.jsonl'),
         source_group_id=rows[-1]['source_group_id'],steps=128,stable_step_range=[28,128],stable_samples=101,
         exact_replay_fields=deterministic_fields,distinct_observed_dynamics_profiles=1,
         poses_held_as_counterfactual_fk=True,evaluated_steps=list(range(129)),poses=report,table=t))
    print({k:(v['nominal'],v['stable']['min_ratio'],v['terminal']) for k,v in report.items()})
if __name__=='__main__':main()
