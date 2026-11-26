"""Analytic bounds conditional on each qualified A at the recorded resting heights."""
import csv
import json
import math
from archive_recovery import D,P,read,save,set_scene,sha,table,geom_module

def main():
    g=geom_module()
    from projection_bound import projected_bound
    pool=read(D/'geometry/A_exploration_poses.json')
    with (D/'geometry/A_search.csv').open(encoding='utf-8-sig') as f:
        eligible=[r['candidate_id'] for r in csv.DictReader(f) if r['stable_A']=='True' and r['near_limit']=='True' and r['static_clear']=='True']
    protocol=read(P/'configs/geometric_match_protocol.json')
    limits=[protocol['range_delta_max_m'],math.radians(protocol['target_fixed_frame_view_direction_max_deg']),
            math.radians(protocol['world_camera_rotation_max_deg'])]
    intr=dict(zip(('fx','fy','cx','cy','width','height'),g.pr.k))
    intr.update(near_m=g.pr.depth_range[0],far_m=g.pr.depth_range[1])
    path=D/'raw/independent_settled/trajectory.jsonl'
    trace=[json.loads(line) for line in path.read_bytes().splitlines()]
    prior=D/'geometry/new_A_upper_bound.json';reference=read(prior)
    out=[]
    for r in trace:
        if not r['stable_sample']:continue
        set_scene(g,r)
        for name in eligible:
            pos,axes=g.pose(g.np.array(pool[name]['q_rad']))
            proof=projected_bound((g.vertices-pos)@axes,(g.tar-pos)@axes,intr,limits)
            u=proof['max_area_inside_px2']+.01
            lower=max(0,proof['min_area_outside_px2']-.01)
            upper=u/(u+lower)
            out.append(dict(candidate=name,step=r['step'],z_mm=r['target_pos_m'][2]*1000,
                            A_fraction=proof['reference_fraction'],B_upper=upper,U_inside_px2=u,L_outside_px2=lower))
            if r['step']==128 and name==reference['selected_A_id']:
                assert abs(upper-reference['conservative_upper_with_roundoff'])<1e-11
    table('geometry/eligible_A_bounds.csv',out)
    data={name:{'min_bound':min(x['B_upper'] for x in out if x['candidate']==name),
                'max_bound':max(x['B_upper'] for x in out if x['candidate']==name),
                'terminal_bound':next(x['B_upper'] for x in out if x['step']==128 and x['candidate']==name)}
          for name in eligible}
    save('results/eligible_A_bounds.json',dict(conditioned_on=eligible,stable_steps=sum(r['stable_sample'] for r in trace),
         results=data,trajectory_sha256=sha(path),upstream_bound_code_sha256=sha(P/'source_snapshot/projection_bound.py'),
         scope='finite family of qualified A and discrete recorded stable target states; analytic across all consistent B for each reference'))
    print(data)
if __name__=='__main__':main()
