"""Apply the analytical projected-fraction bound at a fresh nominal-scene FK pose.
The deterministic test samples camera transforms algebraically. It does not render them.
"""
from pathlib import Path
import json, sys, math
import numpy as np
import geometric_pair as geom
from projection_bound import projected_bound, polygon, intersect, area

def rotate(unit_axis,angle):
    kx,ky,kz=unit_axis
    k=np.array([[0.,-kz,ky],[kz,0.,-kx],[-ky,kx,0.]])
    return np.eye(3)+math.sin(angle)*k+(1-math.cos(angle))*(k@k)

def test(vertices,center,K,limits,proof):
    rng=np.random.default_rng(481)
    frame=np.array([[-.5,-.5],[K['width']-.5,-.5],[K['width']-.5,K['height']-.5],[-.5,K['height']-.5]])
    max_measured=0.
    boxes=np.array(proof['intervals_uv'])
    for i in range(512):
        axis=rng.normal(size=3);axis/=np.linalg.norm(axis)
        ray_axis=np.cross(center,axis);ray_axis/=np.linalg.norm(ray_axis)
        r=np.linalg.norm(center)
        v=rotate(ray_axis,rng.uniform(-limits[1],limits[1]))@center*(1+rng.uniform(-limits[0],limits[0])/r)
        coords=(vertices + (v-center))@rotate(axis,rng.uniform(-limits[2],limits[2]))
        uv=coords[:,:2]/coords[:,2,None]*[K['fx'],K['fy']]+[K['cx'],K['cy']]
        assert np.all((uv >= boxes[:,:,0]) & (uv <= boxes[:,:,1]))
        hull=polygon(uv)
        ratio=area(intersect(hull,frame))/area(hull)
        assert ratio<=proof['upper_inframe_fraction']+1e-10
        max_measured=max(ratio,max_measured)
    return dict(n=512,seed=481,max_fraction_in_check=max_measured,scope='algebra-only consistency test, not a planning or exposure sample')

def main():
    D=Path(__file__).resolve().parents[1]
    cfg=json.loads((D/'configs/geometric_match_protocol.json').read_text())
    q=geom.qlate
    p,r=geom.pose(q,True)
    verts=(geom.vertices-p)@r
    center=(geom.tar-p)@r
    K=dict(zip(('fx','fy','cx','cy','width','height'),geom.pr.k))
    K['near_m'],K['far_m']=map(float,geom.pr.depth_range)
    limits=[cfg['range_delta_max_m'],math.radians(cfg['target_fixed_frame_view_direction_max_deg']), math.radians(cfg['world_camera_rotation_max_deg'])]
    data=projected_bound(verts,center,K,limits)
    actual=geom.pr.sample(geom.d)
    assert abs(data['reference_fraction']-actual['fov_ratio'])<1e-9
    data.update(A_q_rad=q.tolist(),camera_world_m=p.tolist(),target_world_m=geom.tar.tolist(),center_optical_m=center.tolist(),
       box_and_skin_optical_m=verts.tolist(),K=K,sampling_check=test(verts,center,K,limits,data),
       scope='Nominal-scene A from f1391 six-arm-angle geometry only; all B respecting three pose budgets with the same rigid carton. No assumption on any B trajectory or detector. No workspace-wide claim.',
       conservative_upper_with_roundoff=(data['max_area_inside_px2']+.01)/(data['max_area_inside_px2']+.01+max(0.,data['min_area_outside_px2']-.01)))
    out=Path(sys.argv[1]) if len(sys.argv)>1 else D/'results/proposal_A_bound.json'
    out.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
