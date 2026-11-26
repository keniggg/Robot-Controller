"""Offline static crosscheck of compiled mesh separation from target and worktop.
The projection gap is a lower bound along the reported separating direction.
Positive values prove separation of the mesh vertices' convex hull and box.
"""
import json
from native_prepare import ROOT, MODEL, ref, read, save, model_and_nominal


def run():
    config = ROOT/'configs/native_query_AB.json'
    analysis = []
    for pose in read(config)['ordered_pose_vectors']:
        mj,np,m,d,names = model_and_nominal()
        d.qpos[:6]=pose['q']
        mj.mj_forward(m,d)
        for finger in ['Link7','Link8']:
            geoms=[i for i in range(m.ngeom) if m.body(m.geom_bodyid[i]).name==finger and m.geom_contype[i]]
            assert len(geoms)==1
            g=geoms[0]; mesh=m.geom_dataid[g]
            first=m.mesh_vertadr[mesh]
            vertices=m.mesh_vert[first:first+m.mesh_vertnum[mesh]].astype(float)
            rot=d.geom_xmat[g].reshape(3,3)
            vertices = vertices @ rot.T + d.geom_xpos[g]
            for name in ('target_obb','carton_work_support_geom'):
                b=m.geom(name).id
                axes=d.geom_xmat[b].reshape(3,3)
                local=(vertices-d.geom_xpos[b]) @ axes
                half=m.geom_size[b]
                gaps=np.maximum(local.min(0)-half, -half-local.max(0))
                best=int(np.argmax(gaps))
                samples=[]
                for dm in (1.,.1,.01,.004,.003,.002,.001):
                    ft=np.zeros(6)
                    gap=float(mj.mj_geomDistance(m,d,b,g,dm,ft))
                    samples.append(dict(distmax_m=dm,reported_distance_m=gap,
                        cap_returned=bool(gap==dm),fromto=ft.tolist()))
                analysis.append(dict(pose=pose['id'],finger=finger,work_or_target=name,mesh_id=int(mesh),geom_id=int(g),
                    box_axis_projection_gap_m=gaps.tolist(),separating_axis=best,lower_bound_if_positive_m=float(max(0.,gaps[best])),
                    mesh_vertex_min_z_m=float(vertices[:,2].min()),mesh_count=len(vertices),raw_geomDistance=samples))
    save(ROOT/'results/native_distance_audit.json',dict(geometry=ref(MODEL),config=ref(config),rows=analysis,
        method='transform entire compiled mesh into world then box local orthonormal coordinates. Each positive projected interval gap is an exact lower bound for that frozen discretized mesh/box, within floating point. No gap on these three axes is inconclusive. No sensor or new motion.'))
if __name__=='__main__':
    run()

