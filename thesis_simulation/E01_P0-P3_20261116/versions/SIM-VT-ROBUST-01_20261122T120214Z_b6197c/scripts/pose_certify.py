"""Check the selected endpoints using exact boundary triangles and independent separation witnesses."""
import ctypes as ct
import csv
from pathlib import Path
import sys
import numpy as np
from pose_search import D,P,R,TRACK,read,verify,sha,save,frozen
def main():
    ab=read(D/'candidate_poses/shortlist.json')
    s=read(P/'audit/init/independent_camera_settled/observed_start.json')
    route=P/'plans/fcl_frozen_AB/route_summary.json'
    for path in (route,P/'plans/fcl_frozen_AB/endpoint_A_result.json',P/'plans/fcl_frozen_AB/endpoint_B_result.json',TRACK/'source_snapshot/convex_pair.py',TRACK/'source_snapshot/distance_bvh.cpp',TRACK/'source_snapshot/distance_bvh.so'):
        verify(path)
    sys.path.insert(0,str(TRACK/'source_snapshot'))
    import convex_pair as k
    m=k.mj.MjModel.from_xml_path(str(R/'models/frozen_scene/model.xml'));data=k.mj.MjData(m)
    poses=[ab['original_A'],ab['original_B'],*ab['candidates']]
    lib=ct.CDLL(str(TRACK/'source_snapshot/distance_bvh.so'))
    lib.build.argtypes=[k.P_D,ct.c_int,k.P_I,ct.c_int,k.P_D,ct.c_int,k.P_I,ct.c_int];lib.build.restype=ct.c_void_p
    lib.pair_distance.argtypes=[ct.c_void_p,k.P_D,k.P_D,k.P_D];lib.pair_distance.restype=ct.c_double
    lib.release.argtypes=[ct.c_void_p];lib.release.restype=None
    boxes={name:m.geom(name).id for name in ['target_obb','carton_work_support_geom']}
    rows=[]
    for fn in ['Link7','Link8']:
        gi,=[i for i in range(m.ngeom) if m.geom_bodyid[i]==m.body(fn).id and (m.geom_contype[i] or m.geom_conaffinity[i])]
        mesh=m.geom_dataid[gi];start=m.mesh_vertadr[mesh]
        vertices,faces=k.hull(m.mesh_vert[start:start+m.mesh_vertnum[mesh]].astype(float))
        for bn,bi in boxes.items():
            bv,bf=k.hull(np.array([[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]])*m.geom_size[bi])
            obj=lib.build(vertices,len(vertices),faces,len(faces),bv,len(bv),bf,len(bf));assert obj
            try:
                for pose in poses:
                    data.qpos[:]=np.r_[pose['q_rad'],ab['nominal_finger_ref'],ab['target_free_qpos']]
                    k.mj.mj_kinematics(m,data)
                    x=k.tf(data.geom_xpos[gi],data.geom_xmat[gi]); y=k.tf(data.geom_xpos[bi],data.geom_xmat[bi])
                    wit=np.zeros((2,3));dist=lib.pair_distance(obj,x,y,wit); assert dist>1e-6
                    n=(wit[0]-wit[1])/dist
                    lo=np.min(k.moved(vertices,x)@n)-np.max(k.moved(bv,y)@n)
                    if abs(lo-dist)>1e-8:
                        diff=k.ConvexHull((k.moved(vertices,x)[:,None,:]-k.moved(bv,y)[None,:,:]).reshape(-1,3));assert diff.equations[:,3].max()>0
                        sep=k.origin_distance(diff);method='independent difference-body surface and RSS-BVH distance'
                    else:
                        sep=lo;method='separating support plane and nearest boundary points'
                    lb=pose['pair_lower_bounds'][fn+'__'+bn+'_lower_m']
                    assert abs(sep-dist)<1e-8 and lb<=dist+1e-9
                    rows.append(dict(pose_id=pose['name'],finger=fn,scene_geom=bn,clearance_m=dist,box_axis_lower_bound_m=lb,independent_check_m=sep,certificate_gap_m=abs(dist-sep),method=method,witness_finger_world_m=wit[0].tolist(),witness_box_world_m=wit[1].tolist()))
            finally:lib.release(obj)
    with (D/'geometry/selected_finger_distances.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    orig=read(route)['endpoints']
    old=read(TRACK/'candidate_trajectories/fixed_endpoint_A.json')
    origRow=next(r for r in rows if r['pose_id']=='ORIGINAL_A' and r['finger']=='Link8' and r['scene_geom']=='target_obb')
    assert abs(origRow['clearance_m']-old['nominal_m'])<1e-8
    save(D/'geometry/source_endpoint_crosscheck.json',dict(sources=frozen,nominal_fingers_m=ab['nominal_finger_ref'],original_native_checked_finger_state_m=orig['A']['finger_positions_m'],original_native_A=orig['A'],original_native_B=orig['B'],previous_same_finger_reference_link8_carton_nominal_m=old['nominal_m'],current_link8_carton_nominal_m=origRow['clearance_m'],analysis_samples=len(rows),geometry_only=True))
    print('verified exact distances for',len(rows),'pairs')
if __name__=='__main__':main()