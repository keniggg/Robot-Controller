"""Conservative, pose-independent bound for B conditional on one specified A.

Observability geometry only. No simulated state, image manipulation or model inference.
XYZ must contain the rigid carton's complete side-box/skin support vertices in A optical axes.
"""
import itertools
import math
import numpy as np
from scipy.spatial import ConvexHull

def polygon(vertices):
    points = np.unique(np.asarray(vertices, float), axis=0)
    return points[ConvexHull(points).vertices] if len(points) > 2 else points

def area(poly):
    if len(poly) < 3:
        return 0.
    a = np.asarray(poly)
    return abs(a[:,0] @ np.roll(a[:,1], -1) - a[:,1] @ np.roll(a[:,0], -1)) / 2

def cut(poly, normal, offset):
    """Intersection with normal @ point <= offset."""
    out = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        va, vb = np.dot(a, normal) - offset, np.dot(b, normal) - offset
        if va <= 0:
            out.append(a)
        if (va <= 0) != (vb <= 0):
            out.append(a + va/(va-vb)*(b-a))
    return np.asarray(out).reshape(-1,2)

def intersect(lhs, rhs):
    """rhs is convex and counter-clockwise."""
    result = lhs
    for a,b in zip(rhs,np.roll(rhs,-1,axis=0)):
        edge = b-a
        normal = np.array([edge[1],-edge[0]])
        result = cut(result, normal, normal@a)
    return result

def projected_bound(vertices,center,K,limits):
    distance_limit, ray_limit_rad, attitude_limit_rad = limits
    distance = np.linalg.norm(center)
    camera_displacement = math.sqrt(distance_limit**2 +
        4*distance*(distance+distance_limit)*math.sin(ray_limit_rad/2)**2)
    per_vertex = camera_displacement + 2*np.linalg.norm(vertices,axis=1)*math.sin(attitude_limit_rad/2)
    z = vertices[:,2]
    if np.any(z <= per_vertex + K['near_m']) or np.any(z + per_vertex >= K['far_m']):
        raise ValueError("Bound crosses the near/far clip; projection proof inapplicable")
    boxes=[]
    for i,point in enumerate(vertices):
        # Extremal slopes are tangents from the origin to the section disk.
        dz=per_vertex[i]
        intervals=[]
        for component, f, c in ((point[0], K['fx'],K['cx']),(point[1],K['fy'],K['cy'])):
            root = dz * math.sqrt(component**2+point[2]**2-dz**2)
            den=point[2]**2-dz**2
            intervals.append([f*(component*point[2]-root)/den+c-1e-5,
                              f*(component*point[2]+root)/den+c+1e-5])
        boxes.append(intervals)
    bounds=np.asarray(boxes)
    csets = [np.column_stack((bounds[:,0,x],bounds[:,1,y])) for x,y in itertools.product(range(2),repeat=2)]
    outer=polygon(np.vstack(csets))
    # For every direction n, pick the same minimizing corner of each vertex box.
    # The support of its corner hull underestimates the real hull's support in n.
    # An element of all four corner hulls therefore belongs to the real hull.
    inner=polygon(csets[0])
    for a in csets[1:]:
        inner=intersect(inner,polygon(a))
    w,h=K['width'],K['height']
    image=np.asarray([[-.5,-.5],[w-.5,-.5],[w-.5,h-.5],[-.5,h-.5]])
    nmax=area(intersect(outer,image))
    outmin=max(0.,area(inner)-area(intersect(inner,image)))
    uv=vertices[:,:2]/z[:,None]*[K['fx'],K['fy']]+[K['cx'],K['cy']]
    actual=polygon(uv)
    return dict(distance_limit_m=distance_limit,relative_view_ray_limit_deg=math.degrees(ray_limit_rad),
       camera_SO3_limit_deg=math.degrees(attitude_limit_rad),max_optical_center_displacement_m=camera_displacement,
       vertex_uncertainty_radius_m=per_vertex.tolist(),reference_fraction=area(intersect(actual,image))/area(actual),
       max_area_inside_px2=nmax,min_area_outside_px2=outmin,upper_inframe_fraction=nmax/(nmax+outmin),
       reference_uv=actual.tolist(),inner_hull_uv=inner.tolist(),outer_hull_uv=outer.tolist(),
       intervals_uv=bounds.tolist(),hull_area_lower_px2=area(inner),hull_area_upper_px2=area(outer))

if __name__ == "__main__":
    import csv, hashlib, json, sys, xml.etree.ElementTree as ET
    from pathlib import Path
    from scipy.spatial.transform import Rotation
    D=Path(__file__).resolve().parents[1]
    P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
    trial=P/'raw/contact_attempt_001'
    ref=1391
    with (trial/'vision/frames.jsonl').open() as f:
        frame=next(r for r in map(json.loads,f) if r['frame_id']==ref)
    with (trial/'trajectory.jsonl').open() as f:
        row=next(r for r in map(json.loads,f) if r['source_step']==frame['source_step'])
    with (P/'supervision/visible_frames.jsonl').open() as f:
        geom=next(r for r in map(json.loads,f) if r['frame_id']==ref)['box_skin_fov_geometry']
    xml=P/'models/frozen_scene/model.xml'
    model=ET.parse(xml)
    side=model.find(".//geom[@name='carton_side_proxy']")
    skin=model.find(".//skin[@name='carton_top_skin']")
    assert not any(k in side.attrib for k in ('pos','quat','euler')) and skin.find('bone').get('bindpos')=='0 0 0'
    assert len(row['qpos'])==15 and row['source_step']==frame['source_step']
    half=np.fromstring(side.get('size'),sep=' ')
    local=np.vstack((np.array(list(itertools.product((-1,1),repeat=3)))*half,
                     np.fromstring(skin.get('vertex'),sep=' ').reshape(-1,3)))
    state=np.array(row['qpos'][8:]); obj=state[:3]
    rotation=Rotation.from_quat(state[[4,5,6,3]])
    rot=rotation.as_matrix() if hasattr(rotation,'as_matrix') else rotation.as_dcm()
    cam=frame['camera_pose']; axes=np.array(cam['R_world_from_optical'])
    K=frame['camera_intrinsics']
    center=(obj-cam['position_m'])@axes
    verts=(local@rot.T+obj-cam['position_m'])@axes
    rule=json.loads((D/'configs/bound_reference.json').read_text())
    limits=[rule['max_pair_range_difference_m'],math.radians(rule['max_pair_view_ray_deg']),math.radians(rule['max_pair_camera_rotation_deg'])]
    proof=projected_bound(verts,center,K,limits)
    assert abs(proof['reference_fraction']-geom['fov_ratio']) < 1e-5
    assert np.allclose([*np.min(proof['reference_uv'],axis=0),*np.max(proof['reference_uv'],axis=0)],geom['projected_box_uvuv'],atol=.001)
    proof.update(reference='historical f1391 only, offline algebra, no use as an initialized state',source_step=row['source_step'],
                 actual_camera_to_target_range_m=float(np.linalg.norm(center)),K=K,original_fraction=geom['fov_ratio'],
                 approximate_float_polygon_area_guard_px2=0.01,
                 conservative_upper_with_roundoff=(proof['max_area_inside_px2']+.01)/(proof['max_area_inside_px2']+.01+max(0.,proof['min_area_outside_px2']-.01)))
    out = Path(sys.argv[1]) if len(sys.argv)>1 else D/'results/f1391_conditional_bound.json'
    out.write_text(json.dumps(proof,indent=2,allow_nan=False)+'\n')
