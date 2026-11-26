"""Independently reproduce measured-camera STL from actual registration and frozen transform."""
import argparse
import hashlib
import json
from pathlib import Path
import struct

import numpy as np
import yaml

AUDIT='c6b12f43ba1d80a3eb4007423470d79c09eefa7a3ac91a22d55c56ea45cda972'
MODIFIER='304aebadc77d75e9e35b5232a0651180b93a94f78bbe569b923aac965c61f483'
def digest(data): return hashlib.sha256(data).hexdigest()
def need(ok,why):
    if not ok:raise ValueError(why)
def bounded(path,hash_):
    data=path.read_bytes();need(digest(data)==hash_,'SOURCE_SHA256_CHANGED:'+str(path));return data
def stl(data):
    n,=struct.unpack_from('<I',data,80)
    need(len(data)==84+50*n,'STL_LENGTH')
    dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attribute','<u2')])
    return np.frombuffer(data,dtype=dtype,offset=84,count=n)
def main(a):
    identity=json.loads(bounded(a.audit,AUDIT));bounded(a.modifier,MODIFIER)
    bindings={}
    for key,path in [('source_configuration',a.startup),('calibration',a.calibration),
                     ('source_registration',a.registration),('paired_urdf',a.urdf),
                     ('original_asset',a.nominal),('derived_asset',a.measured)]:
        path=path or Path(identity[key]['path'])
        bindings[key]=(path,bounded(path,identity[key]['sha256']))
    def val(k):return bindings[k][1]
    startup=json.loads(val('source_configuration'))['parameters']
    calibrated=yaml.safe_load(val('calibration'))['transformation']
    pd=json.loads(val('source_registration'))
    nominal=stl(val('original_asset')); measured=stl(val('derived_asset'))
    need(startup['/robot_description'].encode('utf-8')==val('paired_urdf'),'PAIRED_URDF_DIFF')
    need(startup['/handeye/mode']=='eye_on_hand'
         and startup['/handeye/parent_frame']=='tool0'
         and startup['/handeye/child_frame']=='camera_link','HAND_EYE_FRAMES')
    need(startup['/handeye/translation_xyz']==[calibrated[k] for k in ('x','y','z')]
       and startup['/handeye/rotation_xyzw']==[calibrated[k] for k in ('qx','qy','qz','qw')],
         'ACTUAL_STARTUP_HAND_EYE_PAIR_DIFFERS')
    v,idx=np.unique(nominal['v'].reshape(-1,3),axis=0,return_inverse=True)
    faces=idx.reshape(-1,3)
    edges=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]])
    # Independent disjoint sets, labels assigned in increasing first vertex
    # order (the recorded registration enumerates its components that way).
    parent=list(range(len(v)))
    def rep(a):
        while a!=parent[a]:
            parent[a]=parent[parent[a]]
            a=parent[a]
        return a
    for x,y in edges:
        rx,ry=rep(int(x)),rep(int(y))
        if rx!=ry:parent[max(rx,ry)]=min(rx,ry)
    labels=np.asarray([rep(i) for i in range(len(v))])
    minima,labels=np.unique(labels,return_inverse=True);ncomp=len(minima)
    selected=np.isin(labels[faces[:,0]],pd['intersected_components'])
    need(ncomp==pd['component_count'] and np.unique(nominal['v'][selected].reshape(-1,3),axis=0).shape[0]==pd['target_vertices'],
         'CAD_REGISTRATION_TOPOLOGY_MISMATCH')
    need(np.all(labels[faces[:,0]]==labels[faces[:,1]])
         and np.all(labels[faces[:,0]]==labels[faces[:,2]]) and int(selected.sum())==identity['camera_triangles_moved'],
         'CAD_CONNECTED_COMPONENT_MISMATCH')
    T=np.asarray(identity['applied_camera_rigid_transform'])
    reproduced=nominal.copy()
    reproduced['v'][selected]=nominal['v'][selected].astype(float)@T[:3,:3].T+T[:3,3]
    reproduced['normal'][selected]=nominal['normal'][selected].astype(float)@T[:3,:3].T
    # The frozen transform is not estimated anew; verify exact original float32 roundtrip.
    reb=val('original_asset')[:84]+reproduced.tobytes()
    need(reb==val('derived_asset'),'STL_BYTE_REPRODUCTION_DIFF '+digest(reb))
    actual=np.any(nominal['v']!=measured['v'],axis=(1,2))
    need(np.array_equal(actual,selected) and nominal[~selected].tobytes()==measured[~selected].tobytes(),
         'NONCAMERA_CAD_OR_TOPOLOGY_CHANGED')
    values=dict(schema=1,status='SOURCE_GEOMETRY_IDENTITY_PASS',
       source_step_binding='frozen asset carried by SETTLE-03 and STATE-BRIDGE-02',
       report_scope='archived measured calibration; no fresh metrology or hardware authorization',
       source_data={k:dict(original_path=identity[k]['path'],supplied_path=str(p),sha256=digest(b)) for k,(p,b) in bindings.items()},
       source_camera_audit=dict(path=str(a.audit),sha256=AUDIT),
       source_camera_modifier=dict(path=str(a.modifier),sha256=MODIFIER),
       measured_hand_eye_translation_xyz_m=startup['/handeye/translation_xyz'],
       measured_hand_eye_rotation_xyzw=startup['/handeye/rotation_xyzw'],
       native_frames=['tool0','camera_link'], registered_camera_components=pd['intersected_components'],
       registered_mesh_component_count=int(ncomp),registered_camera_vertices=int(pd['target_vertices']),
       frozen_rigid_correction=T.tolist(),
       source_face_count=len(nominal),source_camera_faces_changed=int(selected.sum()),
       source_other_faces_byte_identical=int((~selected).sum()), exact_rebuilt_stl_sha256=digest(reb),
       archived_forward_change_deg=identity['forward_angle_change_deg'],
       archived_vertex_float32_rounding_max_m=identity['vertex_float32_transform_max_error_m'])
    with a.output.open('x',encoding='utf-8') as f:
        f.write(json.dumps(values,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('audit','modifier','output'):p.add_argument('--'+key,type=Path,required=True)
    for key in ('calibration','registration','startup','urdf','nominal','measured'):p.add_argument('--'+key,type=Path)
    main(p.parse_args())
