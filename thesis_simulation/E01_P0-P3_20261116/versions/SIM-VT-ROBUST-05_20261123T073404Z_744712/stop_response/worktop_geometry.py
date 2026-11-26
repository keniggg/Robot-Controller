"""Offline fingertip-to-worktop Euclidean clearances via archived q and frozen collision meshes.
No physics stepping, control assignments, callbacks, rendering, devices or ROS.
"""
import csv
import hashlib
import json
import os
from pathlib import Path
import site
import sys
import xml.etree.ElementTree as ET
import numpy as np
from audit_historical_stops import digest, manifest, rows

root=Path(__file__).resolve().parents[1]
parent=root.parent
out=root/"stop_response"
lineage=[]
def check(path):
    path=path.resolve()
    ver=parent/path.relative_to(parent).parts[0]
    expected=manifest(ver)[path.relative_to(ver).as_posix()]
    actual=digest(path)
    assert actual==expected,path
    lineage.append(dict(path=str(path),sha256=actual,expected=expected))
    return path
def get(path):
    return json.loads(check(path).read_text())
def version(pattern):
    folders=list(parent.glob(pattern+"_*"))
    assert len(folders)==1
    return folders[0]
cfg=get(version("SIM-VT-M3-REAPPEAR-01")/"configs/observation_vision.json")
os.environ["MUJOCO_GL"]="disable"
sys.path.insert(0,cfg["mujoco_path"])
site.addsitedir(cfg["python_user_site"])
import mujoco as mj
assert mj.__version__=="3.2.3"
assert mj.get_mjcb_control() is None
layout=list(csv.DictReader(check(version('SIM-VT-ROBUST-03')/'restored_state/state_layout.csv').open()))
assert any('139' in row.values() and 'mjSTATE_MOCAP_POS' in row.values() for row in layout)
assert any('142' in row.values() and 'mjSTATE_MOCAP_QUAT' in row.values() for row in layout)
results=[]
detail=[]
for window in csv.DictReader((out/"stop_metrics.csv").open()):
    name=window["series"]
    meta=json.loads((root/'raw_index'/f'{name}.json').read_text())
    ver=parent/meta["version"]
    r27=name in ("G1","G2","G3","G4")
    xml=ver/(f"runs/{name}/physics/scene/model.xml" if r27 else "models/frozen_scene/model.xml")
    xml=check(xml)
    assert digest(xml)==meta["source_model"]
    # Mesh contents are verified individually even when the same XML hash recurs.
    directory=xml.parent
    tree=ET.parse(xml)
    assetdir=(tree.find('compiler').get('meshdir') or '') if tree.find('compiler') is not None else ''
    for mesh in tree.findall('./asset/mesh'):
        check(directory/assetdir/mesh.attrib['file'])
    model=mj.MjModel.from_xml_path(str(xml))
    data=mj.MjData(model)
    assert model.nq==15 and model.nu==8 and model.nmocap==1
    if r27:
        assert get(ver/f'runs/{name}/physics/model_audit.json')['support_mocap_preserved_but_never_moved']
    else:
        for file in ('approach_arrival_snapshot.json','end_snapshot.json'):
            snap=get(ver/'raw/contact_attempt_001'/file)
            assert snap['model_sha256']==meta['source_model'] and snap['state_spec']==8191 and len(snap['state'])==146
            assert np.array_equal(snap['state'][139:146],[0.,0.,0.,1.,0.,0.,0.])
    assert np.array_equal(data.mocap_pos[0],[0,0,0]) and np.array_equal(data.mocap_quat[0],[1,0,0,0])
    worktop=model.geom("detected_support_plane" if r27 else "carton_work_support_geom").id
    particles={}
    for body in ("Link7","Link8"):
        gid,=[i for i in range(model.ngeom) if model.geom_bodyid[i]==model.body(body).id and (model.geom_contype[i] or model.geom_conaffinity[i])]
        assert model.geom_type[gid]==mj.mjtGeom.mjGEOM_MESH
        mesh=model.geom_dataid[gid]
        start=model.mesh_vertadr[mesh]
        particles[body]=(gid,np.asarray(model.mesh_vert[start:start+model.mesh_vertnum[mesh]],dtype='d'))
    npz=root/meta['raw_npz']
    assert digest(npz)==meta['raw_sha256']
    with np.load(npz) as archive:
        source=archive['source_step']
        mask=(source>=int(window['T1_step'])) & (source<=int(window['T5_step']))
        states,source,times=archive['q_actual'][mask],source[mask],archive['sim_time_s'][mask]
    table_rows=[]
    finger_qpos=[model.jnt_qposadr[model.joint(j).id] for j in ['Joint1','Joint2','Joint3','Joint4','Joint5','Joint6','left_finger','right_finger']]
    assert finger_qpos==list(range(8))
    for q,step,sim in zip(states,source,times):
        data.qpos[:8]=q
        mj.mj_kinematics(model,data)
        assert data.time==0.0 and np.all(data.ctrl==0)
        rot=data.geom_xmat[worktop].reshape(3,3)
        origin=data.geom_xpos[worktop]
        top=(0 if r27 else model.geom_size[worktop,2])
        row=dict(series=name,source_step=int(step),sim_time_s=sim,worktop_kind='infinite_plane' if r27 else 'finite_box',model_sha256=meta['source_model'])
        for link,(gid,mesh) in particles.items():
            world=mesh@data.geom_xmat[gid].reshape((3,3)).T+data.geom_xpos[gid]
            local=(world-origin)@rot
            i=int(local[:,2].argmin())
            if not r27:
                margin=min(model.geom_size[worktop,:2]-np.abs(local[i,:2]))
                assert margin>0,(name,step,link,margin)
                row[link+'_witness_to_side_edge_min_m']=float(margin)
            h=local[i,2]-top
            assert h>0,(name,step,link,h)
            row[link+'_distance_m']=float(h)
        table_rows.append(row)
    detail.extend(table_rows)
    for link in particles:
        col=link+'_distance_m'
        for left,right,phase in ((int(window['T1_step']),int(window['T4_step']),'T1_T4'),(int(window['T4_step']),int(window['T5_step']),'T4_T5')):
            subset=[r for r in table_rows if left<=r['source_step']<=right]
            dist=np.array([r[col] for r in subset])
            imin=int(np.argmin(dist))
            results.append(dict(series=name,source_group=meta['group'],scope='two_finger_worktop_pairs_at_archived_samples',link=link,phase=phase,samples=len(subset),start_step=left,end_step=right,initial_clearance_m=dist[0],terminal_clearance_m=dist[-1],min_clearance_m=dist.min(),min_at_source_step=subset[imin]['source_step'],max_approach_from_segment_start_m=max(0,dist[0]-dist.min()),max_peak_to_subsequent_min_approach_m=(np.maximum.accumulate(dist)-dist).max()))
rows(out/"finger_worktop_summary.csv",results)
rows(out/"finger_worktop_samples.csv",detail)
rows(out/"finger_worktop_geometry_sources.csv",list({r['path']:r for r in lineage}.values()))
print("Static FK measurements:",len(detail),"guarded-trace timestamps;",len(results),"pair/phase summaries. Zero physical steps.")
