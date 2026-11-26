"""Read the frozen scene, enumerate ACM and independently reconstruct A and a measured-error counterfactual."""
import os,sys,site,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from recover import D,T,P,I,V,sha,csvwrite,dump,jsonread

RE=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
vision=jsonread(RE/'configs/observation_vision.json')
os.environ['MUJOCO_GL']='disable'
sys.path.insert(0,vision['mujoco_path']);site.addsitedir(vision['python_user_site'])
sys.path.insert(0,str(RE/'source_snapshot/native'))
import mujoco as mj
from reappear_geometry import Projector,outline
def setup():
    xml=P/'models/frozen_scene/model.xml'
    assert sha(xml)==vision['model_sha256'] and mj.__version__=='3.2.3'
    m=mj.MjModel.from_xml_path(str(xml));d=mj.MjData(m)
    st=jsonread(P/'audit/init/independent_camera_settled/observed_start.json')
    refs=jsonread(T/'candidate_trajectories/design.json')
    d.qpos[:]=st['qpos'];d.qpos[6:8]=[-.025,.025];return m,d,Projector(mj,np,m,xml),refs
def get(m,d,pr,q):
    d.qpos[:6]=q
    mj.mj_kinematics(m,d);mj.mj_camlight(m,d)
    s=pr.sample(d)
    return s
def acm():
    import csv,itertools
    receipt=T/'candidate_trajectories/plan/VIA_PITCH/original_plans/leg_0_result.json'
    prev={n.lstrip('./'):h for h,n in (v.split('  ',1) for v in (T/'SHA256SUMS').read_text().splitlines())}
    assert sha(receipt)==prev[str(receipt.relative_to(T))]
    rec=jsonread(receipt)
    def allowed(tab):
        return {tuple(sorted((a,b))) for i,a in enumerate(tab['names']) for j,b in enumerate(tab['names']) if j>i and str(tab['entries'][i][j]).lower()=='true'}
    before,after=[allowed(rec['collision_acm_'+k]) for k in ('before','after')]
    assert before<=after and after-before=={('base_link','observed_support')}
    m,d,pr,refs=setup();srdf=RE/'models/research/alicia_original.srdf';urdf=RE/'models/research/observed_state_measured_camera_collision.urdf'
    srdfrows=[dict(x.attrib) for x in ET.parse(srdf).getroot().findall('disable_collisions')]
    assert {tuple(sorted((v['link1'],v['link2']))) for v in srdfrows}==before
    def geomid(i):
        return dict(geom_id=i,name=m.geom(i).name,body=m.body(int(m.geom_bodyid[i])).name,collision_type=int(m.geom_contype[i]),collision_affinity=int(m.geom_conaffinity[i]),data_id=int(m.geom_dataid[i]),local_size=m.geom_size[i].tolist())
    data=dict(mujoco_model_hash=vision['model_sha256'],URDF_sha256=sha(urdf),SRDF_sha256=sha(srdf),source_receipt=dict(path=str(receipt),sha256=sha(receipt)),scene_objects=rec['world_objects'],original_robot_exclusions=srdfrows,source_acm_after=rec['collision_acm_after'],research_scene_fixed_pair=list(next(iter(after-before))),new_ACM_exemptions=[],collision_geoms=[geomid(i) for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]],joint_ranges={m.joint(i).name:m.jnt_range[i].tolist() for i in range(8)},frozen_carton_qpos=d.qpos[8:15].tolist(),fingers_m=d.qpos[6:8].tolist(),qA=refs['original_A'],qB=refs['original_B'],projection_code=dict(path=str(RE/'source_snapshot/native/reappear_geometry.py'),sha256=sha(RE/'source_snapshot/native/reappear_geometry.py')))
    names=set(rec['collision_acm_after']['names'])|{'observed_support','carton_work_support','diagnostic_target'}
    csvwrite(D/'models/acm_pairs.csv',['a','b','permitted_by_original_srdf','permitted_in_frozen_scene','new_rule_in_this_study'],[[a,b,(a,b) in before,(a,b) in after,False] for a,b in itertools.combinations(sorted(names),2)])
    dump(D/'models/scene_semantics.json',data)
    e=np.load(D/'error_sets/sets.npz')['e6'][-1]
    rows=[];contacts=[]
    for name,q in [('nominal',np.array(refs['original_A'])),('with_archived_22835',np.array(refs['original_A'])+e)]:
        get(m,d,pr,q);mj.mj_forward(m,d)
        for i in range(d.ncon):
            c=d.contact[i]
            contacts.append([name,c.geom1,c.geom2,c.dist,c.efc_address,*c.pos])
        for i in [18,20,m.geom('target_obb').id,m.geom('carton_work_support_geom').id]:
            if m.geom_type[i]==mj.mjtGeom.mjGEOM_MESH:
                k=m.geom_dataid[i];a=m.mesh_vertadr[k];v=m.mesh_vert[a:a+m.mesh_vertnum[k]]
            else:v=np.array(list(itertools.product((-1,1),repeat=3)))*m.geom_size[i]
            verts=(v@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i])*1000
            for plane,indices in [('xz',[0,2]),('yz',[1,2])]:
                coords=verts[:,indices];hull=outline(coords.tolist())
                for k,pt in enumerate(hull):rows.append([name,i,plane,k,*pt])
    csvwrite(D/'geometry/orig_A_projected_collision_hulls.csv',['state','geom_id','plane','vertex','horizontal_world_mm','z_world_mm'],rows)
    csvwrite(D/'geometry/orig_A_static_contacts.csv',['state','geom1','geom2','contact_dist_m','efc_address','world_x_m','world_y_m','world_z_m'],contacts)
    print('Frozen SRDF',len(before),'pairs; exact fixture entry',after-before,'; MJ geometry rows',len(rows))
if __name__=='__main__':acm()
