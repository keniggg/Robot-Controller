"""Read-only file and semantic identity checks. No MuJoCo, MoveIt, hardware or ROS imports."""
import csv,hashlib,json,struct,zipfile
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml
D=Path(__file__).resolve().parents[1]
V=D.parent
OUT=D/'scene_identity'
PARENT=V/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
R=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
O=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
RE=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
FX=V/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
CB=V/'SIM-VT-CARTON-BIND-01_20261119T083830Z_b870d6'
CA=V/'SIM-VT-COLLISION-ALIGN-01_20261120T033747Z_3443d1'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def rd(p):return json.loads(p.read_bytes())
def write(p,obj):
    with p.open('x',encoding='utf-8') as f:json.dump(obj,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def table(p,data):
    with p.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,data[0].keys());w.writeheader();w.writerows(data)
def pose(p,quat):
    w,x,y,z=np.array(quat,dtype=float)/np.linalg.norm(quat)
    Q=np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*z*x+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
    T=np.eye(4);T[:3,:3]=Q;T[:3,3]=p;return T
def nums(x):return np.array(str(x).split(),float)
def normalize_objects(obj):
    return {o['id']:(o['type'],np.array(o['size'],float),np.array(o['transform'],float).reshape(4,4)) for o in obj}
def accepted_pairs(acm):
    n=acm['names']; matrix=np.array(acm['entries'])=='true';assert np.array_equal(matrix,matrix.T)
    return {tuple(sorted((a,b)))for i,a in enumerate(n) for j,b in enumerate(n) if i<j and matrix[i,j]}
def main():
    manifests={};files=[];checks={};specific={}
    def check(name,test,details):
        checks[name]=bool(test);specific[name]=details
    def verify(path,hash_value,origin,role):
        path=Path(path);found=sha(path);files.append(dict(role=role,path=str(path),resolved_path=str(path.resolve()),bytes=path.stat().st_size,expected_sha256=hash_value,actual_sha256=found,hash_source=str(origin),pass_sha256=hash_value==found))
        if found!=hash_value:raise AssertionError((path,hash_value,found))
        return path
    def archived(b,rel,role):
        if b not in manifests:manifests[b]={n.lstrip('./'):h for h,n in (x.split('  ',1)for x in (b/'SHA256SUMS').read_text().splitlines() if '  ' in x)}
        return verify(b/rel,manifests[b][rel],b/'SHA256SUMS',role)
    def ref(v,origin,role):return verify(v['path'],v['sha256'],origin,role)
    p0=archived(PARENT,'configs/frozen_sources_baseline.json','parent identity inventory')
    p02=rd(p0)['items']
    ab=rd(archived(PARENT,'configs/frozen_sources_fixed_AB.json','parent fixed endpoint scene'))
    parent_native=rd(archived(PARENT,'collision_analysis/baseline_native_import_r2/replayed.json','archived native scene and permitted pairs'))['scene_and_acm']
    cr=archived(CB,'configs/research_scene.json','r1583 mother and carton source bindings');refs=rd(cr)
    model_src={k:ref(v,cr,k)for k,v in refs.items()if isinstance(v,dict) and 'path'in v and 'sha256' in v}
    original_manifest=rd(model_src['r1583_scene_manifest']);plan=rd(model_src['r1583_plan'])
    assert plan['source_manifest']['sha256']==refs['source1562_manifest']['sha256']
    sm=ref(plan['static_manifest'],model_src['r1583_plan'],'original A static capture');sz=ref(plan['static_zip'],model_src['r1583_plan'],'original static A ZIP');origA=rd(sm)
    with zipfile.ZipFile(sz) as z:
        a_hash=hashlib.sha256(z.read('scene/model.xml')).hexdigest()
    check('original_A_source1562_r1583',refs['r1583_source_number']==1562 and sha(model_src['r1583_model'])==original_manifest['model_sha256'] and original_manifest['source_static_model_sha256']==origA['model_sha256']==a_hash and original_manifest['source_static_run_id']==origA['run_id'],dict(static_run_id=origA['run_id'],static_xml_sha256=a_hash,source1562_manifest_sha256=sha(model_src['source1562_manifest']),r1583_run_id=original_manifest['run_id'],r1583_xml_sha256=original_manifest['model_sha256'],capture=origA['model_scope']))
    binding=rd(archived(CB,'models/worker_preflight_03/research_carton_model.json','archived carton derivation and compiler receipt'))
    fbpath=archived(FX,'models/fixture_scene/binding.json','finite worktop scene build');fb=rd(fbpath);fparent=ref(fb['parent'],fbpath,'pre-fixture carton model');fxmj=ref(fb['model'],fbpath,'finite fixture model')
    contractpath=archived(FX,'configs/fixed_fixture_contract.json','fixture contract');contract=rd(contractpath);sman=ref(contract['scene'],contractpath,'nominal scene object manifest')
    modelpath=archived(RE,'models/frozen_scene/model.xml','active MJCF');model_hash=sha(modelpath);sourceroster=rd(archived(PARENT,'configs/frozen_sources_fcl_roster_import_r2.json','read-only FCL source roster'))['canonical_source_sha256']
    urdfpath=archived(RE,'models/research/observed_state_measured_camera_collision.urdf','active MoveIt URDF');srdfpath=archived(RE,'models/research/alicia_original.srdf','active SRDF');uroot=ET.parse(urdfpath).getroot();sr=ET.parse(srdfpath).getroot();mj=ET.parse(modelpath).getroot()
    xml_alias=O/'models/frozen_scene/model.xml'
    verify(xml_alias,model_hash,modelpath,'observation-worker model realpath alias')
    start=archived(O,'audit/init/independent_camera_settled/observed_start.json','settled source at step 128');obs=rd(start)
    for p in [modelpath,urdfpath,srdfpath,start]:verify(p,p02[str(p)]['sha256'],p0,'ROBUST-02 digest comparison')
    check('active_frozen_MJCF',modelpath.resolve()==xml_alias.resolve() and sha(fxmj)==model_hash==contract['model']['sha256']==parent_native['mujoco_model_sha256']==ab['frozen_model_sha256']==obs['model_sha256'],dict(sha256=model_hash))
    check('carton_source_chain',binding['passed'] and binding['bytes_match_frozen'] and binding['original_parent']['sha256']==original_manifest['model_sha256'] and sha(fparent)==sha(model_src['frozen_carton_model'])==binding['generated_model']['sha256'],dict(carton_parent=sha(fparent),bound_model_original=original_manifest['model_sha256']))
    ma=archived(CA,'evidence/geometry_source/measured_camera_audit.json','measured camera registration and STL correspondence');meas=rd(ma)
    for k in ['original_asset','derived_asset','source_registration','source_configuration','paired_urdf','calibration']:ref(meas[k],ma,k)
    mats={e.get('name'):e.get('file') for e in mj.findall('asset/mesh')};geom_records={}
    for name,expected in fb['assets'].items():
        p=modelpath.parent/name;verify(p,expected,fbpath,'frozen mesh or texture');archived(RE,str(p.relative_to(RE)),'sealed active model asset')
        if str(p) in p02:verify(p,p02[str(p)]['sha256'],p0,'parent asset')
        if name.startswith('assets/'):
            p1583=model_src['r1583_model'].parent/name;verify(p1583,expected,fbpath,'r1583 corresponding robot mesh')
    for name in ('Grasp_base','Link7','Link8'):
        assigned=mats[name];link=uroot.find("link[@name='%s']"%name);roles={tag:[e.get('filename').split('/')[-1]for e in link.findall(tag+'/geometry/mesh')]for tag in ('visual','collision')}
        collision_mesh=[g for g in mj.findall('.//worldbody//geom') if g.get('mesh')==name and g.get('contype','1')!='0']
        check('active_mesh_'+name,roles['collision']==[assigned] and len(collision_mesh)==1,dict(mjcf_mesh_name=name,active_filename=assigned,mujoco_collision_geoms=len(collision_mesh),urdf_roles=roles,mesh_sha256=sha(modelpath.parent/'assets'/assigned)))
    orig=modelpath.parent/'assets/Grasp_base.STL';cur=modelpath.parent/'assets/Grasp_base_measured_camera.STL'
    dtype=np.dtype([('normal','<f4',(3,)),('p','<f4',(3,3)),('attr','<u2')])
    old=np.frombuffer(orig.read_bytes()[84:],dtype=dtype);new=np.frombuffer(cur.read_bytes()[84:],dtype=dtype)
    changed=np.any(old['p']!=new['p'],axis=(1,2));same=np.array_equal(old[~changed],new[~changed])
    check('two_palm_assets',len(old)==len(new) and int(changed.sum())==meas['camera_triangles_moved'] and same and sha(orig)==meas['original_asset']['sha256'] and sha(cur)==meas['derived_asset']['sha256'] and mats['Grasp_base']==cur.name,dict(total_faces=len(old),changed_faces=int(changed.sum()),unaffected_faces=len(old)-int(changed.sum()),unaffected_triangles_byte_identical=same,original_sha256=sha(orig),registered_sha256=sha(cur)))
    tc=mj.find(".//body[@name='diagnostic_target']");coll=tc.find("geom[@name='target_obb']");side=tc.find("geom[@name='carton_side_proxy']");appearance=mj.find("asset/skin[@name='carton_top_skin']")
    phys=rd(model_src['frozen_physics']);boxdims=nums(coll.get('size'))*2
    regs=normalize_objects(obs['world_objects']);pworld=normalize_objects(ab['target_and_support']);fclworld=normalize_objects(parent_native['world_objects']);exact={k:all(z[0]==regs[k][0] and np.array_equal(z[1],regs[k][1]) and np.array_equal(z[2],regs[k][2]) for z in (pworld[k],fclworld[k]))for k in regs}
    check('carton_geometry_pose_and_render_assets',set(regs)==set(pworld)==set(fclworld)=={'diagnostic_target','carton_work_support','observed_support'} and all(exact.values()) and np.allclose(boxdims,regs['diagnostic_target'][1],atol=1e-16,rtol=0) and np.array_equal(np.array(obs['carton_free_qpos']),ab['target_free_qpos']) and np.allclose(pose(obs['carton_free_qpos'][:3],obs['carton_free_qpos'][3:]),regs['diagnostic_target'][2],atol=1e-15,rtol=0) and side.get('contype')=='0' and side.get('conaffinity')=='0' and appearance is not None and tc.find('freejoint') is not None,dict(dims_m=boxdims.tolist(),nominal_xml_pose=tc.attrib,settled_target_qpos=obs['carton_free_qpos'],force_geom=coll.attrib,mass_kg=float(tc.find('inertial').get('mass')),inertia_kg_m2=nums(tc.find('inertial').get('diaginertia')).tolist(),side_geom=side.attrib,skin=appearance.get('name'),physics_param_source=sha(model_src['frozen_physics']),current_world_objects=[k for k in regs]))
    fixed={}
    for label,geom in [('observed_support','fixed_base_mount_geom'),('carton_work_support','carton_work_support_geom')]:
        ct=contract[label];b=mj.find(".//body[@name='%s']"%ct['mj_body']);g=b.find("geom[@name='%s']"%geom)
        s,rot=regs[label][1:];ctr=nums(b.get('pos','0 0 0'))+nums(g.get('pos'));cd=ct['geometry']
        fixed[label]=np.allclose(nums(g.get('size'))*2,s,atol=1e-15,rtol=0) and np.array_equal(ctr,rot[:3,3]) and np.array_equal(rot,np.asarray(cd['transform']).reshape(4,4)) and np.array_equal(s,cd['size']) and np.array_equal(rot[:3,:3],np.eye(3)) and g.get('contype')=='1' and g.get('conaffinity')=='1'
    check('fixture_contract_and_table',all(fixed.values()) and contract['allowed_pair']==['base_link','observed_support'] and contract['scope']=='synthetic_simulation_only' and contract['base_link']['stl_sha256']==sha(modelpath.parent/'assets/base_link.STL'),dict(contract_sha256=sha(contractpath),pre_settle_scene_file_sha256=sha(sman),model_sha256=contract['model']['sha256'],objects={k:contract[k] for k in fixed},matching_support_fields={k:bool(x)for k,x in fixed.items()},settled_world_snapshot_sha256=sha(start)))
    before=accepted_pairs(parent_native['collision_acm_before']);after=accepted_pairs(parent_native['collision_acm_after']);srdf={tuple(sorted([v.get('link1'),v.get('link2')]))for v in sr.findall('disable_collisions')};sem=rd(archived(R,'models/scene_semantics.json','sealed semantics and effective ACM'))
    check('URDF_SRDF_original_ACM',before==srdf and (after-before)=={('base_link','observed_support')} and not (before-after) and parent_native['collision_acm_after']==sem['source_acm_after'] and not any({a,b}&{'carton_work_support','diagnostic_target'}for a,b in after) and sha(urdfpath)==sem['URDF_sha256'] and sha(srdfpath)==sem['SRDF_sha256'] and all(str(z).lower()=='false' for z in parent_native['collision_acm_after']['default_values']),dict(URDF=sha(urdfpath),SRDF=sha(srdfpath),srdf_explicit_pairs=len(srdf),effective_pairs=len(after),added_pairs=sorted(after-before),removed_pairs=sorted(before-after),native_world_excluded_pairs=[list(x)for x in after if set(x)&set(regs)],mjcf_body_exclusions=[e.attrib for e in mj.findall('contact/exclude')]))
    cam=mj.find(".//body[@name='Link6']/camera[@name='unknown_rgbd']");xmlT=pose(nums(cam.get('pos')),nums(cam.get('quat')));yamlcal=yaml.safe_load(Path(meas['calibration']['path']).read_text());extr=yamlcal['transformation'];toolcam=pose([extr[v] for v in 'xyz'],[extr[k] for k in ['qw','qx','qy','qz']])
    opt=rd(archived(R,'geometry/pose_geometry_inputs.json','parent measured wrist calibration and intrinsics'));res=np.array(cam.get('resolution').split(),int);fx,fy=nums(cam.get('focal')).astype(np.float32)*res;cx,cy=(res-1)/2+nums(cam.get('principal')).astype(np.float32)*res*[-1,1]
    check('measured_wrist_camera',cam.get('mode')=='fixed' and np.allclose(toolcam,meas['T_tool_camera_link'],rtol=0,atol=1e-14) and np.allclose(xmlT,meas['T_palm_camera_gl'],rtol=0,atol=1e-14) and np.allclose(xmlT,opt['T_Link6_cameraGL_verified'],rtol=0,atol=1e-14) and np.array_equal(res,ab['image_size']) and np.allclose([fx,fy,cx,cy],ab['intrinsics'],atol=1e-9,rtol=0) and list(opt['intrinsics_fxfycxcywh'])==ab['intrinsics']+ab['image_size'],dict(camera=cam.attrib,source_registration_sha256=meas['source_registration']['sha256'],calibration_sha256=meas['calibration']['sha256'],T_palm_camera_GL=xmlT.tolist(),T_tool_camera_link_yaml=toolcam.tolist(),intrinsics=ab['intrinsics'],xml_principal_offset=cam.get('principal'),hardware_revalidated=False))
    from scene_fixture_rebind import inspect
    update=inspect(archived,ref,check,contractpath,O,model_hash,obs,parent_native)
    check('scene_file_hashes',all(z['pass_sha256'] for z in files),dict(comparisons=len(files),unique_resolved_files=len(set(x['resolved_path'] for x in files)),parent_manifest_sha256=sha(PARENT/'SHA256SUMS')))
    table(OUT/'file_sha256.csv',files);write(OUT/'identity_fields.json',specific)
    result=dict(p0=all(checks.values()),passed=all(checks.values()),status='PASS' if all(checks.values()) else 'BLOCKED',checks=checks,active_mjcf_sha256=model_hash,active_urdf_sha256=sha(urdfpath),active_srdf_sha256=sha(srdfpath),original_FIXTURE02_contract_sha256=sha(contractpath),original_FIXTURE02_scene_sha256=sha(sman),actual_OBSPOSE03_settling_contract_sha256=update['settling_contract_sha256'],actual_OBSPOSE03_initial_scene_sha256=update['settling_scene_sha256'],actual_OBSPOSE03_contract_expired=True,actual_OBSPOSE03_current_motion_authority=False,settled_scene_source_sha256=sha(start),source_manifests={str(b/'SHA256SUMS'):sha(b/'SHA256SUMS')for b in manifests},file_comparisons=len(files),unique_files=len(set(x['resolved_path'] for x in files)),simulation_invocations=0,planning_invocations=0,frame_inference=0,hardware=0)
    write(OUT/'receipt.json',result);print(json.dumps(result,ensure_ascii=False));return result
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=D/'scene_identity')
    args=parser.parse_args();OUT=args.output;OUT.mkdir(exist_ok=True,parents=True)
    main()
