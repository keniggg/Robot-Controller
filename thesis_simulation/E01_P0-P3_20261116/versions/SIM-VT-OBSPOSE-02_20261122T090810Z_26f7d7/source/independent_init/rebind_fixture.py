"""Assemble the distinct synthetic base pedestal and finite working support."""
import argparse
from datetime import datetime, timedelta, timezone
import os
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
GROUP = ROOT.name + '_physical_source_01'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ref(path, destination=None):
    return dict(path=str(destination or Path(path).resolve(strict=True)),sha256=sha(path))


def save(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def vector(nums):
    return ' '.join(map(repr,nums))


def transform(xyz):
    x,y,z=xyz
    return [1.,0.,0.,x,0.,1.,0.,y,0.,0.,1.,z,0.,0.,0.,1.]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('bind','support','destination','mujoco-runtime'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    stage=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    dest=args.destination.resolve(strict=True)
    if os.environ.get('INTEGRATED_SANDBOX')!='1' or stage!=dest or stage.parent!=ROOT/'audit/init':
        raise ValueError('FRESH_FIXTURE_AUTHORING_REQUIRES_LOCAL_SIMULATION_ISOLATION')
    fresh_init=ROOT/'configs/independent_init_scene.json'
    init=json.loads(fresh_init.read_bytes())
    reg=Path(init['source_geometry']['path'])
    proof=json.loads(reg.read_bytes())
    if sha(reg)!=init['source_geometry']['sha256'] or proof['status']!='PRE_REGISTERED_GEOMETRY_PASS':
        raise ValueError('FIXTURE_NEW_RESET_GEOMETRY_UNBOUND')
    if proof['new_mj_step_calls'] or proof['new_yolo_calls'] or init['source_group_id']!=GROUP:
        raise ValueError('FIXTURE_NEW_RESET_AUTHORITY_SCOPE')
    q=init['initial_arm_joint_positions_rad']
    if q!=[proof['selected']['named_robot_reset'][f'Joint{i}'] for i in range(1,7)]:
        raise ValueError('FIXTURE_DIFFERENT_SELECTED_INITIAL_Q')
    (stage/'configs').mkdir()
    
    old=args.bind/'models/worker_preflight_03'
    base=old/'scene/model.xml'
    sealed=json.loads((old/'research_carton_model.json').read_text())
    if sha(base)!=sealed['generated_model']['sha256'] or not sealed['bytes_match_frozen']:
        raise ValueError('frozen BIND model identity mismatch')
    gfile=args.support/'results/support_geometry.json'
    g=json.loads(gfile.read_text())
    exact=json.loads((args.support/'plans/original_native_replay/exact_replay.json').read_text())
    if exact['native_result']['valid'] or not g['urdf_mjcf_base_mesh_byte_identical']:
        raise ValueError('previous geometry audit or rejection changed')
    old_pilot=args.bind/'configs/initial_scene.json'
    arm=json.loads(old_pilot.read_text())
    mins=g['independent_raw_stl_plane_geometry']['axis_aligned_min_m']
    maxs=g['independent_raw_stl_plane_geometry']['axis_aligned_max_m']
    oldq=exact['request']
    if (oldq['start']!=arm['initial_arm_joint_positions_rad'] or oldq['right_finger_position_m']!=.025
            or oldq['objects'][1]['plane']!=[0.,0.,1.,0.]
            or oldq['objects'][1]['transform']!=transform([0.,0.,0.])):
        raise ValueError('unexpected previous frozen initial/source plane')
    thickness=.040
    pedestal=dict(id='observed_support',type='box',
                  size=[maxs[0]-mins[0],maxs[1]-mins[1],thickness],
                  transform=transform([(maxs[0]+mins[0])/2,(maxs[1]+mins[1])/2,-thickness/2]))
    # Original regular synthetic object sampling rectangle with a 50 mm
    # horizontal buffer, serving the object-support role in this new scene.
    lo=[-.230,-.450]; hi=[.090,-.190]
    work=dict(id='carton_work_support',type='box',size=[.320,.260,thickness],
              transform=transform([-.070,-.320,-thickness/2]))
    carton=oldq['objects'][0]
    dims=carton['size']
    radius=math.hypot(dims[0]/2,dims[1]/2)
    xy=[carton['transform'][i] for i in (3,7)]
    if not all(lo[i]+radius < xy[i] < hi[i]-radius for i in range(2)) or not hi[1] < mins[1]:
        raise ValueError('fixture independent support does not fit frozen object/base')
    root=ET.parse(base).getroot(); world=root.find('worldbody')
    support=world.find("./body[@name='detected_support']")
    geom=support.find("./geom[@name='detected_support_plane']")
    if geom.get('type')!='plane' or geom.get('contype')!='1' or geom.get('conaffinity')!='1':
        raise ValueError('unexpected frozen supporting geometry')
    geom.set('type','box')
    geom.set('mass','0')
    geom.set('size',vector([value/2 for value in work['size']]))
    geom.set('pos',vector([work['transform'][i] for i in (3,7,11)]))
    geom.set('name','carton_work_support_geom')
    mount=ET.SubElement(world,'body',name='fixed_base_mount',pos='0 0 0')
    ET.SubElement(mount,'geom',name='fixed_base_mount_geom',type='box',
        size=vector([value/2 for value in pedestal['size']]),
        pos=vector([pedestal['transform'][i] for i in (3,7,11)]),
        contype='1',conaffinity='1',mass='0',friction='1.2 0.08 0.02',rgba='.35 .35 .37 1')
    model_dir=stage/'models/fixture_scene'; model_dir.mkdir(parents=True,exist_ok=True)
    frozen_scene=base.parent
    files={name:value for name,value in json.loads((frozen_scene/'manifest.json').read_text())['files'].items()
           if name.startswith('assets/') or name=='source_rgb_texture.png'}
    for name,expected in files.items():
        if sha(frozen_scene/name)!=expected:
            raise ValueError('source asset drift: '+name)
        (model_dir/name).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(frozen_scene/name,model_dir/name)
    model=model_dir/'model.xml'; model.write_text(ET.tostring(root,encoding='unicode'))
    sys.path.insert(0,str(args.mujoco_runtime))
    os.environ.setdefault('MUJOCO_GL', 'disable')
    import mujoco as mj
    import numpy as np
    frozen=mj.MjModel.from_xml_path(str(base)); new=mj.MjModel.from_xml_path(str(model))
    def numeric(obj):
        return {a:getattr(obj,a) for a in dir(obj) if not a.startswith('_')
                and isinstance(getattr(obj,a),(float,int,np.ndarray))}
    opts=numeric(frozen.opt)
    if ((new.nq,new.nv,new.nu,new.nmocap)!=(frozen.nq,frozen.nv,frozen.nu,frozen.nmocap)
        or any(not np.array_equal(v,getattr(new.opt,k)) for k,v in opts.items())):
        raise ValueError('actuator/state/solver scope changed')
    phys=('qpos0','jnt_type','jnt_range','jnt_axis','actuator_ctrlrange','actuator_gainprm','actuator_biasprm',
          'actuator_forcerange','eq_data','eq_solref','exclude_signature','cam_pos','cam_quat','cam_intrinsic',
          'mesh_vert','mesh_face','skin_vert','skin_texcoord')
    if any(not np.array_equal(getattr(frozen,f),getattr(new,f)) for f in phys):
        raise ValueError('frozen robot, optical or object representation changed')
    for attr in ('body_mass','body_inertia','body_pos','body_quat','body_weldid'):
        if not np.array_equal(getattr(frozen,attr),getattr(new,attr)[:frozen.nbody]):
            raise ValueError('historical body values changed: '+attr)
    geom_fields=('geom_type','geom_bodyid','geom_group','geom_pos','geom_quat','geom_size','geom_contype',
                 'geom_conaffinity','geom_friction','geom_solref','geom_solimp','geom_dataid','geom_rgba')
    keep=np.array([i for i in range(frozen.ngeom) if i!=mj.mj_name2id(frozen,mj.mjtObj.mjOBJ_GEOM,'detected_support_plane')])
    if any(not np.array_equal(getattr(frozen,f)[keep],getattr(new,f)[keep]) for f in geom_fields):
        raise ValueError('existing moving/environmental/contact geometry changed outside worktop')
    initial=json.loads(old_pilot.read_text())
    initial.update(source_group_id=GROUP,preflight_scope='same frozen joint and carton pose, requalify against distinct mount and worktop',
                   old_initial_source=ref(old_pilot))
    save(stage/'configs/initial_scene.json',init)
    if sha(model)!=sha(ROOT/'models/frozen_scene/model.xml'):
        raise ValueError('FRESH_FIXTURE_AUTHORING_CHANGED_FROZEN_MODEL')
    research=json.loads((args.bind/'configs/research_scene.json').read_text())
    research['source_group_id']=GROUP
    save(stage/'configs/research_scene.json',research)
    save(stage/'configs/scene.json',dict(schema=1,source_group_id=GROUP,reference_initial_q=q,
          objects=[carton,pedestal,work], right_finger_position_m=.025,
          dataset_scope='distinct synthetic fixed-mount and worktop condition'))
    model_ref=ref(model,dest/'models/fixture_scene/model.xml')
    scene_ref=ref(stage/'configs/scene.json',dest/'configs/scene.json')
    native_urdf=g['frozen_fcl_sources'][2]
    contract=dict(schema=1,kind='fixed_fixture_contact_contract',scope='synthetic_simulation_only',
          source_group_id=GROUP, model=model_ref, scene=scene_ref, parent_model=ref(base), source_geometry=ref(gfile),
          native_robot_urdf=native_urdf,
          base_link=dict(id='base_link',fixed_world=transform([0.,0.,0.]),stl_sha256=files['assets/base_link.STL'],
                         raw_bounds_m=[mins,maxs]),
          observed_support=dict(role='permanent base pedestal',fcl_id='observed_support',mj_body='fixed_base_mount',
                                geometry=pedestal,simulation_world_fixed=True),
          carton_work_support=dict(role='independent finite target worktop',fcl_id='carton_work_support',
                                   mj_body='detected_support',geometry=work,top_z_m=0.),
          allowed_pair=['base_link','observed_support'],
          relationship_source='new declared simulation mounting interface with pedestal upper face at z=0 and original fixed root',
          independent_worktop_basis='regular_box_scenarios frozen XY center range (-.18,.04)x(-.40,-.24) m with 50 mm horizontal buffer',
          both_thicknesses_m=thickness,thickness_scope='declared synthetic scene design',
          base_to_worktop_min_xy_gap_m=mins[1]-hi[1], encoded_mount_overlap_m=-mins[2],
          invariant_policy='all fixed and target shapes and transforms pinned; base root fixed; frozen source/model identities; no generic ACM override; one exact stationary observation stage',
          diagnostic_extra_obstacles='only during check, with nonreserved diagnostic_obstacle_ IDs, never exempt',
          invalid_if=['model or scene digest differs','fixed base or any required scene geometry/pose differs',
                      'fixed object missing, replaced or duplicated','contract absent for admission or expired'],
          real_installation_calibrated=False,
          issued_utc=datetime.now(timezone.utc).isoformat(),
          expires_utc=(datetime.now(timezone.utc)+timedelta(minutes=10)).isoformat(),
          authorization_scope='single current guarded fixed-reference settling only; no formal trial or hardware authority',
          selected_scene_proof=ref(reg),
          previous_fixture=ref(ROOT/'evidence/historical_fixture_contract.json'),
          unaffected_pairs='every other original allowed or protected pair; full robot-to-worktop and robot-to-carton collision')
    save(stage/'configs/fixed_fixture_contract.json',contract)
    save(stage/'models/fixture_scene/binding.json',dict(model=model_ref,parent=ref(base),assets=files,
         unchanged_fields=list(phys)+list(geom_fields)+list(opts), compile_engine=mj.__version__,
         added='fixed base pedestal box', replaced='infinite target plane with finite same-height worktop',
         world_separation_xy_m=mins[1]-hi[1], model_layout=[new.nq,new.nv,new.nu,new.nmocap],
         stage_p1_only=True, mj_step_calls=0))
    previous=json.loads((ROOT/'evidence/historical_fixture_contract.json').read_text())
    for k in ('allowed_pair','scope','base_link','observed_support','carton_work_support',
              'parent_model','native_robot_urdf','source_geometry','encoded_mount_overlap_m'):
        if contract[k]!=previous[k]:
            raise ValueError('FIXTURE_ALLOWED_GEOMETRY_OR_PAIR_CHANGED:'+k)
    save(stage/'fresh_fixture_authoring_receipt.json',dict(status='PASS',model_sha256=sha(model),
         fixture=ref(stage/'configs/fixed_fixture_contract.json'),scene=scene_ref,
         parent_fixed_geometry_unchanged=True, permitted_preparation_uses=1,
         original_authoring=ref(ROOT.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/source/assemble_fixture.py'),
         new_yolo_calls=0, new_steps=0, formal_motion_permitted=False))
    print(model_ref)


if __name__=='__main__':
    main()
