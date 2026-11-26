"""A-only camera mount derivative using the recorded deployed hand-eye pair.

Original CAD files remain intact. Only the independently registered camera
components in the derived palm STL are rigidly repositioned. Material,
inertia, solver and arm geometry are not tuned. Optical glass remains the
same explicitly bounded ideal-pinhole assumption.
"""
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from .evidence import reference, write_new


def install(c, configuration):
    import yaml
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    np,mj,old=c['np'],c['mj'],c['model']
    profile=c.get('nominal_camera')
    if not profile:raise ValueError('measured mount requires the pinned A/D405 registration first')
    params=json.loads(Path(configuration).read_bytes())['parameters']
    if (params['/handeye/parent_frame']!='tool0' or params['/handeye/child_frame']!='camera_link'
            or params['/handeye/mode']!='eye_on_hand'):
        raise ValueError('unsupported hand-eye coordinate chain')
    calibration=Path(params['/handeye/calibration_file'])
    calib=yaml.safe_load(calibration.read_text())['transformation']
    translation=np.asarray(params['/handeye/translation_xyz'],float)
    xyzw=np.asarray(params['/handeye/rotation_xyzw'],float)
    if (not np.array_equal(translation,[calib[k] for k in ('x','y','z')]) or
            not np.array_equal(xyzw,[calib[k] for k in ('qx','qy','qz','qw')])):
        raise ValueError('recorded hand-eye differs from its actual calibration file')
    urdf=params['/robot_description'];names=['Joint%d'%i for i in range(1,7)]
    paired=calibration.with_name('alicia_expanded_metric_candidate.urdf')
    if paired.read_text()!=urdf:raise ValueError('hand-eye must use its actual paired calibrated URDF')
    fk=SerialUrdfFk(urdf,names);palm_fk=SerialUrdfFk(urdf,names,tool='Link6')
    palm_tool=np.linalg.inv(palm_fk([0.]*6))@fk([0.]*6)
    handeye=np.eye(4);rotation=np.empty(9)
    mj.mju_quat2Mat(rotation,np.r_[xyzw[3],xyzw[:3]])
    handeye[:3,:3]=rotation.reshape(3,3);handeye[:3,3]=translation
    conversion=np.eye(4);conversion[:3,:3]=[[0,0,-1],[-1,0,0],[0,1,0]]
    measured=palm_tool@handeye@conversion
    nominal=np.eye(4);nominal[:3,:3]=np.asarray(profile['rotation_A_from_vendor_mesh'])@np.diag([-1.,1.,-1.])
    nominal[:3,3]=profile['pinhole_origin_A_m']
    delta=measured@np.linalg.inv(nominal)
    asset=c['scene']/'assets/Grasp_base.STL';raw=asset.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=profile['a_palm_sha256']:
        raise ValueError('camera correction must derive from unchanged A palm CAD')
    count=struct.unpack('<I',raw[80:84])[0]
    dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attribute','<u2')])
    if len(raw)!=84+50*count:raise ValueError('unexpected A binary STL encoding')
    triangles=np.frombuffer(raw,dtype=dtype,offset=84,count=count).copy()
    vertices,inverse=np.unique(triangles['v'].reshape(-1,3),axis=0,return_inverse=True)
    faces=inverse.reshape(-1,3);edges=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]])
    graph=coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(vertices),len(vertices)))
    component_count,labels=connected_components(graph,directed=False)
    registration=json.loads(Path(profile['registration']['path']).read_text())
    if reference(profile['registration']['path'])!=profile['registration']:
        raise ValueError('registered component evidence changed')
    selected=np.isin(labels[faces[:,0]],registration['intersected_components'])
    if component_count!=registration['component_count'] or len(np.unique(triangles['v'][selected].reshape(-1,3),axis=0))!=registration['target_vertices']:
        raise ValueError('registered camera component topology differs')
    unchanged_bytes=triangles[~selected].tobytes()
    before_vertices=triangles['v'][selected].astype(float)
    triangles['v'][selected]=before_vertices@delta[:3,:3].T+delta[:3,3]
    triangles['normal'][selected]=triangles['normal'][selected].astype(float)@delta[:3,:3].T
    if triangles[~selected].tobytes()!=unchanged_bytes:raise ValueError('noncamera CAD changed')
    asset_new=c['scene']/'assets/Grasp_base_measured_camera.STL'
    asset_new.write_bytes(raw[:84]+triangles.tobytes())
    path=c['scene']/'model.xml';before_model=c['scene'].parent/'before_measured_camera.xml'
    before_model.write_bytes(path.read_bytes());root=ET.fromstring(path.read_text())
    root.find("asset/mesh[@name='Grasp_base']").set('file',asset_new.name)
    camera=root.find(".//body[@name='Link6']/camera[@name='unknown_rgbd']")
    quat=np.empty(4);mj.mju_mat2Quat(quat,measured[:3,:3].reshape(-1))
    camera.set('pos',' '.join(map(str,measured[:3,3])));camera.set('quat',' '.join(map(str,quat)))
    path.write_text(ET.tostring(root,encoding='unicode'))
    model=mj.MjModel.from_xml_path(str(path));preserved=[]
    for name in dir(old):
        if not name.startswith(('body_','jnt_','dof_','actuator_','eq_','tendon_')) and name not in (
                'geom_friction','geom_solref','geom_solimp','geom_contype','geom_conaffinity','geom_rgba','exclude_signature'):
            continue
        value=getattr(old,name)
        if isinstance(value,np.ndarray):
            if not np.array_equal(value,getattr(model,name)):raise ValueError('camera mount changed physical parameter '+name)
            preserved.append(name)
    for name in dir(old.opt):
        if name.startswith('_'):continue
        value=getattr(old.opt,name)
        if isinstance(value,(float,int,np.ndarray)) and not np.array_equal(value,getattr(model.opt,name)):
            raise ValueError('camera mount changed solver parameter '+name)
    palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
    mesh=mj.mj_name2id(model,mj.mjtObj.mjOBJ_MESH,'Grasp_base')
    allowed_geoms=np.flatnonzero((model.geom_bodyid==palm)&(model.geom_dataid==mesh)&(model.geom_type==mj.mjtGeom.mjGEOM_MESH))
    keep=np.ones(model.ngeom,dtype=bool);keep[allowed_geoms]=False
    for name in ('geom_pos','geom_quat','geom_size'):
        if not np.array_equal(getattr(old,name)[keep],getattr(model,name)[keep]):
            raise ValueError('unrelated arm geometry changed '+name)
    camera_rotation=delta[:3,:3]@np.asarray(profile['rotation_A_from_vendor_mesh'])
    camera_translation=delta[:3,:3]@np.asarray(profile['translation_A_from_vendor_mesh_m'])+delta[:3,3]
    audit=dict(schema=1,kind='recorded_measured_handeye_camera_mount_A',
        source_configuration=reference(configuration),calibration=reference(calibration),paired_urdf=reference(paired),
        original_asset=reference(asset),derived_asset=reference(asset_new),previous_model=reference(before_model),
        source_registration=profile['registration'],parent_frame='tool0',camera_frame='camera_link',
        T_palm_tool=palm_tool.tolist(),T_tool_camera_link=handeye.tolist(),T_palm_camera_gl=measured.tolist(),
        applied_camera_rigid_transform=delta.tolist(),registered_camera_components=registration['intersected_components'],
        camera_triangles_moved=int(np.sum(selected)),other_triangles_byte_identical=True,
        vertex_float32_transform_max_error_m=float(np.max(np.abs(triangles['v'][selected]-(before_vertices@delta[:3,:3].T+delta[:3,3])))),
        forward_angle_change_deg=float(np.degrees(np.arccos(np.clip(np.dot(nominal[:3,2],measured[:3,2]),-1.,1.)))),
        preserved_physical_fields=preserved,unchanged_50mm_gripper=True,
        mounting_source='actual recorded startup configuration and its paired measured calibration; user requested applying to simulation',
        limitations=['camera housing follows registered optical-to-mechanical transform; not fresh installation metrology',
            'original lumped Link6 mass/inertia retained; separate camera inertia unavailable',
            'ideal optical plate and pinhole; lens/stereo noise not calibrated',
            'MuJoCo collision mesh hull changes with the explicitly requested camera installation correction',
            'production planner still has its original CAD; this derivative is not full planning/collision validation'],
        real_hardware_revalidated=False,production_modified=False)
    write_new(c['scene'].parent/'measured_camera_audit.json',audit)
    corrected=dict(profile,kind='measured_mount_ideal_D405_A_optics',
        rotation_A_from_vendor_mesh=camera_rotation.tolist(),translation_A_from_vendor_mesh_m=camera_translation.tolist(),
        pinhole_origin_A_m=measured[:3,3].tolist(),nominal_camera=dict(camera.attrib),
        calibration_scope='recorded measured extrinsic; ideal optical model; no fresh hardware calibration',
        model_sha256=reference(path)['sha256'],measured_mount=True,
        measured_mount_audit=reference(c['scene'].parent/'measured_camera_audit.json'))
    c.update(model=model,nominal_camera=corrected,measured_camera=audit)
    c['manifest']['model_sha256']=corrected['model_sha256']
    c['manifest']['files']['model.xml']=corrected['model_sha256']
    c['manifest']['files']['assets/'+asset_new.name]=reference(asset_new)['sha256']
    c['manifest']['optical_profile']=corrected['kind']
    c['manifest']['measured_camera_audit']=corrected['measured_mount_audit']
    c['manifest']['camera_mount_source']='recorded_measured_handeye'
    return audit
