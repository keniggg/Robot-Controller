"""Explicit CAD-nominal D405 optical model, never a replacement hand-eye calibration.

The mechanical STL includes the front optical plate as an opaque mesh.  The
nominal sensor treats only that plate at its own entrance pupil as optical;
every other near-plane intersection still fails closed.  No collision mesh,
material, inertial, joint or actuator parameter changes here.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from .evidence import reference, write_new

OFFICIAL_STL = 'a248f41149d12b28311829feecbe7a80cf1481fd05e0f5df2c4c7ecd556edd48'
A_PALM = 'ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48'


def install(c, registration):
    np, mj = c['np'], c['mj']
    report = json.loads(Path(registration).read_bytes())
    if (report['sources'][0]['sha256'] != OFFICIAL_STL or
            report['sources'][1]['sha256'] != A_PALM or report['initializations'] != 24):
        raise ValueError('nominal optical model requires pinned official D405 and confirmed A CAD')
    for item in report['sources']:
        if reference(item['path'])['sha256'] != item['sha256']:
            raise ValueError('optical registration input changed')
    best = report['fits'][0]
    if best['max_m'] > .001 or best['p95_m'] > .0006:
        raise ValueError('CAD registration exceeds declared nominal-model residual budget')
    rotation = np.asarray(best['rotation']); translation = np.asarray(best['translation'])
    origin = np.asarray(best['nominal_optical_origin_m'])
    # Vendor mesh x=left, y=up, z=forward; OpenGL x=right, y=up, z=back.
    orientation = rotation @ np.diag([-1., 1., -1.])
    quat = np.empty(4); mj.mju_mat2Quat(quat, orientation.reshape(-1))
    path = c['scene'] / 'model.xml'; root = ET.fromstring(path.read_text())
    element = root.find(".//body[@name='Link6']/camera[@name='unknown_rgbd']")
    if element is None: raise ValueError('confirmed A wrist camera is missing')
    previous = dict(element.attrib)
    element.set('pos', ' '.join(map(str, origin)))
    element.set('quat', ' '.join(map(str, quat)))
    path.write_text(ET.tostring(root, encoding='unicode'))
    original = c['model']; model = mj.MjModel.from_xml_path(str(path))
    preserved = []
    # Verify every numeric compiled array except camera parameters and parser
    # storage. These include all inertial, contact, geometry and actuator data.
    for name in dir(original):
        if name.startswith(('cam_', 'name_', 'names', 'text_', 'numeric_', 'tuple_')): continue
        value = getattr(original, name)
        if not isinstance(value, np.ndarray): continue
        if not np.array_equal(value, getattr(model, name)):
            raise ValueError('camera derivation changed compiled model field: ' + name)
        preserved.append(name)
    profile = dict(schema=1,kind='CAD_nominal_D405_A_optics',
        registration=reference(registration),official_stl_sha256=OFFICIAL_STL,a_palm_sha256=A_PALM,
        rotation_A_from_vendor_mesh=rotation.tolist(),translation_A_from_vendor_mesh_m=translation.tolist(),
        pinhole_origin_A_m=origin.tolist(),previous_camera=previous,nominal_camera=dict(element.attrib),
        axis_difference_from_recorded_handeye_deg=best['axis_angle_from_current_handeye_deg'],
        source='https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d405.urdf.xacro',
        nominal_zero_depth_to_glass_m=.0037,nominal_glass_recess_m=.0001,
        optical_plate_vendor_z_interval_m=[-.0011,.001],
        plate_interval_basis='official front slab [-0.1,0]mm plus predeclared 1mm CAD registration envelope',
        optical_pupil_vendor_xy_m=[.009,0.],
        optical_window_model='ideal pinhole through front plate only; all other CAD remains opaque',
        calibration_scope='ideal nominal simulation only; not measured real hand-eye',
        limitations=['glass refraction/lens noise and stereo baseline physics not modeled',
                    'aperture derived from nominal pinhole field of view; not optical metrology',
                    'recorded hand-eye remains an unresolved 29.9 degree counterexample'],
        physical_arrays_preserved=preserved,physical_parameters_changed=False,
        model_sha256=reference(path)['sha256'],hardware_calibration_accepted=False)
    write_new(c['scene'].parent/'nominal_camera_audit.json', profile)
    c.update(model=model,nominal_camera=profile)
    c['manifest']['model_sha256']=profile['model_sha256']
    c['manifest']['files']['model.xml']=profile['model_sha256']
    c['manifest']['optical_profile']=profile['kind']
    c['manifest']['nominal_camera_audit']=reference(c['scene'].parent/'nominal_camera_audit.json')
    c['manifest']['calibrated_to_current_robot']=False
    return profile


def is_own_optical_plate(np, profile, body_name, point_in_A):
    """Bounded camera-internal optical surface, never blanket body exclusion."""
    if body_name != 'Link6': return False
    rotation=np.asarray(profile['rotation_A_from_vendor_mesh'])
    local=(np.asarray(point_in_A)-profile['translation_A_from_vendor_mesh_m'])@rotation
    low,high=profile['optical_plate_vendor_z_interval_m']
    # 42x42mm vendor front face; optical rays must remain inside that face.
    return bool(low <= local[2] <= high and abs(local[0]) <= .021 and abs(local[1]) <= .021)


def validate_near_optics(c, data, pose, camera):
    """Trace *all* intersections before near clip, rejecting foreign surfaces."""
    np,mj,model=c['np'],c['mj'],c['model']; profile=c['nominal_camera']
    near=float(model.vis.map.znear*model.stat.extent)
    palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
    palm_rotation=data.xmat[palm].reshape(3,3); palm_position=data.xpos[palm]
    rows=[];rejected=[];gid=np.empty(1,np.int32)
    for v in range(24,camera['height']-24,47):
        for u in range(24,camera['width']-24,53):
            vector=pose[:3,:3]@np.array([1.,-(u-camera['cx'])/camera['fx'],-(v-camera['cy'])/camera['fy']])
            factor=float(np.linalg.norm(vector));vector/=factor; offset=0.
            for hop in range(16):
                distance=mj.mj_ray(model,data,pose[:3,3]+offset*vector,vector,None,1,-1,gid)
                if distance<0 or (offset+distance)/factor>=near:break
                offset+=distance;point=pose[:3,3]+offset*vector
                body=mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[gid[0]]))
                local=(point-palm_position)@palm_rotation
                allowed=is_own_optical_plate(np,profile,body,local)
                row=dict(pixel_uv=[u,v],geom_id=int(gid[0]),body=body,axial_distance_m=offset/factor,
                         point_in_A_m=local.tolist(),nominal_optical_plate=allowed)
                rows.append(row)
                if not allowed:rejected.append(row)
                offset+=1e-7
            else:rejected.append(dict(pixel_uv=[u,v],reason='intersection_bound_exhausted'))
    return dict(near_intersections=rows,rejected_intersections=rejected,
        passed=not rejected,scope='nominal transparent optical plate; not real calibration acceptance')
