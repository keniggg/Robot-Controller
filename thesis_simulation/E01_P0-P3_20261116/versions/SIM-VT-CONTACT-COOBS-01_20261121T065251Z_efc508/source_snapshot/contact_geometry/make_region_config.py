"""Bind finite CAD pads to the current model; no trial is run."""
import hashlib
import json
from pathlib import Path
from sys import argv

root=Path(argv[1]).resolve()
base=root.parent
snapshot=root/'evidence/observed_start.json'
jaw=base/'SIM-E03-B-VT-01-JAW-GEOM_20261119T070250Z_a1ac89'/'pad_subpatch_correspondence.json'
engine=base/'SIM-REUSE-01_20261119T012026Z_3b8ebc'/'source_snapshot/.worktrees/protocol-v3-upgrade/tools/mujoco_digital_twin_server.py'
settling=root/'evidence/geometry_envelope.json'
model=root/'models/frozen_scene/model.xml'
n=json.loads(snapshot.read_bytes())
m=json.loads(jaw.read_bytes())
probe=json.loads(Path(argv[2]).read_bytes())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def ref(path):
    return {'path':str(path),'sha256':sha(path)}

assert sha(model)==n['model_sha256']==probe['model_sha256']
assert sha(jaw)==probe['pad_sha256']
config={
    'schema':'carton_finite_pad_contact_regions_v1','scope':'simulation-derived finite CAD pads used solely for contact guarding',
    'model_sha256':sha(model),'source_snapshot_sha256':sha(snapshot),
    'source_step':n['source_step'],'source_time_s':n['simulation_time_s'],
    'geometry_sources':{'finite_pad_correspondence':ref(jaw),'engine_contact_bounds':ref(engine),'inherited_support_envelope':ref(settling)},
    'allowed_phases':['finite_closure','post_stop_observe'],
    'geom_identity':{'target_obb':21,'carton_work_support_geom':23,'fixed_base_mount_geom':24},
    'pads':{},
    'bounds':{
        'max_normal_deviation_deg':30.,'max_contact_depth_m':.001,'max_normal_force_per_side_n':5.,
        'max_witness_plane_error_m':.00005,'point_xy_numeric_tolerance_m':1e-10,'compiled_vertex_match_tolerance_m':1e-7,
        'max_closure_horizontal_target_drift_m':.002
    },
    'bounds_basis':{
        'max_normal_deviation_deg':'original MAX_OPPOSED_CONTACT_NORMAL_ANGLE_DEG, applied to each local outward pad normal',
        'max_contact_depth_m':'frozen compiled solimp[2] shared by link7/link8 and target; stop at initial impedance span',
        'max_normal_force_per_side_n':'conservative per-side solved normal force cap equal to the unchanged 5 N model actuator effort limit',
        'max_witness_plane_error_m':'simulation witness-assignment precision; based on nearby zero-step static contact residuals; deliberately fail closed on a nearer but unverified side witness; no polygon dilation',
        'point_xy_numeric_tolerance_m':'arithmetic-only allowance for archived vertex coordinates, under two last stored polygon digits',
        'compiled_vertex_match_tolerance_m':'frozen rounded-coordinate agreement bound in independent JAW-GEOM study',
        'max_closure_horizontal_target_drift_m':'original MAX_SINGLE_FINGER_OBJECT_MOTION_M, applied to planar and full COM displacement after arrival'
    },
    'lateral_and_vertical_conditions':'retain exact compiled support checks from Capture, no active lift, original motion collision callback processes all contacts except finite pad matches in the two specified phases',
    'geom_contact_position_convention':'finger witness = world contact midpoint - signed distance * (normal pointing finger to target) / 2, then transform to finger body frame',
    'force_observed_convention':'normal_force_n > 0 and distance_m <= 0 and active solver EFC; no use of true side or force by estimator before sensor conversion',
    'electronic_skin_physical_map':None,
    'gripper_gap_scope':'signed joint coordinates and CAD full-mesh projected separation are distinct; no physical net gap mapping',
    'mj_steps':0,'hardware_connected':False,
}
for pair in m['pairs']:
    name=pair['carton_link']
    side,body_id,geom_id=('left',7,18) if name=='Link7' else ('right',8,20)
    mesh=root/'models/frozen_scene/assets'/f'{name}.STL'
    original_hash=next(x for y,x in m['sources_relative_to_thesis_root'].items() if y.startswith('versions/') and y.endswith(f'{name}.STL'))
    assert sha(mesh)==original_hash
    config['pads'][side]={
        'body_name':name,'body_id':body_id,'geom_id':geom_id,'geom_name':None,'joint_name':side+'_finger',
        'stl_sha256':original_hash,'compiled_patch_triangles':pair['exact_undirected_triangles_matched'],
        'plane_z_body_m':pair['carton_local_patch_plane_z_m'],'ordered_polygon_body_m':pair['boundary_ordered_in_raw_mesh_coords_m'],
        'outward_normal_body':[0.,0.,-1.],
    }
assert probe['identities']['fingers']==[config['pads'][side]['geom_id'] for side in ('left','right')]
print(json.dumps(config,ensure_ascii=False,indent=2))
