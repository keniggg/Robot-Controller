"""Pure file-only check of frozen camera, hand-eye and FK provenance."""
import ast, hashlib, json, math, re, sys
from pathlib import Path
import xml.etree.ElementTree as ET

def offline(event, args):
    if event in ('socket.connect', 'socket.bind', 'socket.sendto', 'subprocess.Popen', 'os.system'):
        raise RuntimeError('offline audit prohibits '+event)
sys.addaudithook(offline)
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT=Path('/home/zhuyupei/alicia_wa_full')
W=ROOT/'.worktrees/protocol-v3-upgrade'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
OUT=Path(__file__).parent
PREFIX='handeye_live_fixed_board_20261124T021424164516Z'
SOURCES={}
def raw(p):
    b=p.read_bytes(); SOURCES[str(p)]=hashlib.sha256(b).hexdigest(); return b
def read(p): return json.loads(raw(p))
def select_definitions(p,names):
    tree=ast.parse(raw(p).decode())
    selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
    assert {n.name for n in selected}==set(names)
    return ast.fix_missing_locations(ast.Module(body=selected,type_ignores=[]))
scope=dict(np=np,math=math,ET=ET,hashlib=hashlib)
metric=W/'.runtime/audit_joint_metric_identifiability.py'
exec(compile(select_definitions(metric,['rotation','MetricFk']),str(metric),'exec'),scope)
model=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
eye=W/'.runtime/candidate_models/expanded_metric_20260929/d405_expanded_metric_candidate_eye_on_hand.yaml'
xml=raw(model).decode(); fk=scope['MetricFk'](xml)
assert SOURCES[str(model)]=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
eyedata=yaml.safe_load(raw(eye));t=eyedata['transformation']
assert SOURCES[str(eye)]=='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c'
rotation=Rotation.from_quat([t[k] for k in ('qx','qy','qz','qw')])
X=np.eye(4);X[:3,:3]=rotation.as_matrix() if hasattr(rotation,'as_matrix') else rotation.as_dcm();X[:3,3]=[t[k] for k in ('x','y','z')]
tabletop=W/'src/alicia_grasp_modes/src/alicia_grasp_modes/tabletop.py'
projection=dict(np=np)
exec(compile(select_definitions(tabletop,['_project_pixels','project_base_to_pixel']),str(tabletop),'exec'),projection)
dirs=[M/'gen36_wide_board_20261121_c01',M/'gen36_wide_board_20261121_c35',M/(PREFIX+'_wriststart_s01_j5')]
dirs.extend(sorted(p for p in M.glob(PREFIX+'_s*') if re.search(r'_s(0[1-9]|1[0-2])_j[1-6]$',p.name)))
rows=[];skipped=[];refintrinsics=None
for directory in dirs:
    terminal=read(directory/'terminal.json')
    if terminal.get('status')!='completed':
        skipped.append(dict(directory=str(directory),status=terminal.get('status'),reason=terminal.get('reason')));continue
    model_data=raw(directory/'robot_description.urdf')
    assert hashlib.sha256(model_data).hexdigest()==SOURCES[str(model)]
    for f in sorted(directory.glob('*geometry.json')):
        d=read(f)
        if not all(k in d for k in ['T_base_tool','T_tool_camera','T_camera_board','T_base_board','accepted_positions_rad']):continue
        A, x, B, Y=[np.asarray(d[k]) for k in ['T_base_tool','T_tool_camera','T_camera_board','T_base_board']]
        F=fk(np.asarray(d['accepted_positions_rad'])[:6])
        intr=d['camera_parameters']['runtime_profile']['geometry_intrinsics']
        if refintrinsics is None:refintrinsics=intr
        rows.append(dict(path=str(f),source_stamp_ns=d['source_stamp_ns'],accepted_stamp_ns=d['accepted_stamp_ns'],
            frame=d['quality']['camera_frame'],X_max_abs_difference=float(np.max(np.abs(x-X))),
            FK_translation_difference_mm=float(np.linalg.norm(A[:3,3]-F[:3,3])*1000),
            FK_rotation_difference_deg=float(np.linalg.norm((Rotation.from_matrix(A[:3,:3].T@F[:3,:3]) if hasattr(Rotation,'from_matrix') else Rotation.from_dcm(A[:3,:3].T@F[:3,:3])).as_rotvec())*180/math.pi),
            saved_board_product_max_abs_difference=float(np.max(np.abs(A@x@B-Y))),
            same_geometry_intrinsics_as_c01=intr==refintrinsics,
            rectification_axes_unchanged=d['camera_parameters']['runtime_profile']['rectification']['physical_camera_axes_changed'] is False))
        assert d['quality']['camera_frame']=='camera_link'
        assert np.max(np.abs(x-X))<1e-12 and np.max(np.abs(A@x@B-Y))<1e-12
oldreport=read(M/'gen5_camera_arm_parameters_review_20261122_a01/arm/report.json')
historical_source_comparison=[]
for path,sha in oldreport['sources'].items():
    p=Path(path)
    if p.suffix not in ('.py','.cpp','.hpp','.yaml','.urdf'):continue
    data=raw(p)
    historical_source_comparison.append(dict(path=path,historical_sha256=sha,current_sha256=hashlib.sha256(data).hexdigest(),matches=hashlib.sha256(data).hexdigest()==sha))
for rel in ['src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py','src/alicia_flexible_grasp_supervisor/scripts/handeye_transform_node.py','src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py','.runtime/candidate_models/expanded_metric_20260929/handeye_candidate_config.yaml','.runtime/full_startup_candidate/candidate_pair_and_simulation.launch']:
    raw(W/rel)
K=[refintrinsics[k] for k in ('fx','fy','cx','cy')]
u=np.array([K[2],K[2]+30,K[2]-40]);v=np.array([K[3],K[3]-20,K[3]+10]);z=np.array([.2,.3,.4])
points=projection['_project_pixels'](z,u,v,K)
optical=np.stack(((u-K[2])*z/K[0],(v-K[3])*z/K[1],z),axis=-1)
OPT=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
assert np.array_equal(points,optical@OPT.T)
inverse=np.asarray([projection['project_base_to_pixel'](point,np.eye(4),K) for point in points])
out=dict(scope='Read-only source and closed file evidence. No ROS calls, devices, fitting, or actions.',
    snapshot_selection='Two historical c01/c35 directories and current wriststart plus closed s01-s12 only; later active work excluded.',
    count=len(rows),rows=rows,skipped=skipped,source_sha256=SOURCES,historical_source_comparison=historical_source_comparison,
    maximum=dict(X_matrix_abs=max(r['X_max_abs_difference'] for r in rows),FK_translation_mm=max(r['FK_translation_difference_mm'] for r in rows),FK_rotation_deg=max(r['FK_rotation_difference_deg'] for r in rows),board_product_abs=max(r['saved_board_product_max_abs_difference'] for r in rows)),
    projection_check=dict(OpticalToCameraLink=OPT.tolist(),same_as_tabletop=True,pixel_roundtrip_max_abs=float(np.max(np.abs(inverse-np.stack((u,v),axis=-1))))),
    original_historical_feedback_summary={k:oldreport[k] for k in ['axis_codec','raw','dynamic_tf_max_mm_deg','camera_fk_closed_loop']},
    caveat='Software identity and internal closure do not prove physical frame accuracy, board immobility, calibration observability, or mechanical integrity.')
with (OUT/'results.json').open('x') as f:json.dump(out,f,ensure_ascii=False,indent=2,allow_nan=False)
print(json.dumps({'count':len(rows),'skipped':skipped,'maximum':out['maximum'],'source_drift':[r['path'] for r in historical_source_comparison if not r['matches']]},ensure_ascii=False))
