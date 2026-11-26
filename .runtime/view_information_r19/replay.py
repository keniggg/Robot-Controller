#!/usr/bin/env python3
"""Two-second exact-source observation search comparison; no motion I/O."""
import hashlib,importlib.util,json,os,resource,socket,sys,time
from pathlib import Path
blocked=[]
class NoSocket(socket.socket):
    def __new__(cls,*a,**kw):blocked.append('socket');raise RuntimeError('offline sockets prohibited')
socket.socket=NoSocket
import numpy as np
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
ROOT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/planning_view_repair_20261027T071214Z/view_geometry')
W=Path(__file__).resolve().parents[2]
kind=sys.argv[1];label=sys.argv[2]
if kind=='before':
    for name in ('observation_information_uncertainty','observation_view_utility','observe_return_visual','reachable_observation_views'):
        full='alicia_grasp_modes.'+name
        path=ROOT/'source_before/src/alicia_grasp_modes/src/alicia_grasp_modes'/f'{name}.py'
        spec=importlib.util.spec_from_file_location(full,path);module=importlib.util.module_from_spec(spec)
        sys.modules[full]=module;spec.loader.exec_module(module)
else:
    from alicia_grasp_modes import reachable_observation_views as module
source=json.loads((ROOT/'source.json').read_bytes());assert source['exact_source']
with np.load(str(ROOT/'source.npz')) as arrays:
    request=dict(source['source'],**{key:arrays[key].copy() for key in
        ('points_base','corners_base','center_base','tool_from_camera','base_from_tool')})
    request['arrival_projection']=dict(audit=source['arrival_audit'],**{key:arrays[key].copy() for key in
        ('prism_base','rgb_valid','invalid_integral')})
fixture=json.loads((W/'src/alicia_flexible_grasp_supervisor/tests/fixtures/contact_joint_terminal_20261027.json').read_bytes())
fk=SerialUrdfFk(fixture['model_xml'],['Joint%d'%i for i in range(1,7)])
assert fk.model_sha256==source['search']['model_sha256']
original=json.loads(Path(source['source_audit_path']).read_bytes())
error=original['selected']['observation_view']['proposal']['endpoint_checks']['arrival_error_box_visibility']['goal_error_bounds_rad']
args=dict(source=request,current_joint_positions=source['current_joint_positions'],fk=fk,
    gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003),
    opening_width_m=source['opening_width_m'],gaps=source['gaps'],depth_uncertainty_m=.003,
    side_depth_uncertainty_m=.003,joint_error_bounds_rad=source['joint_error_bounds_rad'],
    endpoint_error_bounds_rad=error,predicted_gain_target_m=.002,max_seconds=2.,max_iterations=96,max_directions=2)
start=time.monotonic();usage=resource.getrusage(resource.RUSAGE_SELF)
rows,audit=module.generate_reachable_observation_views(**args)
end=resource.getrusage(resource.RUSAGE_SELF)
out=dict(kind=kind,source_npz_sha256=source['source_npz_sha256'],source_audit_sha256=source['source_audit_sha256'],
    candidates=rows,audit=audit,wall_sec=time.monotonic()-start,cpu_sec=end.ru_utime+end.ru_stime-usage.ru_utime-usage.ru_stime,
    socket_attempts=blocked,whole_arm_or_path_checked=False,physical_actions=False)
(ROOT/f'{label}.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
print(json.dumps(dict(label=label,wall_sec=out['wall_sec'],audit=audit,candidates=[dict(q=row['q'],
    gain=row['endpoint_checks']['missing_side_view_gain'],camera=row['T_base_camera_link']) for row in rows]),indent=2))
