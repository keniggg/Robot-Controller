#!/usr/bin/python3
"""Independent actual-production GEN55 checks, immutable GEN54/GEN53 receipts."""
from pathlib import Path
import ast,base64,gzip,hashlib,json,math,os,platform,struct,sys,time,zlib,xml.etree.ElementTree as ET
from copy import deepcopy
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D=W/'.runtime/gen55_candidate_r1'
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
V=E/'ros_log/full_latest_gen41_restart_20261018T011222Z/verification'
OUT=V/'gen55_cad_collision_integration_review_r1'
assert os.path.ismount('/media/zhuyupei/SanStand');OUT.mkdir(exist_ok=True)
sys.dont_write_bytecode=True
uname=os.uname();platform.uname=lambda:platform.uname_result(*(tuple(uname)+(uname.machine,)))
platform.architecture=lambda *args,**kwargs:(str(8*struct.calcsize('P'))+'bit','ELF')
denied=[]
def boundary(event,args):
    bad=event.startswith(('socket.','subprocess.'))or event in ('os.system','os.exec','os.posix_spawn','os.fork','pty.spawn')
    if event=='open'and args and isinstance(args[0],(str,bytes,os.PathLike)):
        flags=args[2]if len(args)>2 and isinstance(args[2],int)else 0;mode=args[1]if len(args)>1 and isinstance(args[1],str)else ''
        if flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND)or any(c in mode for c in 'wax+'):
            p=Path(os.fsdecode(args[0])).resolve();bad=OUT!=p and OUT not in p.parents
    if bad:denied.append(dict(event=event,args=repr(args)[:300]));raise RuntimeError('offline boundary denied '+event)
sys.addaudithook(boundary)
sys.path[:0]=[str(D/'src/alicia_flexible_grasp_supervisor/src'),str(D/'src/alicia_grasp_modes/src'),str(W/'devel/lib/python3/dist-packages'),'/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
from genpy import Duration,Time
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from alicia_flexible_grasp.robot import observation_path_guard as guard
from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_curve_terminal_collision
from alicia_flexible_grasp.robot import finger_cad_separation as cad
from alicia_flexible_grasp.grasp import gripper_geometry as gg

def sha(b):return hashlib.sha256(b).hexdigest()
def serial(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError(type(x).__name__)
def load_ref(r):
    b=(Path(r['store_root'])/r['relative_path']).read_bytes();raw=gzip.decompress(b)
    assert sha(b)==r['gzip_sha256']and sha(raw)==r['object_sha256'];return json.loads(raw)
def curve_from(d,off=None):
    t=RobotTrajectory();t.joint_trajectory.joint_names=d['joint_names'];h=d['header'];t.joint_trajectory.header.seq=h['seq'];t.joint_trajectory.header.frame_id=h['frame_id'];ns=h['stamp_ns'];t.joint_trajectory.header.stamp=Time(ns//10**9,ns%10**9)
    for x in d['points']:
        p=JointTrajectoryPoint();p.positions=(np.array(x['positions'])+(0. if off is None else off)).tolist();p.velocities=x['velocities'];p.accelerations=x['accelerations'];p.effort=x['effort'];ns=x['time_from_start_ns'];p.time_from_start=Duration(ns//10**9,ns%10**9);t.joint_trajectory.points.append(p)
    return t
def hold_from(d,off=None):
    p=JointTrajectoryPoint();p.positions=(np.array(d['positions'])+(0. if off is None else off)).tolist();p.velocities=d['velocities'];p.accelerations=d['accelerations'];p.effort=d['effort'];return p
def main():
    started=time.perf_counter();cpu=time.process_time()
    roots=D/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    hashes={n:sha((roots/n).read_bytes())for n in ['observation_path_guard.py','contact_sequence_precheck.py','finger_cad_separation.py']}
    old=V/'gen54_actual_collision_analysis_r1/immutable_receipts_geometry_r1.json';original=json.loads(old.read_bytes())
    g53p=V/'gen53_actual_handoff_monitor_r1/final_review_r1.json';g53=json.loads(g53p.read_bytes())
    inputs=[dict(generation='GEN54',ref=r['receipt_reference'])for r in original['rows']]
    inputs +=[dict(generation='GEN53',ref=r['immutable_replay_reference'])for r in g53['strict_completed_deliveries']if r.get('immutable_replay_reference')]
    rows=[];firstcase=None
    for item in inputs:
        d=load_ref(item['ref']);fk=guard.SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names'])
        assert fk.model_sha256==d['model']['sha256'];assert isinstance(fk.finger_cad_model,cad.FingerCadModel)
        s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in d['scene'].items()})
        g=gg.GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in d['config']['evaluated_gripper'].items()})
        row=dict(generation=item['generation'],plan_id=d['binding']['plan_id'],receipt_reference=item['ref'],original_failure=d['failure'],curves={},canonical_CAD_model_loaded=True)
        kinds=[('original_nominal',None)]if item['generation']=='GEN53'else [('nominal_reconstructed',-(np.array(d['following_sample']['sdk_positions_rad'])-np.array(d['following_sample']['accepted_positions_rad']))),('recorded_raw_command',None)]
        for kind,off in kinds:
            curve=curve_from(d['checked_curve'],off);hold=hold_from(d['controller_desired'],off)
            if off is None:assert guard.wire_digest(curve)==d['checked_curve']['wire_sha256']
            checks={};begin=time.perf_counter()
            try:checks.update(terminal=contact_curve_terminal_collision(curve,fk,s,g,d['opening_m']),terminal_ok=True)
            except guard.ObservationPathError as exc:checks.update(terminal_ok=False,terminal_reason=str(exc),terminal_sample=getattr(exc,'contact_replay_sample',None))
            try:checks.update(continuous=guard.validate_observation_trajectory(curve,s,fk,g,d['opening_m'],hold),continuous_ok=True)
            except guard.ObservationPathError as exc:checks.update(continuous_ok=False,continuous_reason=str(exc),continuous_sample=getattr(exc,'contact_replay_sample',None))
            checks['elapsed_sec']=time.perf_counter()-begin;row['curves'][kind]=checks
        row['all_curves_continuous_pass']=all(x['continuous_ok']for x in row['curves'].values());rows.append(row)
        if firstcase is None:firstcase=(d,fk,s,g)
        print(json.dumps(dict(generation=item['generation'],plan_id=row['plan_id'],all_curves=row['all_curves_continuous_pass'],curves={k:dict(terminal=v['terminal_ok'],continuous=v['continuous_ok'],reason=v.get('continuous_reason'))for k,v in row['curves'].items()})),flush=True)
    d,fk,s,g=firstcase;T=fk(d['checked_curve']['points'][-1]['positions']);name,c,size=next(x for x in gg._stage_boxes(T,g,d['opening_m'],'y','z')if x[0]=='right_finger')
    assert gg._obb_overlap(c,T[:3,:3],size,s.center,s.rotation,s.size)
    mutants=[]
    for mutation in ['left_origin','left_axis','left_mimic','mesh_scale','mesh_path','extra_collision','fixed_tool_origin']:
        root=ET.fromstring(d['model']['xml'])
        if mutation=='left_origin':root.find("./joint[@name='left_finger']/origin").set('xyz','-0.0002 0.000503 0.131180183660255')
        if mutation=='left_axis':root.find("./joint[@name='left_finger']/axis").set('xyz','0 0 1')
        if mutation=='left_mimic':root.find("./joint[@name='left_finger']/mimic").set('multiplier','1')
        if mutation=='mesh_scale':root.find("./link[@name='Link7']/collision/geometry/mesh").set('scale','1 1 1.000001')
        if mutation=='mesh_path':root.find("./link[@name='Link7']/collision/geometry/mesh").set('filename','package://other/meshes/Link7.STL')
        if mutation=='extra_collision':root.find("./link[@name='Link7']").append(deepcopy(root.find("./link[@name='Link7']/collision")))
        if mutation=='fixed_tool_origin':root.find("./joint[@name='Grasp2tool']/origin").set('xyz','-0.0002 -0.0003 0.13119')
        xml=ET.tostring(root).decode();bad=guard.SerialUrdfFk(xml,d['checked_curve']['joint_names']);loaded=bad.finger_cad_model is not None
        bc,bs,bm=guard.gripper_target_collision_box(bad,g,d['opening_m'],name,T,c,size)
        overlap,proof=guard.gripper_target_overlap(bad,g,d['opening_m'],name,T,c,size,s)
        row=dict(mutation=mutation,CAD_loaded=loaded,returned_original_box=bool(np.array_equal(bc,c)and np.array_equal(bs,size)),narrow_model_absent=bm is None,original_collision_retained=overlap,proof=proof)
        assert not loaded and row['returned_original_box']and bm is None and overlap and proof is None,row;mutants.append(row)
    result=dict(kind='GEN55_independent_true_production_CAD_collision_integration_review',diagnostic_only=True,execution_authorized=False,production_sources_edited=False,
        candidate_root=str(D),candidate_source_sha256=hashes,input_refs=[dict(path=str(p),sha256=sha(p.read_bytes()))for p in (old,g53p)],
        rows=rows,model_mismatch_cases=mutants,all_recorded_original_curve_wire_SHA_exact=True,
        GEN54_dual_continuous_pass_count=sum(r['generation']=='GEN54'and r['all_curves_continuous_pass']for r in rows),
        GEN53_original_terminal_rejection_count=sum(r['generation']=='GEN53'and not r['curves']['original_nominal']['terminal_ok']for r in rows),
        source_hashes_unchanged={n:sha((roots/n).read_bytes())==h for n,h in hashes.items()},guard_denied_attempts=denied,
        complete_whole_arm_or_execution_success_claimed=False,elapsed_wall_sec=time.perf_counter()-started,elapsed_cpu_sec=time.process_time()-cpu)
    assert all(result['source_hashes_unchanged'].values())
    p=OUT/'production_replay_r1.json';p.write_text(json.dumps(result,ensure_ascii=False,indent=2,default=serial)+'\n');print('OUTPUT',p,'SHA256',sha(p.read_bytes()),flush=True)
if __name__=='__main__':main()
