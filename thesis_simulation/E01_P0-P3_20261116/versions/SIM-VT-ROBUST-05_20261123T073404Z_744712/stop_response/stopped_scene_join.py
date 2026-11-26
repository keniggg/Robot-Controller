"""Audit the actual source rows joining eight measured joints, object pose and phase-specific collision evidence."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from audit_historical_stops import digest, manifest, rows

root=Path(__file__).resolve().parents[1]
out=root/'stop_response'
parent=root.parent
def version(prefix):
    (result,)=parent.glob(prefix+'_*')
    return result
sources=[]
def check(path):
    version_dir=parent/path.relative_to(parent).parts[0]
    actual=digest(path)
    assert actual==manifest(version_dir)[path.relative_to(version_dir).as_posix()]
    sources.append(dict(path=str(path),sha256=actual))
    return path
windows=list(csv.DictReader((out/'stop_metrics.csv').open()))
coverage=[]
joints=[]
for w in windows:
    k=w['series']
    r27=k in ('G1','G2','G3','G4')
    meta=json.loads((root/'raw_index'/f'{k}.json').read_text())
    rpath,=[Path(p) for p in meta['source_files'] if p.endswith('/trajectory.jsonl')]
    lo,hi=map(int,(w['T1_step'],w['T5_step']))
    raw_positions=[]
    raw_quats=[]
    quat_readback_diffs=[]
    forbidden=0
    finger_rows=0
    has_contacts=0
    with np.load(root/meta['raw_npz']) as b:
        ids=b['source_step']; flag=(ids>=lo)&(ids<=hi)
        for nm in ('q_actual','sim_time_s'):
            if nm=='q_actual':q=b[nm][flag]
            else:sim=b[nm][flag]
    h=hashlib.sha256()
    first=None
    with rpath.open('rb') as handle:
        for index,line in enumerate(handle):
            h.update(line)
            # Physical source steps in the ordinal mapping are checked in-stream before acceptance.
            if first is None:
                f=json.loads(line);first=f['round_step' if r27 else 'source_step']
            if not lo<=index+first<=hi: continue
            raw=json.loads(line)
            step=raw['round_step' if r27 else 'source_step']
            assert step==index+first and step==lo+len(raw_positions)
            a=raw.get('measurement',raw)
            pos=a['target_position_m' if r27 else 'target_pos_m'];quat=a['target_quaternion_wxyz']
            assert len(pos)==3 and len(quat)==4 and np.isfinite(pos+quat).all() and abs(np.linalg.norm(quat)-1)<1e-8
            qa=a['joint_qpos' if r27 else 'robot_qpos']
            tm=raw['simulation_time_sec' if r27 else 'simulation_time_s']
            assert np.array_equal(qa,q[step-lo]) and abs(tm-sim[step-lo])<1e-10
            if not r27:
                assert np.array_equal(raw['qpos'][:11],qa+pos)
                quat_readback_diffs.append(float(np.max(np.abs(np.array(raw['qpos'][11:])-quat))))
                quat=raw['qpos'][11:15]
            pairs=a['contact_pairs' if r27 else 'all_pairs']
            reject=a['close_contact_evidence']['disallowed_contacts'] if r27 else a['forbidden_non_support_pairs']
            fg=[p for p in pairs if p['target_finger']] if r27 else a['strict_pad_contacts']
            forbidden+=bool(reject);finger_rows+=bool(fg);has_contacts+=bool(pairs)
            raw_positions.append(pos);raw_quats.append(quat)
            joints.append(dict(series=k,source_step=step,simulation_s=tm,px_m=pos[0],py_m=pos[1],pz_m=pos[2],qw=quat[0],qx=quat[1],qy=quat[2],qz=quat[3],q8_match=True,observed_contact_records=len(pairs),disallowed_contact_records=len(reject),finger_contact_records=len(fg)))
    file_sha=h.hexdigest()
    assert file_sha==meta['source_files'][str(rpath)]['expected_sha256'] and len(raw_positions)==hi-lo+1
    sources.append(dict(path=str(rpath),sha256=file_sha))
    pos=np.array(raw_positions); quat=np.array(raw_quats)
    # Relative quaternion angle via norm gives stable small rotations, retaining the same SO(3) antipodal convention.
    q0=quat[0]/np.linalg.norm(quat[0])
    quat=quat/np.linalg.norm(quat,axis=1,keepdims=True)
    quat=np.where((quat@q0)[:,None]<0,-quat,quat)
    angle=4*np.arctan2(np.linalg.norm(quat-q0,axis=1),np.linalg.norm(quat+q0,axis=1))
    coverage.append(dict(series=k,group=w['source_group'],source_file=str(rpath.relative_to(parent)),sha256=file_sha,step_from=lo,step_to=hi,rows=len(pos),synchronized_finite_pose_and_q8_rows=len(pos),rows_with_contact_records=has_contacts,rows_with_finger_contact=finger_rows,rows_with_forbidden_contact=forbidden,T1_T5_max_translation_from_T1_mm=np.linalg.norm(pos-pos[0],axis=1).max()*1000,T1_T5_max_rotation_from_T1_deg=np.rad2deg(angle.max()),raw_carton_position_field='measurement.target_position_m' if r27 else 'target_pos_m / qpos[8:11]',raw_object_orientation_field='measurement.target_quaternion_wxyz' if r27 else 'target_quaternion_wxyz / qpos[11:15]',max_quaternion_component_difference=(max(quat_readback_diffs) if quat_readback_diffs else None),quaternion_component_nonexact_rows=(sum(d>0 for d in quat_readback_diffs) if quat_readback_diffs else None),raw_joint_field='measurement.joint_qpos' if r27 else 'robot_qpos / qpos[:8]',object_kind='r27_component_box' if r27 else 'frozen_carton',all_scene_clearance_recorded_rows=0))
native1=version('SIM-VT-ROBUST-01')
diag=version('SIM-VT-OBSPOSE-03-TRACK-DIAG-01')
n04=version('SIM-VT-ROBUST-04A')
online=version('SIM-VT-M3-ONLINE-01')
sconfig=json.loads(check(online/'plans/approach/native_admission.json').read_text())
allpairs=json.loads(check(n04/'collision_pairs/coverage_summary.json').read_text())
for p in (native1/'scripts/endpoint_native.py',native1/'collision_analysis/endpoint_native/native_measured.cpp',diag/'candidate_trajectories/native_readonly_r2/native_measured.cpp',diag/'candidate_trajectories/plan/stop_native/archive_fingers_carton_request.json',diag/'candidate_trajectories/plan/stop_native/archive_fingers_carton_result.json',n04/'collision_pairs/structural_pair_universe.csv',online/'source/worktree/simulation_validation/research_carton_contact_regions.py',online/'source/worktree/simulation_validation/research_contact_coobs.py',online/'configs/contact_regions.json'):
    check(p)
rows(out/'stopped_scene_coverage.csv',coverage)
rows(out/'stopped_scene_pose_rows.csv',joints)
rows(out/'stopped_scene_join_lineage.csv',sources)
r27=[r for r in coverage if r['object_kind']=='r27_component_box']
carton=[r for r in coverage if r['object_kind']=='frozen_carton']
section="""
### 停止窗逐步物体位姿与全场接口核对

下表直接取原 trajectory.jsonl，在同一记录内核对物体平移、wxyz 四元数、八轴实际位置和仿真时间。四条 carton 轨迹将它们与同一行 qpos[:8]、qpos[8:11]、qpos[11:15] 逐项核对。八轴和平移逐值相同，四元数采用积分状态自由关节原值。配对表另列 body 四元数回读的浮点差异，最大分量差小于 1.0×10⁻¹⁵。r27 使用 measurement 内的原字段，物体为 r27 组件盒。T1 至 T5 包含两个端点。表内位姿变化是相对于 T1 的采样最大值。

|源执行|带同一步八轴与物体位姿|指面触及物体的步数|原守卫记录的禁碰步数|物体最大平移 mm|物体最大转角 °|
|---|---:|---:|---:|---:|---:|
"""
for x in coverage:
    section+="|{}|{}/{}|{}|{}|{:.7f}|{:.7f}|\n".format(x['series'],x['synchronized_finite_pose_and_q8_rows'],x['rows'],x['rows_with_finger_contact'],x['rows_with_forbidden_contact'],x['T1_T5_max_translation_from_T1_mm'],x['T1_T5_max_rotation_from_T1_deg'])
section+=f"""
8 条轨迹共 {len(joints):,} 行均具备同一步物体位姿和八轴实际位置，其中 carton 为 {sum(x['rows'] for x in carton):,} 行。四条 carton 均出现了物体位姿变化。原动态守卫逐步保存实际接触记录 all_pairs、有限工作面判定 strict_pad_contacts 和相位相关的 forbidden_non_support_pairs。r27 使用 measurement.contact_pairs 及 close_contact_evidence.disallowed_contacts。分离中的禁碰几何对不会出现在这些接触列表；carton 的 footprint_clearance_m 为目标支撑足迹的台面边界余量。

原生接口需要区分三种场景：

- ROBUST-04A 的冻结无接触场景登记了每姿态 {allpairs['candidate_robot_pairs_per_state']} 个候选体对，其中 {allpairs['active_pairs_per_state']} 对计算实际净距，{allpairs['ACM_excluded_per_state']} 对沿用原 ACM。它与 r27 的无限支撑面模型不同。ROBUST-01 的 endpoint_native.query 批量接收八轴状态，在 native_measured.cpp 的 inspect_archived_or_counterfactual_states 分支明确拒绝 carton_pose。直接使用此接口会把各步的实际纸盒姿态固定为同一个归档起点。
- TRACK-DIAG 的旧只读 native_readonly_r2 原生接口能够接收单次请求一个 carton_pose 及八轴状态，且在同一矩阵上保留原 world 和 self 检查。实际归档了单个终端场景的验证请求/回执。其代码在检测到碰撞时写接触体对和深度；仅在无碰撞分支计算全局净距。该接口将整个 Link7/Link8–carton 对作为体级几何，接触期无法按当前 witness、面片边界、法向、力和相位分别处理允许区与禁碰区。只改输入位姿，所得碰撞标志或全局最小值会混入预定的夹垫接触。
- M3-ONLINE 的原生非接触接近认证只对 {sconfig['checked_reference_count']:,} 个参考状态进行了离散 FCL 检查。之后进入有限闭合及保持，运行时 MuJoCo 针对每个实际接触点判定。configs/contact_regions.json 保存了左右有限工作面与适用阶段。research_carton_contact_regions.py:110–182 验证接触见证点、法向、深度及力；research_contact_coobs.py:504–538 保存原判定和八轴状态。检查过的封存接口均未出具这段历史逐步、同物体位姿、具有有限面片语义的全场分离净距。

因此已有状态足以支持后续离线距离重建。要完成全场制动逼近复算，须为本次实际接触阶段绑定对应的模型、逐步物体位姿及碰撞策略，验证允许的工作面接触不掩盖同一指体的其他禁碰部位，并对各步未接触的所有应检对计算距离。如需覆盖两个 2 ms 采样之间的运动，还要取得适用的连续覆盖证明。现有两指对工作台的逐步数值仍有效；方法 B 的运动中八轴制动界仍待独立实验。

[各执行覆盖与原字段名](../stop_response/stopped_scene_coverage.csv) · [逐步物体位姿与同一步核验](../stop_response/stopped_scene_pose_rows.csv) · [原生源码、原请求及数据 SHA-256](../stop_response/stopped_scene_join_lineage.csv)
"""
report=root/'reports'/'停止响应与制动距离分析.md'
text=report.read_text().split('\n### 停止窗逐步物体位姿与全场接口核对\n')[0]
report.write_text(text.rstrip()+'\n'+section)
print(len(joints),"verified same-step joints and object poses")
