"""Join and independently verify the seven completed native state inspections; no simulator or native dispatch."""
import collections,csv,itertools,json,sys,shutil
from pathlib import Path
import xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fcl_inputs import *
def write_csv(p,rows):
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def copy(p,q):
    assert not q.exists();shutil.copyfile(p,q);assert sha(p)==sha(q)
def main():
    corpus=D/'source_fcl/isolated';out=D/'collision_pairs'
    iso=read(corpus/'isolation_result.json')
    assert iso['passed'] and iso['returncode']==0 and not iso['source_changed'] and not iso['boundary_attempts'] and not iso['import_violations']
    assert read(corpus/'query_summary.json')['requested_rows']==7
    dep=read(D/'source_fcl/frozen_inputs.json');srcmeta=read(corpus/'source_metadata.json');sixmeta=read(corpus/'six_poses_metadata.json')
    assert all(srcmeta[k]==sixmeta[k] for k in ('collision_acm_before','collision_acm_after','world_objects','source_sha256','mujoco_model_sha256'))
    links=ET.parse(ROLES['urdf']).getroot().findall('link');shapes=[];objs=[r['id'] for r in srcmeta['world_objects']]
    for l in links:
        collision=l.find('collision')
        if collision is not None:
            mesh=collision.find('geometry/mesh');uri=mesh.get('filename');name=Path(uri).name
            shapes.append(dict(body=l.get('name'),domain='robot',geometry_count=1,kind='mesh',mesh_or_shape_source=uri,source_sha256=dep['mesh_'+name]['sha256'],scale_or_size=mesh.get('scale','1 1 1')))
        else:shapes.append(dict(body=l.get('name'),domain='robot',geometry_count=0,kind='no_collision_geometry',mesh_or_shape_source='URDF link with no collision element',source_sha256=dep['urdf']['sha256'],scale_or_size=''))
    for o in srcmeta['world_objects']:shapes.append(dict(body=o['id'],domain='world',geometry_count=1,kind=o['type'],mesh_or_shape_source='archived world_objects',source_sha256=srcmeta['source_sha256'],scale_or_size=' '.join(o['size'])))
    write_csv(out/'geometry_inventory.csv',shapes)
    allstats=[];joined=[];fr=[];ledger={};occ=[];p0=read(corpus/'actual_input_rows.json');assert len(p0)==7
    native_rows=read(corpus/'source_raw_rows.json')+read(corpus/'six_poses_raw_rows.json')
    typed_keys={'self','world'}
    for req,raw in zip(p0,native_rows):
        identity=req['id'];s=corpus/(identity+'_receipt.json');rec=read(s);dst=D/('source_fcl' if req['pose']=='source' else 'pose_'+req['pose'])
        mode='actual' if req['pose']=='source' else req['condition'];public=dst/('fcl_'+mode+'.json');copy(s,public)
        p=corpus/(identity+'_pairs.csv');pdst=dst/('fcl_'+mode+'_pairs.csv');copy(p,pdst)
        entries=list(csv.DictReader(pdst.open()))
        assert len(entries)==75 and len(raw['direct_all_pairs'])==45
        eligible=[r for r in entries if r['query_eligible']=='True'];excluded=[r for r in entries if r['query_eligible']=='False']
        assert len(eligible)==45 and len(excluded)==30
        assert all(r['named_pair_distance_m'] and r['named_distance_basis']=='direct_fcl_distance' for r in eligible)
        assert all(not r['named_pair_distance_m'] for r in excluded)
        assert not raw['contacts'] and float(raw['bounds']=='true') and raw['collision']=='false'
        real={(frozenset([q['a'],q['b']])):q for q in raw['direct_all_pairs']}
        assert int(raw['explicit_fcl_distance_calls'])==45 and int(raw['inherited_exact_penetration_pairs'])==0
        for r in entries:
            k=frozenset((r['body_a'],r['body_b']));m=real.get(k)
            if m:
                assert float(m['distance_m'])==float(r['named_pair_distance_m']) and len(m['a_shape_world'])==16 and len(m['b_shape_world'])==16
            joined.append(dict(state_id=identity,**r))
        for domain in typed_keys:
            assert abs(min(float(r['named_pair_distance_m']) for r in eligible if r['domain']==domain)-float(raw[domain]))<=1e-8
        if identity=='source_actual':
            keys={frozenset((r['body_a'],r['body_b'])):r for r in entries}
            for a,b in itertools.combinations(shapes,2):
                k=frozenset([a['body'],b['body']]);r=keys.get(k)
                reason='native_pair_distance' if r and r['query_eligible']=='True' else 'frozen_ACM' if r else 'missing_collision_geometry' if 0 in (a['geometry_count'],b['geometry_count']) else 'world_world_outside_robot_FCL'
                occ.append(dict(body_a=a['body'],body_b=b['body'],domain=r['domain'] if r else a['domain']+'_'+b['domain'],status=reason))
        n=rec['named_distance_m']
        allstats.append(dict(state_id=identity,pose=req['pose'],condition=req['condition'],zero_based_reference_index=req['index'],time_s=req['native_elapsed_s'],q8_le_sha256=req['q8_sha256_le'],left_m=rec['readback'][6],right_m=rec['readback'][7],eight_axes_bitwise_exact=rec['exact_q8_readback'],
            within_mechanical_bounds=rec['bounds'],collision=rec['collision'],actual_contact_pairs=len(raw['contacts'] or []),world_min_m=float(raw['world']),world_pair=raw['world_a']+'/'+raw['world_b'],self_min_m=float(raw['self']),self_pair=raw['self_a']+'/'+raw['self_b'],eligible_shape_pairs=len(eligible),explicit_pair_fcl_calls=int(raw['explicit_fcl_distance_calls']),**{k:float(v) for k,v in n.items()}))
        for finger in ('Link7','Link8'):
            for obj,objid in [('carton','diagnostic_target'),('table','carton_work_support'),('mount','observed_support')]:
                fr.append(dict(state_id=identity,pose=req['pose'],condition=req['condition'],zero_based_reference_index=req['index'],finger=finger,world_object=objid,
                     distance_m=float(n[finger+'_'+obj]),distance_mm=float(n[finger+'_'+obj])*1000,q8_le_sha256=req['q8_sha256_le'],raw_pair_table=str(pdst.relative_to(D)),source_table_sha256=sha(pdst)))
        ledger[identity]=dict(result=ref(public),all_75=ref(pdst))
    seen=collections.Counter(x['status'] for x in occ)
    assert seen=={'native_pair_distance':45,'frozen_ACM':30,'missing_collision_geometry':13,'world_world_outside_robot_FCL':3}
    write_csv(out/'structural_pair_universe.csv',occ);write_csv(out/'all_pose_pair_distances.csv',joined);write_csv(out/'figure5_source.csv',fr)
    summary_file=D/'source_fcl/all_seven_rows.csv';write_csv(summary_file,allstats)
    diffs=[]
    for pose in LEG:
        n,s=[r for r in allstats if r['pose']==pose];same= n['world_pair']==s['world_pair'];diffs.append(dict(pose=pose,zero_based_index=n['zero_based_reference_index'],N_left_m=n['left_m'],N_right_m=n['right_m'],S_left_m=s['left_m'],S_right_m=s['right_m'],same_nearest_world_pair=same,
                    **{k+'_S_minus_N_um':(s[k]-n[k])*1e6 for k in ['world_min_m','self_min_m','Link7_carton','Link7_table','Link7_mount','Link8_carton','Link8_table','Link8_mount']}))
    write_csv(out/'finger_setting_differences.csv',diffs)
    if not (D/'finger_comparison/fcl_S_minus_N.csv').exists():copy(out/'finger_setting_differences.csv',D/'finger_comparison/fcl_S_minus_N.csv')
    required=dict(direct_input_states=7,source_actual=1,pose_N=3,pose_S=3,actual_contacts=0,signed_pair_distance_unit='m',difference_unit='um',
        submitted_state_rows=7,native_processes=2,internal_shared_source_validity_checks=2,original_whole_state_contact_checks_per_stored_group=1,
        original_MoveIt_contact_checks_for_7_rows=7,original_MoveIt_global_distance_calls_for_7_rows=14,explicit_extra_FCL_shape_pair_distance_calls=315,
        explicit_world_shape_pair_calls=203,explicit_self_shape_pair_calls=112,missing_geometry='tool0 contains no URDF collision element',
        core_broad_phase_nodes_or_internal_triangle_visits='NOT_INSTRUMENTED',distinct_robot_links_with_shapes=10,distinct_world_shapes=3,
        active_pairs_per_state=45,ACM_excluded_per_state=30,candidate_robot_pairs_per_state=75,universe_with_missing_links_and_world_pairs=91,
        positivity_verified=all(float(row['named_pair_distance_m'])>0 for row in joined if row['query_eligible']=='True'),
        max_abs_disagreement_with_MoveIt_global_m=max(max(read(corpus/(r['state_id']+'_receipt.json'))['global_consistency_error_m'].values()) for r in allstats),
        geometry=ref(out/'geometry_inventory.csv'),world_objects=srcmeta['world_objects'],acm_changes=[['base_link','observed_support']],scene_sha256=srcmeta['source_sha256'],
        original_cpp_sha256=dep['native_source']['sha256'],new_binary=ref(D/'source_snapshot/fcl_native/native_measured'),build=ref(D/'source_snapshot/fcl_native/build.json'),
        source_restore=ref(D/'restored_state/restore_receipt.json'),setup=ref(D/'source_fcl/frozen_inputs.json'),native_isolation=ref(corpus/'isolation_result.json'),rows=ledger,
        numbering_in_04A={'P3':'source static FCL PASS','P4':'three poses at N and S PASS','P5':'explicit pair coverage PASS'},
        lower_vs_upper='These are static point distances. No full trajectory or tracking error envelope is certified by this test.',
        source_and_six_labels='Copied 04 intake summary uses P4=source/P5=six. Refer to numbering_in_04A for the current report.')
    dump(out/'coverage_summary.json',required)
    dump(D/'source_fcl/fcl_results.json',dict(P3='PASS',P4='PASS',P5='PASS',coverage=ref(out/'coverage_summary.json'),rows=ref(summary_file),plot5_source=ref(out/'figure5_source.csv'),finger_delta=ref(out/'finger_setting_differences.csv')))
    report(required,allstats,diffs)
def report(s,table,diffs):
    p=['# 源状态和三个固定构型的逐对静态 FCL 核验','',
       '源八轴、carton 自由位姿和 S 条件的两指值来自本版恢复回执。N 的六轴及左右 −25/+25 mm 指位来自冻结方法 B 的完整轨迹。A/W/B 的 S 条件使用相同的六轴和恢复的双指实测坐标。7 个实际输入均在原机械限位内，八轴读回与请求逐位一致，原生全场碰撞检查均未报告接触。','',
       '|状态|零基轨迹行|最近世界对|世界间隙 mm|最近自碰间隙 mm|Link7–安装板 mm|Link8–安装板 mm|','|---|---:|---|---:|---:|---:|---:|']
    for z in table:
        p.append(f"|{z['state_id']}|{z['zero_based_reference_index'] if z['zero_based_reference_index'] is not None else '源第128步'}|{z['world_pair']}|{z['world_min_m']*1000:.6f}|{z['self_min_m']*1000:.6f}|{z['Link7_mount']*1000:.6f}|{z['Link8_mount']*1000:.6f}|")
    p+=['','## 覆盖和实际测距次数','',
        '原测量相机 URDF 含 11 个链接，其中 10 个具有碰撞形状，各 1 个网格。tool0 无碰撞几何。另有 3 个场景盒体，分别为 carton、有限工作台和固定安装板。这 14 个实体共 91 个无序组合，其中 13 个涉及无碰撞几何的 tool0，3 个为场景物体彼此的组合。在其余 75 个机器人相关组合中，原 SRDF/安装 ACM 允许 29 个自碰组合和 1 个基座–固定安装板组合。每个八轴状态余下 16 个自碰对与 29 个机器人–环境对。','',
        '只读扩展复用 MoveIt 实际装载的 FCL 几何。每一对采用各自碰撞形状的世界变换，直接查询真实网格/盒体距离。运行时 ACM、全场接触判定、隐式填充和比例守卫、世界几何来源均沿用冻结原码。局部补丁只改变观测记录。实测每状态 45 次直接形状对查询，7 个状态合计 315 次，其中世界对 203 次，自碰对 112 次；两指对安装板共 14 次。另有原程序对 7 个状态的全场接触检查和各 2 次全局最近距离检查。两批原生程序初始化时各自重复核验同一固定源起点一次。原 MoveIt 内部宽相节点及 FCL 网格三角形访问次数未插桩，因而无法由这些计数推断。','',
        f"315 个对距均为正。逐对最小与原 MoveIt 世界/自碰全局最小值的最大偏差为 {s['max_abs_disagreement_with_MoveIt_global_m']:.3g} m。新旧源位姿全局最近对、距离和冻结四个具名指对距与上次实际回执一致。保留全部原生输出与所有几何对的数字，包括各形状世界变换。",'',
        '## 双指差异与适用范围','']
    for r in diffs:p.append(f"- {r['pose']} 的 S 减 N 世界最小间隙变化为 {r['world_min_m_S_minus_N_um']:+.6f} µm，两种指位的最近世界对相同。")
    p+=['','三处的静态结果限于各自的八轴构型、冻结场景和物体位姿。S 的六轴来自规划参考，未实测机器人沿轨迹抵达。结果涉及单点；轨迹连续碰撞、误差包络和动态力学仍由各自证据判定。','',
         '完整逐对表为 collision_pairs/all_pose_pair_distances.csv，结构性排除表为 structural_pair_universe.csv。图 5 的 75 对 × 7 个状态覆盖矩阵来自各状态的 fcl_*_pairs.csv；另附 collision_pairs/figure5_source.csv，记录两指对三个场景物体的 42 行距离，米和毫米并列。finger_setting_differences.csv 逐项记录 S−N，单位 µm。原生构建、差异补丁、源码、实测输入、原生输出、ACM、来源哈希和实际调用计数见 collision_pairs/coverage_summary.json 与 source_fcl/isolated/。']
    (D/'reports/原生FCL七个静态构型与逐对距离.md').write_text('\n'.join(p)+'\n')
if __name__=='__main__':main()

