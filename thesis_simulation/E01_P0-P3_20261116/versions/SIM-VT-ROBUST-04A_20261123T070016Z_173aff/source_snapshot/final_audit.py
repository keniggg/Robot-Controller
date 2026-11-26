"""Read current-version witnesses; issue checks without a simulator or an executor."""
import csv,hashlib,json
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
def filej(p):return json.loads((R/p).read_bytes())
def H(p):return hashlib.sha256((R/p).read_bytes()).hexdigest()
def tab(p):
    with (R/p).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def emit(p,obj):
    with (R/p).open('x',encoding='utf-8') as f:json.dump(obj,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def tsv(p,rows):
    with (R/p).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
def main():
    identity=filej('certificate_binding/identity.json');assert identity['passed']
    state=filej('state_readback/independent_state_check.json');budget=filej('results/zero_motion.json')
    assert budget['counts']['successful_setstate']==1 and budget['counts']['ctrl_scalars_committed']==8 and budget['physical_time_advanced_s']==0
    current=filej('restored_state/kinematics_readback.json');source=filej('state_readback/geometry_source.json')
    consistency=[]
    for name in ['Link7','Link8']:
        ix=current['body_names'].index(name);foreign=np.array(source['mjcf_world_transforms'][name])
        pos=np.array(current['world_positions_m'][ix]);rot=np.array(current['world_rotations'][ix]).reshape(3,3)
        consistency.append({'frame':name,'position_max_abs_m':float(np.max(abs(foreign[:3,3]-pos))),'rotation_matrix_max_abs':float(np.max(abs(foreign[:3,:3]-rot)))})
    assert all(max(c['position_max_abs_m'],c['rotation_matrix_max_abs'])<1e-12 for c in consistency)
    emit('state_readback/source_mjcf_fk_crosscheck.json',{'compared':consistency,'source_files':['restored_state/kinematics_readback.json','state_readback/geometry_source.json']})
    geom=tab('state_readback/geometry_rows.csv');seven=tab('source_fcl/all_seven_rows.csv')
    assert len(seven)==len(geom)==7
    joined=[]
    for a,g in zip(seven,geom):
        assert a['q8_le_sha256']==g['q8_f64le_sha256'] and a['pose'].lower()==g['state'].lower() and a['within_mechanical_bounds']=='True' and a['eight_axes_bitwise_exact']=='True' and a['collision']=='False'
        assert len(bytes.fromhex(a['q8_le_sha256']))==32
        r={'state':a['state_id'],'q8_f64le_sha256':a['q8_le_sha256'],'path_row0':a['zero_based_reference_index'],'source_or_reference_time_s':a['time_s'],'finger_position_left_m':a['left_m'],'finger_position_right_m':a['right_m'],'world_min_mm':float(a['world_min_m'])*1000,'closest_world_pair':a['world_pair'],'self_min_mm':float(a['self_min_m'])*1000,'closest_self_pair':a['self_pair'],'contact_pair_count':int(a['actual_contact_pairs']),'actual_pair_distances':int(a['explicit_pair_fcl_calls']),'FK_work_distance_mm':float(g['work_distance_m'])*1000,'projected_in_frame_fraction':float(g['frustum_fraction']),'direct_FCL':'PASS'}
        for key in ['Link7_carton','Link8_carton','Link7_table','Link8_table','Link7_mount','Link8_mount']:r[key+'_mm']=float(a[key])*1000
        joined.append(r)
    tsv('results/七状态碰撞与观察几何.csv',joined)
    cov=filej('collision_pairs/coverage_summary.json');cert=filej('certificate_binding/coverage.json')
    assert cov['explicit_extra_FCL_shape_pair_distance_calls']==315 and cov['candidate_robot_pairs_per_state']==75 and cov['ACM_excluded_per_state']==30 and cov['actual_contacts']==0
    assert all(int(r['actual_pair_distances'])==45 for r in joined)
    assert cert['archived_fixed_finger_path_binding']=='PASS' and cert['positive_unresolved_cells']==0 and cert['method_B_full_observed_finger_rows']==0
    assert abs(cert['fixed_finger_box_mm']['world']-2.7061693122033237)<1e-12 and abs(cert['conditioned_box_mm']['world']-2.705715559360611)<1e-12
    assert cert['raw_trace_exceedances'][-1]['outside_source_box']==13929
    sens=tab('finger_comparison/sensitivity_mesh_geometry.csv'); cc=tab('finger_comparison/sensitivity_04a_native_crosscheck.csv')
    assert len(sens)==540 and len(cc)==42
    checks=[]
    def add(k,status,source,observation):
        assert (R/source).is_file(),source
        checks.append(dict(item=k,status=status,observation=observation,current_evidence=source,sha256=H(source)))
    add('MODEL_IDENTITY','PASS','certificate_binding/identity.json','201 项来源 SHA；149 个唯一路径')
    add('SOURCE_STATE_IDENTITY','PASS','state_readback/independent_state_check.json','源步128，146项，以小端 IEEE-754 编码')
    add('WRITABLE_BUFFER','PASS','restored_state/buffer_precheck.json','独占可写 C 连续 float64，大小及位模式与源一致')
    add('ISOLATION','PASS','restored_state/p1_isolation_before_restore.json','十项隔离条件通过；新实例时间、CTRL均为零')
    add('FULL_146_READBACK','PASS','restored_state/146_readback.csv','单次完整导入，立即读回146/146一致')
    add('CTRL_RESTORE','PASS','state_readback/CTRL.csv','一次写入8个历史参考，后续无CTRL写入')
    add('WARMSTART','PASS','state_readback/independent_state_check.json','静态求解改动13个warmstart槽位，重施14个归档值后146/146一致')
    add('SOURCE_SUPPORT_AND_ACTUATORS','PASS','state_readback/source_support_comparison.json','同一时钟求解4点承托；八路执行器力与源步归档相符')
    add('ZERO_TIME_ADVANCE','PASS','results/zero_motion.json','积分推进0 s')
    add('ZERO_INTEGRATION_AND_EXTERNAL_DISPATCH','PASS','results/zero_motion.json','积分、硬件通信、外部派发和运动均为0')
    add('SOURCE_FCL','PASS','source_fcl/fcl_actual.json','源实测八轴无损导入，原生无禁碰')
    for pose in 'AWB':
        for cond in 'NS':
            add('POSE_'+pose+'_'+cond,'PASS','pose_'+pose+'/fcl_'+cond+'.json','名义指位静态检查' if cond=='N' else '固定源双指坐标的静态反事实检查')
    add('NATIVE_FCL_PAIR_COVER','PASS','collision_pairs/coverage_summary.json','每个状态45/45有效配对有实测距离；0缺几何在75内')
    add('FINGER_JOINT_LIMITS','PASS','state_readback/geometry_joint_limits.csv','56/56机械位置合法，S的实测右指与伺服命令域单列')
    add('STATIC_FK_AND_PROJECTION','PASS','state_readback/geometry_audit.json','7行FK与投影，绑定相同八轴SHA')
    add('CERTIFICATE_BINDING','PASS','certificate_binding/coverage.json','名义双指与原37,617行轨迹绑定；有符号盒正性未决0')
    add('STATIC_FINGER_SENSITIVITY','PASS','finger_comparison/sensitivity_04a_native_crosscheck.csv','10原构型、9种指偏移、540行；42个同状态新FCL对账')
    add('ACTUAL_FINGER_FULL_PATH','PARTIAL','certificate_binding/coverage.json','源小区间有条件下界；方法B动态双指覆盖未取得')
    for k,why in [('DYNAMIC_TRACKING_ERROR','缺少方法B全程实际跟踪误差'),('DYNAMIC_CLEARANCE','缺少方法B动态轨迹、逐步实际净距与裕量'),('STOP_RESPONSE','缺少停止命令、消费、状态反馈与停止时间'),('BRAKING_DISTANCE','缺少相同条件下实测制动距离')]:
        add(k,'NOT_RUN','results/zero_motion.json',why)
    add('DYNAMIC_MOTION_ADMISSION','BLOCKED','certificate_binding/coverage.json','实际双指误差域和动态停止证据缺失')
    tsv('results/验收矩阵.csv',checks);emit('results/acceptance.json',checks)
    decision={'task':'SIM-VT-ROBUST-04A','version':R.name,'zero_motion_result':'ZERO_MOTION_RESTORE_AND_STATIC_POSE_CHECK_PASS','required_first_six_static_items_passed':True,'ready_to_submit_dynamic_validation_design':True,'dynamic_motion_admission':'BLOCKED','formal_M0_M6':'HOLD','physical_trials':0,'authorization_to_run_next_motion':False}
    emit('results/decision.json',decision)
    emit('experiment_manifest.json',dict(decision=decision,domain='simulation-derived / zero-motion / static geometric validation',source_state_sha256=state['source_f64le_sha256'],scene_sha256=cov['scene_sha256'],model_sha256=identity['model_sha256'],trajectory_sha256=identity['trajectory_sha256'],source_fcl_cases=1,pose_fcl_cases=6,explicit_pair_distance_calls=315,restoration=budget['counts'],records=['source_snapshot/prior_binding_sources.json','certificate_binding/identity_files.csv','state_readback/13_groups.csv','source_fcl/frozen_inputs.json','collision_pairs/coverage_summary.json','finger_comparison/sensitivity_summary.json','results/acceptance.json','figures/figure_manifest.json']))
if __name__=='__main__':main()
