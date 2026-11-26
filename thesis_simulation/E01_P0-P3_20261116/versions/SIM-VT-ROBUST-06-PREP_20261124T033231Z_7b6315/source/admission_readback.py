"""Read-only admission decision. No launch option. Missing evidence always blocks."""
import csv,hashlib,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def readj(rel):
    return json.loads((ROOT/rel).read_bytes())
def digest(path): return hashlib.sha256(path.read_bytes()).hexdigest()
def gather():
    good=[]
    for p in (ROOT/'isolation').glob('probe_*/pipeline.json'):
        x=json.loads(p.read_bytes())
        if x.get('checked_pairs')==85 and x['result']=='PASS' and json.loads((p.parent/'exit.json').read_bytes())['returncode']==0:good.append(p)
    if not good:raise ValueError('missing verified static pipeline and whole pair roster')
    p=max(good,key=lambda v:v.stat().st_mtime_ns)
    pipe=json.loads(p.read_bytes()); probe=json.loads((p.parent/'probe.json').read_bytes());rel=p.parent.relative_to(ROOT).as_posix()
    geo=readj('geometry/range_receipt.json'); local=readj('geometry/local_geometry_domain.json')
    own=readj('owner_audit/test_summary.json'); met=readj('measurement/software_tests.json')
    geometry_tests=readj('measurement/fcl_binding_tests.json')
    limits=readj('configs/planning_limit_provenance.json')
    archive=readj('measurement/archive_fk.json')
    native=readj('owner_audit/original_sources.json')
    fk=readj('geometry/compiled_identity.json')
    assert all(fk['checks'].values()) and probe['runtime']=='3.2.3' and probe['model_sha256']==geo['model_sha256']==digest(ROOT/'models/stop_bench/model.xml') and pipe['identities']['scene_hash']==digest(ROOT/'models/stop_bench/scene_contract.json')
    assert not pipe['all_settled_claimed'] and pipe['braking_distance'] is None
    timed=json.loads((p.parent/'measured/metrics.json').read_bytes())['stops'][0]['intervals']
    assert timed['accept_to_freeze']['wall_ns']>0 and timed['accept_to_freeze']['sim_ns']==0
    checklist=[]
    def row(k,status,evidence,requires):
        checklist.append(dict(item=k,status=status,evidence=evidence,requirement_for_next_stage=requires))
    row('隔离进程与无硬件/ROS执行','PASS',rel+'/probe.json','私有网络、设备视图、无控制回调；下次运行仍需核实同一隔离。')
    row('独立 MjData 与冻结模型','PASS' if pipe['independent_native_states']==2 and pipe['source_state_integration_sha256']==pipe['final_state_integration_sha256'] else 'BLOCKED',rel+'/pipeline.json','冻结原模型、台架派生 XML、场景和编译资产。')
    row('八路参考唯一所有权与旧指令失效','PASS' if pipe['stale_writer_denied'] and own['passed']==own['scenarios'] else 'BLOCKED','owner_audit/source_dryrun.jsonl','本项度量软件所有者。未来接写出端须核实只有该所有者能提交八路向量。')
    row('停止锁存、HOLD 与故障行为','PASS' if own['scenarios']>=18 and own['passed']==own['scenarios'] else 'BLOCKED','tests/owner_cases.csv','当前 PASS 仅限软件注入及其规定的动作；保留原守卫。')
    row('所有机械行程与外围边界','PASS' if geo['min_outer_wall_gap_lower_m']>0 else 'BLOCKED','geometry/reachable_boundary.csv','在登记的机械范围内保持原六面边界。')
    row('整个允许行程的内部碰撞','BLOCKED','geometry/static_fcl_pairs.csv','命令域内已经出现禁止自碰；若下轮另定局部台架条件，须先可核验地约束实际状态及停止余行程。')
    row('局部几何与停止可达包络','PARTIAL' if local['local_all_pairs_lower_m']>0 else 'BLOCKED','geometry/local_geometry_domain.json','须独立证明运行中和触发停止后都留在经验证的局部包络，包括速度、队列、守卫延迟和过冲。')
    row('八路允许速度及加速度来源','PARTIAL','configs/planning_limit_provenance.json','六轴仅有前序路径规划限值。冻结台架实际速度/加速度及双指依据、停稳/保持条件和数值误差预算。')
    row('停止位移记录与全对净距','PASS' if met['count']>=9 and geometry_tests['status']=='PASS' and pipe['checked_pairs']==85 else 'BLOCKED','measurement/archive_fk.json；'+rel+'/pairs.json','零步验证记录算法。未来同状态采齐每步八轴、几何对及反馈。')
    row('同源时钟与事件关联','PASS' if timed['request_to_accept']['status']=='OBSERVED' else 'BLOCKED',rel+'/measured/metrics.json','仿真步与同进程单调墙钟分别计算；事件丢失或异域时记为未知。')
    row('记录完整性及不可评估处理','PASS' if pipe['sample_count']==1 and timed['freeze_to_all_settled']['status']=='UNKNOWN' else 'BLOCKED',rel+'/measured/feedback.jsonl','字段接口已验。当前实测停稳、制动和保持距离均无本台架动态样本。')
    row('实际八路驱动及实时停止能力','BLOCKED','owner_audit/original_sources.json；'+rel+'/pipeline.json','将新路径、独占写出端、反馈看门狗和时延预算在未来单独审核。目前出口无派发能力。')
    blocked=[r['item'] for r in checklist if r['status']!='PASS']
    assert blocked and geo['states']['counterexample']['hits']>0 and archive['physics_steps']==0
    return dict(task='SIM-VT-ROBUST-06-PREP',preparation='SOFTWARE_PREP_COMPLETE_GEOMETRY_BLOCKED',first_integration='BLOCKED',
        issue_motion_permission=False,method_B_dynamic='BLOCKED',formal_M0_M6='HOLD',static_pipeline=rel,checklist=checklist,
        open_items=blocked,full_travel_counterexample=geo['states']['counterexample']['colliding_pairs'],
        zeros={'mujoco_integrations':0,'formal_physical_trials':0,'actuator_dispatch':0,'control_target_writes':0,'hardware_connections':0,'new_RGBD_exposures':0,'new_YOLO_forwards':0,'new_training_runs':0})
if __name__=='__main__':
    import sys
    try:
        result=gather()
    except (OSError,KeyError,ValueError,TypeError,AssertionError) as err:
        print(json.dumps(dict(first_integration='BLOCKED',issue_motion_permission=False,reason=repr(err))))
        sys.exit(2)
    if '--archive' in sys.argv:
        with (ROOT/'results/decision.json').open('x') as f:json.dump(result,f,indent=2,ensure_ascii=False)
        with (ROOT/'results/首次积分准入清单.csv').open('x',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=result['checklist'][0]);w.writeheader();w.writerows(result['checklist'])
    print(json.dumps({k:result[k] for k in ['preparation','first_integration','open_items']},ensure_ascii=False))
