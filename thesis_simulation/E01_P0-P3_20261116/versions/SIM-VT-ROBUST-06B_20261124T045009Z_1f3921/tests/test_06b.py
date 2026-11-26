"""Exercise new failure modes using actual sealed state bytes, the frozen owner, and algebraic fixtures."""
import copy
import hashlib
import math
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'audit'));from sources import j,verified,V,VERS,save,write_rows
sys.path.insert(0,str(ROOT/'admission'));from proof_checks import *
sys.path.insert(0,str(verified('prep','source/stop_owner.py').parent))
from stop_owner import EightAxisOwner,Policy,Clock
from stop_owner_adapter import ReferenceSchedule

def run():
    geom=j(ROOT/'local_geometry_binding/binding.json')
    source=j(ROOT/'initial_state_identity/readback/receipt.json')
    with np.load(verified('a','admission/start_87z9c4y_/start_vectors.npz')) as z: v=z['intended_initial_state'].tolist()
    ref=geom['initial_q8'];h=source['bench_restored_state_hash'];spec=8191
    def identity(x):return restore_identity(x,spec,h,ref)
    def altered(i):
        t=list(v); t[i]=math.nextafter(t[i],math.inf) if hasattr(math,'nextafter') else float(np.nextafter(t[i],np.inf));return t
    results=[]
    def test(name,expected,observed,evidence):
        assert observed==expected,(name,expected,observed)
        results.append(dict(case=name,expected=expected,observed=observed,status='PASS',evidence=evidence))
    a=j(verified('a','tests/legacy_replay/result.json')); b=j(verified('a','tests/current_local_cases/summary.json'))
    protocols=[j(verified('a','tests/'+n+'.json')) for n in ('hold_protocol','step0_capability')]
    assert [a[k] for k in ('owner_tests','pending_tests','measurement_tests')]==[36,5,9] and a['status']=='PASS'
    assert b['passed']==b['count']==19 and all(x['status']=='PASS' for x in protocols)
    test('完整源状态确实相同','MATCH',identity(v),'108项二进制')
    test('初态其他字段变化','full_state_mismatch',identity(altered(0)),'改变time一个可表示单位')
    test('CTRL与几何参考不一致','CTRL_reference_mismatch',identity(altered(26)),'改变第2路CTRL一个ULP')
    interval=(-0.0002,0.0002)
    actual_res=float(ref[6]+ref[7])
    e_failure=sum([-.0240,.0250])
    test('联动残差越出候选包络',False,in_interval(e_failure,interval),'合成变更左滑轨；诊断上下界仅用于软件测试')
    test('初始残差为零',True,in_interval(actual_res,interval),'真实恢复的滑轨坐标')
    test('warmstart单槽变化','full_state_mismatch',identity(altered(17)),'源初态其余107槽保持逐位一致')
    budget=.0011494310365663177
    test('储能边界用尽','no_positive_energy_margin',defect_check(budget,budget,[0.]),'预算相等，严格剩余为零')
    test('逐步正缺陷不能与负缺陷抵消','no_positive_energy_margin',defect_check(budget,0.,[-2*budget,2*budget]),'两份合成带符号功')
    test('缺少逐步上界','step_defect_unbounded',defect_check(budget,0.,[None]),'未界项不许计0')
    test('STOP超时','wall_delay_exceeded',clock_bound(100,111,0,10),'同一单调墙钟的合成整数ns，仿真未推进')
    test('已发布后多份参考在途','inflight_bound_exceeded',clock_bound(100,105,2,10),'合成计数边界')
    box=geom['box'];cell=copy.deepcopy(box)
    test('已证闭域恰好取边界',True,closed_box_contains(cell,box),'仅核对闭域包含')
    cell[7][1]=float(np.nextafter(cell[7][1],np.inf))
    test('触界且舍入外推一个ULP',False,closed_box_contains(cell,box),'右指上界越出证书')
    test('停稳上界缺失','physical_settle_bound_missing',finite_budget(.2,None,.01,.1,1.),'双指项缺失')
    test('墙钟期限缺失','wall_limit_missing',finite_budget(.2,.1,.01,.1,None),'其余仅作合成数据')
    test('区间不收敛',False,closed_box_contains([[-float('inf'),float('inf')]]*8,box),'无界外包')
    test('有界合成缺陷','WITHIN',defect_check(budget,0.,[budget/8,-budget,budget/8]),'仅软件阳性')
    path=verified('a','bench_trajectory/bench_path.npz')
    sc=ReferenceSchedule.from_frozen_path(path,geom['trajectory_sha256'])
    def owner(label,policy=True):
        ids=dict(model_hash=geom['model_sha256'],scene_hash=geom['scene_sha256'],path_hash=geom['trajectory_sha256'],source_state_hash=h,trial_id='software-only-06B-'+label)
        policy=Policy(.01,.0001,.0002,6000000,20000000,40000000,.0005,.00002,'sealed software fixture only') if policy else None
        clock=lambda k:Clock(k,k*2000000,100000+k*2000000)
        auth=dict(scope='software_dry_run',trial_id=ids['trial_id'],path_hash=sc.path_hash)
        obj=EightAxisOwner(ids,sc,clock(0),policy=policy,authorization=auth)
        old=obj.lease();obj.observe(clock(0),ids,q=ref,dq=[0.]*8,reference_echo=ref)
        obj.request_stop('test','all',clock(0),ids)
        obj.accept_stop('test',clock(0),ids,wall_reader=lambda:clock(0).wall_ns)
        return obj,ids,clock,old
    obj,ids,c,old=owner('hold')
    for n in range(1,6):obj.observe(c(n),ids,q=ref,dq=[0.]*8,reference_echo=ref)
    assert obj.events[-1]['state']=='HOLDING'
    result=obj.observe(c(6),ids,q=ref,dq=[.1]+[0.]*7,reference_echo=ref)
    test('保持后复动','post_settle_motion_or_drift',result['reason'],'原stop_owner.observe')
    for i in range(8):
        obj,ids,c,_=owner('missing'+str(i));q=list(ref);q[i]=math.nan
        result=obj.observe(c(1),ids,q=q,dq=[0.]*8,reference_echo=ref)
        test('反馈失效-'+str(i+1),'invalid_feedback_vector',result['reason'],'真实软件所有者逐轴NaN注入')
    obj,ids,c,_=owner('echo');changed=list(ref);changed[5]+=1e-9
    test('已冻结后控制回读改变','reference_echo_changed',obj.observe(c(1),ids,q=ref,dq=[0.]*8,reference_echo=changed)['reason'],'原八路回读比较')
    obj,ids,c,old=owner('fence');test('STOP后回放旧租约','writer_fenced',obj.advance(old,c(1),ids)['reason'],'锁存前租约')
    obj,ids,c,_=owner('no-contract',False)
    test('未绑定物理停稳准则','physical_settling_criteria_unbound',obj.observe(c(1),ids,q=ref,dq=[0.]*8,reference_echo=ref)['reason'],'在原所有者输入零速度仍拒绝')
    return results
if __name__=='__main__':
    rows=run()
    if '--archive' in sys.argv:
        write_rows('tests/06B故障与正对照.csv',rows)
        save('tests/result.json',dict(new_asserted_cases=len(rows),passed=len(rows),new_physical_trials=0,new_integrations=0,
             parent_unique_cases=69,parent_supplementary_protocols=2,parent_count_includes_pending_5_and_measurement_9=True,
             replayed_full_parent_suite=False,native_writes=0))
    print('06B',len(rows),'/',len(rows),'software cases')
