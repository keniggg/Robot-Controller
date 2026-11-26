"""Each injected condition is inspected separately. The positive fixture has no physical meaning."""
import copy
import hashlib
import math
import sys
from pathlib import Path
from certificate_review import branch_keys,phase_review
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"audit"))
from io06c import ROOT, csv_write, dump, get, sha, verified

def tests():
    ids={k:hashlib.sha256(("test-only/"+k).encode()).hexdigest() for k in
         ("model","scene","local_domain","equilibrium","path","controller","initial_state")}
    fixture=dict(identities=dict(ids),equilibrium_residual=[0.0]*8,residual_budget=[.01]*8,
        local_contraction_upper=.75,consecutive_native_edges=2,warmstart_tube=[[0,0]]*8,
        warmstart_domain=[[-1,1]]*8,storage_upper_J=.1,certified_storage_cap_J=.1,
        cumulative_positive_defect_J=.1,available_budget_J=.2,reachable_q=[[0,0]]*8,geometry_q=[[-1,1]]*8,
        terminal_image_inclusion_proved=True,settling_upper_sim_s=.01,hold_end_upper_sim_s=.03,
        eight_axis_physical_policy_bound=True,completed_branches=sorted(branch_keys(247)),monotonic_deadline_s=1.,
        termination_bound_verified=True)
    rows=[]
    def record(name,why,expected,actual):
        assert expected==actual,(name,expected,actual)
        rows.append(dict(case=name,evidence=why,expected=expected,observed=actual,result="PASS"))
    def mutation(name,desired,changes):
        data=copy.deepcopy(fixture);data.update(changes);out=phase_review(data,ids)
        assert out["issued_steps"]==0 and not out["execution_authorized"]
        record(name,"单故障合成输入；数值仅测软件",desired,",".join(out["findings"]))
    review=phase_review(fixture,ids)
    record("完整合成证书只交由独立复审","单元测试正对照","READY_FOR_SEPARATE_REVIEW",review["result"])
    assert not review["execution_authorized"] and review["issued_steps"]==0
    mutation("平衡点身份不一致","equilibrium_identity",{"identities":dict(ids,equilibrium="0"*64)})
    mutation("平衡残差超限","equilibrium_residual",{"equilibrium_residual":[0]*7+[.01001]})
    mutation("离散收缩界达到一且无替代证明","stability_certificate",{"local_contraction_upper":1})
    mutation("缺失2至4ms","second_native_edge",{"consecutive_native_edges":1})
    mutation("warmstart第八槽超界","warmstart_outside_or_unknown",{"warmstart_tube":[[0,0]]*7+[[0,1.00001]]})
    mutation("双指储能超界","finger_storage",{"storage_upper_J":.100001})
    mutation("累计正缺陷耗尽储备","defect_budget",{"cumulative_positive_defect_J":.2})
    mutation("可达集第七轴超出域","reachable_geometry",{"reachable_q":[[0,0]]*6+[[-1.00001,0],[0,0]]})
    mutation("终端集合未证不变","terminal_invariance",{"terminal_image_inclusion_proved":False})
    mutation("有限到达上界缺失","finite_settling_and_hold",{"settling_upper_sim_s":None})
    mutation("八轴实际停稳条件未登记","physical_policy",{"eight_axis_physical_policy_bound":False})
    mutation("参考路径身份变化","path_identity",{"identities":dict(ids,path="0"*64)})
    mutation("控制器配置身份变化","controller_identity",{"identities":dict(ids,controller="0"*64)})
    mutation("已登记分支缺少一个","complete_prefixes",{"completed_branches":fixture["completed_branches"][1:]})
    mutation("重复行替代漏核分支","complete_prefixes",{"completed_branches":fixture["completed_branches"][1:]+fixture["completed_branches"][1:2]})
    mutation("墙钟上界未实证","wall_deadline",{"termination_bound_verified":False})
    mutation("未定义区间不得通过","reachable_geometry",{"reachable_q":[[math.nan,0]]*8})
    mutation("点Jacobian特征值只是数值诊断","stability_certificate",{"local_contraction_upper":None,"diagnostic_spectral_radius":.9})
    # Exercise the unmodified owner for failures that occur after STOP, not just proof metadata.
    sys.path.insert(0,str(verified("PREP","source/stop_owner.py").parent))
    from stop_owner import Clock,EightAxisOwner,Policy
    from stop_owner_adapter import ReferenceSchedule
    frozen=verified("06A","bench_trajectory/bench_path.npz")
    schedule=ReferenceSchedule.from_frozen_path(frozen,sha(frozen))
    def owner(name,policy):
        ident=dict(model_hash=ids["model"],scene_hash=ids["scene"],path_hash=schedule.path_hash,source_state_hash=ids["initial_state"],trial_id="06C-software-"+name)
        auth=dict(scope="software_dry_run",trial_id=ident["trial_id"],path_hash=schedule.path_hash)
        clock=lambda i:Clock(i,2000000*i,100000+2000000*i)
        obj=EightAxisOwner(ident,schedule,clock(0),policy=policy,authorization=auth)
        token=obj.lease(); obj.observe(clock(0),ident,q=schedule.at(0),dq=[0.]*8,reference_echo=schedule.at(0))
        obj.request_stop("stop","all",clock(0),ident);obj.accept_stop("stop",clock(0),ident,wall_reader=lambda:clock(0).wall_ns)
        return obj,ident,clock,token
    policy=Policy(.01,.0001,.0002,6000000,20000000,40000000,.0005,.00002,"synthetic software fixture only")
    obj,ident,c,token=owner("hold",policy)
    for k in range(1,6):
        result=obj.observe(c(k),ident,q=schedule.at(0),dq=[0.]*8,reference_echo=schedule.at(0))
    assert result["state"]=="HOLDING"
    q=list(schedule.at(0));q[4]+=.001
    result=obj.observe(c(6),ident,q=q,dq=[0.]*8,reference_echo=schedule.at(0))
    record("保持期间零速度但位置漂移","封存的 EightAxisOwner.observe","post_settle_motion_or_drift",result["reason"])
    obj,ident,c,token=owner("old",policy)
    record("STOP后旧轨迹重新提交","封存的 EightAxisOwner.advance","writer_fenced",obj.advance(token,c(1),ident)["reason"])
    obj,ident,c,token=owner("missing",None)
    result=obj.observe(c(1),ident,q=schedule.at(0),dq=[0.]*8,reference_echo=schedule.at(0))
    record("八轴全零反馈但缺物理策略","封存的 EightAxisOwner.observe","physical_settling_criteria_unbound",result["reason"])
    live=phase_review({},ids)
    assert live["result"]=="BLOCKED" and live["issued_steps"]==0
    record("空证据默认阻断","检查缺项语义","BLOCKED",live["result"])
    return rows

if __name__=="__main__":
    rows=tests()
    if "--archive" in sys.argv:
        csv_write("supervisor_tests/cases.csv",rows)
        parent=get(verified("06B","tests/result.json"))
        dump("supervisor_tests/receipt.json",dict(new_cases=len(rows),new_passes=len(rows),requested_fault_categories=15,
             old_06B_cases=parent["passed"],old_06A_cases=parent["parent_unique_cases"],old_06A_separate_protocols=2,
             reran_predecessor_suites=False,software_scope_only=True,supervisor_sha256=sha(ROOT/"supervisor_tests/certificate_review.py"),
             original_owner_sha256=sha(verified("PREP","source/stop_owner.py")),physical_steps=0,external_control_dispatch=0))
    print(len(rows),"software assertions passed")
