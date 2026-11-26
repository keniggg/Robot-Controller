"""Compute the status of each scoped qualification from sealed software case results."""
import sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/"audit"))
from assemble import get,save,table,writecsv
def main():
    tests=get("fault_injection/QUALIFICATION_RESULTS.json")
    parent=[r for r in tests["cases"] if r["group"]=="parent"]
    wit=[r for r in tests["cases"] if r["group"]=="witness"]
    trust=[r for r in tests["cases"] if r["group"]=="trust"]
    require=lambda group: bool(group) and all(r["passed"] for r in group)
    trace=table("integration/accepted_timeline.csv")
    assert trace and len(trace)>=10
    stages={v for s in trace for v in s.values() if isinstance(v,str)}
    sdk=table("sdk_coverage/INTEGRATOR_ENTRYPOINT_AUDIT.csv")
    assert sum(r["registered_03"]=="True" for r in sdk)==23
    b=get("trust_domains/current_binding_review.json")
    assert b["formal_review"]["review_status"]=="NOT_FOUND" and b["execution_lock"]["effective_build_budget"]==0
    ps="PASS" if require(parent) else "PARTIAL"
    rows=[("Temporary MjData identification","PARTIAL","无模型替身可按数据对象角色区分。正式编译过程的临时 MjData 尚未观测。","sdk_coverage/static_evidence.json"),
        ("SDK entry accounting","PARTIAL","冻结库的历史停点经静态复核。真实编译入口和返回的动态命中尚缺。","sdk_coverage/INTEGRATOR_ENTRYPOINT_AUDIT.csv"),
        ("Real TryCompile normal return","NOT_TESTED","替身正常返回有回执。本轮真实 TryCompile 调用数为零。","integration/accepted_timeline.csv"),
        ("Post-entry crash handling",ps,"软件替身在进入后崩溃，依据缺返回和一次性预算作保守处置。","integration/tests.json"),
        ("Independent build approval","BLOCKED","06K-ba3d6e-build-01 的独立审批回执 NOT_FOUND。","trust_domains/current_binding_review.json"),
        ("Parent-child handshake (software)",ps,"无模型子进程与父端实测传递 ACK、FINAL_CHECK、GRANT 及计数器事件。","integration/accepted_timeline.csv"),
        ("End-to-end integration coverage","PARTIAL","分步入口、积分核、插件及回调分派需在经独立授权的最终构建映像上另行核验。","sdk_coverage/UNMONITORED_PATH_ANALYSIS.md"),
        ("One-time transaction","PARTIAL","局部提交与独立保留测试服务的联合事务已有故障记录。正式额度为零。","fault_injection/QUALIFICATION_RESULTS.json"),
        ("Local observer (software)",ps,"本机独立进程记录并验证软件事件，失联或身份变化时闭锁。","integration/tests.json"),
        ("Off-guest rollback protection","UNBOUND","双本地存储恢复由保留账本的同机测试服务拒绝；快照外部署、独立恢复和保管缺实测。","anti_rollback/DUAL_STORE_ROLLBACK_RESULTS.csv"),
        ("Production trust","UNBOUND","缺独立审批公钥登记、可信最新吊销状态及机外身份。","trust_domains/KEY_BINDING_AUDIT.csv"),
        ("Final build admission","BLOCKED","正式执行锁拒绝，无可消费预算。","admission/execution_lock.py")]
    rr=[dict(name=n,status=s,reason=why,source=path) for n,s,why,path in rows]
    assert all((R/r['source']).is_file() for r in rr)
    save("admission/MATRIX.json",dict(rows=rr,decision="BUILD_BLOCKED_NO_APPROVAL",real_steps=0,formal_budget=0,
         new_software_witness_pass=require(wit),new_software_parent_pass=require(parent),new_software_domain_pass=require(trust)))
    writecsv("admission/MATRIX.csv",rr)
if __name__=="__main__":main()
