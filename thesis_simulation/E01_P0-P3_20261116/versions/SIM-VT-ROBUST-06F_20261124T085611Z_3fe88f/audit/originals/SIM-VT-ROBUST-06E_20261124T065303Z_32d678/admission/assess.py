"""Construct the 06E A–O admission decision from the frozen receipts, without physics."""
from pathlib import Path
import sys,os
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def ref(p):
    return dict(path=os.path.relpath(p,ROOT),sha256=digest(p))
def main():
    native=read(ROOT/'nonlinear_invariance/native_inclusion.json');coverage=read(ROOT/'prefix_final_audit/final_coverage.json')
    static=read(ROOT/'bench_single_axis/preflight_receipt.json');rt=read(ROOT/'tests/policy_final_readback.json')
    watch=read(ROOT/'wallclock_watchdog/receipt.json');policy=read(ROOT/'wallclock_watchdog/policy.json')
    local=read(source(C,'geometry_binding/binding.json'));assert coverage['prefixes']['finite_hold']==247 and coverage['prefixes']['complete']==0 and rt['result']=='PASS'
    assert not native['full_native_invariance_proved'] and native['terminal_set_hash']==static['identities']['terminal_set_hash']
    assert static['ten_readbacks_match'] and static['permitted_native_steps']==0
    evidence=[];combined=[]
    def mk(num,category,scope,status,detail,files):
        rr=[ref(ROOT/f) for f in files]
        assert status=='PASS' and rr
        combined.append(dict(id=num,category=category,result=status,scope=scope,observed=detail,source_hashes=json.dumps(rr,ensure_ascii=False)))
    terminal=rows(ROOT/'terminal_candidates/fault_tests_1_7.csv')
    assert [int(r['id']) for r in terminal]==list(range(1,8))
    c_lab=['原八个共模区间边界','双指共模正负','双指差模正负','warmstart 边界','集合外部状态','分层集合切换','多区域交叠']
    for r,lab in zip(terminal,c_lab):
        mk(int(r['id']),lab,r['scope'],r['observed'],r['actual'],['terminal_candidates/fault_tests_1_7.csv','terminal_candidates/boundary_regression.py'])
    w={r['case']:r for r in watch['cases']}
    assert len(w)==14 and watch['attempts']==14 and all(r.get('passed',False) or (r.get('child_reaped') and r.get('spent_marker')) for r in w.values())
    rel=['wallclock_watchdog/receipt.json','wallclock_watchdog/fail_closed.py','tests/watchdog_cases.py']
    for i,label,name in [(8,'重复STOP','duplicate_stop'),(9,'发布延迟','late_publication'),(10,'接收延迟','late_receive'),(11,'心跳超时','heartbeat_missing'),
        (12,'子进程异常退出','child_exit'),(13,'父进程断开','parent_disconnect'),(14,'旧参考排队','old_queue'),(15,'旧指令重新提交','resubmit')]:
        rows_w=[w[name]]+([w['abrupt_supervisor_death']] if i==13 else [])
        mk(i,label,'同主机独立软件进程；原八路软件所有者，执行端未打开','PASS',json.dumps(rows_w,ensure_ascii=False),rel)
    pr=rows(ROOT/'tests/policy_faults.csv')
    pnames=['HOLD期间漂移','双指反馈缺失','六轴反馈缺失','时间戳回退','FCL结果缺失','终端集合哈希变化','控制器哈希变化','参考轨迹哈希变化','ALL_SETTLED过早','HOLD前恢复请求']
    for i,lab in enumerate(pnames,start=16):
        items=[r for r in pr if int(r['category'])==i]
        assert items and all(r['result']=='PASS' for r in items)
        extra=['tests/policy_final_readback.json'] if i in (21,22,23) else []
        mk(i,lab,'原所有者软件、封存定义域或离线签核读回','PASS',' / '.join(r['case']+' → '+r['observed'] for r in items),['tests/policy_faults.csv','tests/policy_faults.py']+extra)
    assert [r['id'] for r in combined]==list(range(1,26));csvtable('tests/combined_faults.csv',combined)
    old=rows(source(D,'tests/20项回归覆盖.csv'))
    assert len(old)==20 and all('PASS' in r.values() for r in old)
    c06d=rows(source(D,'admission/准入矩阵.csv'));legacy={r['id']:r for r in c06d}
    for i,target,detail in [('J','G','旧247前缀映射到本轮G。06D原有限247、完整0；06E新候选有限247、完整0。'),('K','H','旧493分支映射到本轮H。新候选重新核验有限493、完整0。'),
        ('N','L/O','旧墙钟与退出映射到本轮L/O。此版对有期限软件试验和异常闭锁验收；普通Linux最坏期限依然未知。')]:
        r=legacy[i];evidence.append(dict(original_id=i,original_status=r['status'],original_obligation=r['obligation'],source=ref(D/'admission/准入矩阵.csv'),current_ids=target,scope=detail))
    csvtable('admission/historical_J_K_N.csv',evidence)
    m=[]
    def add(i,name,status,score,scope,files):
        ids=[]
        for p in files:
            q=p if isinstance(p,Path) else ROOT/p
            ids.append(ref(q))
        m.append(dict(id=i,obligation=name,status=status,count_or_bound=score,scope_and_limitation=scope,source_hashes=json.dumps(ids,ensure_ascii=False)))
    pfx='prefix_final_audit/'
    add('A','完整初态','PASS','108/108 槽；原始向量及文件身份绑定','新台架初态读取；本轮实际物理恢复或积分为0。',['bench_single_axis/new_initial_108.npy','bench_single_axis/preflight_receipt.json',source(C,'equilibrium/bound_candidate.json')])
    add('B','静态平衡','PASS','1个局部补偿平衡与8路固定来源','沿用原实数静力根及原生舍入残余，保持证据作用域。',[source(C,'equilibrium/root_certificate.json'),source(C,'equilibrium/bound_candidate.json')])
    add('C','局部几何连续证书','PASS',f"{local['interval_pairs']} 对；未决 {local['unresolved']}；下界 {local['continuous_lower_m']*1000:.6f} mm",'核对原几何与全部受检状态在域内，上界只对独立单轴台架适用。',[source(C,'geometry_binding/geometry_proof.json'),'bench_single_axis/trajectory_design.json'])
    add('D','原生离散更新','PARTIAL','原2 ms有限源图；24维任意状态完整包络待证','2–4 ms原生起始边、绑定图上有限后继可复核；同一候选的编译器舍入、Newton分支与联合余项没有全域上界。',[source(C,'interval_transition/new_edges.json'),'nonlinear_invariance/native_inclusion.json'])
    add('E','终端全域非线性不变性','BLOCKED','1个非空全维叶未决；7个空叶；严格原生全维成功0','A_R/32理想实数包含通过；9个候选内原生微块每块256个binary64输入，16轴固定，未覆盖整体。',['nonlinear_invariance/native_inclusion.json','terminal_candidates/terminal_selection.json'])
    add('F','停止可达集','PARTIAL','所有有限时序入集且附加保持；无限期封闭未证','未给出该原生二进制实现的任意时长停止可达集。',[pfx+'final_coverage.json','nonlinear_invariance/native_inclusion.json'])
    for i,lab,branch,relp in [('G','完整前缀','prefixes','247_prefixes.csv'),('H','参考在途时序','branches','493_branches.csv'),('I','原生边界在途组合','subcases','986_subcases.csv')]:
        a=coverage[branch]
        add(i,lab,'PARTIAL',f"有限 {a['finite_hold']}/{a['cases']}；完整 {a['complete']}/{a['cases']}",'完整资格同时要求终端全域不变；相同源图，分支数不计作独立物理试次。',[pfx+relp,pfx+'final_coverage.json'])
    add('J','八路停稳','PASS','986/986；有限驻留0.200 s，原HOLD至0.402 s','原所有者和逐边八轴数学反馈，含双指共/差模与现实态速度条件，无新物理实测。',[pfx+'986_subcases.csv',pfx+'owner_receipt.json'])
    add('K','HOLD保持','PASS','986/986附加0.200 s；最迟冻结后0.734 s','原0.202–0.402 s整窗入集只有120/986；扩展已封存窗口核对，无机械运动。',[pfx+'final_coverage.json',pfx+'A_R32_finite.json'])
    add('L','墙钟看门狗和超时','PASS','14个软件工况；32条旧STOP时序','以一个主机单调时钟、350 ms软件响应期限和故障闭锁为验收域，普通Linux最坏时延仍未知。',['wallclock_watchdog/receipt.json','wallclock_watchdog/policy.json','wallclock_watchdog/latency_summary.json'])
    add('M','八路唯一写入者','PASS','986/986原软件所有者事件；原生执行端关闭','验证唯一参考所有者、冻结及票据撤销，所审入口不构造原生写端。与看门狗联用的物理试次为0。',[pfx+'owner_receipt.json','bench_single_axis/native_gate_receipt.json','wallclock_watchdog/receipt.json'])
    add('N','模型、场景、路径身份','PASS','10/10文件身份一致；10次换项及10次缺项均拒绝','终端形状定义、选定回执、位图和P2签核单独绑定。',['bench_single_axis/preflight_receipt.json','tests/policy_final_readback.json'])
    add('O','独立进程和异常退出','PASS','子退出、父断开、监护进程终止、写盘失败均闭锁','独立纯软件进程。相同授权无法重启，未测出操作系统或真实制动最坏时间。',['wallclock_watchdog/receipt.json','tests/watchdog_cases.py'])
    assert len(m)==15 and {r['id'] for r in m}==set('ABCDEFGHIJKLMNO')
    csvtable('admission/matrix.csv',m)
    def rels(*paths):return [ref(ROOT/r) for r in paths]
    decision=dict(status='BLOCKED',first_integration_application='NOT_ISSUED',allow_application=False,allow_execution=False,
       first_integration_budget_steps=0,next_nonzero_J1_amplitude=None,permitted_native_steps=0,physical_trials=0,motion_dispatches=0,
       pending={r['id']:r['obligation'] for r in m if r['status']!='PASS'},
       counts={s:sum(r['status']==s for r in m) for s in ('PASS','PARTIAL','BLOCKED')},
       source_binding=rels('admission/matrix.csv','admission/historical_J_K_N.csv','tests/combined_faults.csv','nonlinear_invariance/native_inclusion.json',
         'prefix_final_audit/final_coverage.json','bench_single_axis/preflight_receipt.json','wallclock_watchdog/receipt.json'),
       software_fault_categories=dict(passed=25,total=25,historical_06D_reused=20,source=ref(D/'tests/20项回归覆盖.csv')),
       operating_system_worst_latency_s=None,formal_M0_M6='HOLD',
       minimal_proof='Bound a full native 2ms update on the one remaining joint 24-dimensional cell, including finite Newton, float rounding and warmstart; recompute prefix binding from that proof; independently request any future run.')
    stamp('admission/decision.json',decision)
    print(decision['status'],decision['counts'],decision['pending'],len(combined))
if __name__=='__main__':main()
