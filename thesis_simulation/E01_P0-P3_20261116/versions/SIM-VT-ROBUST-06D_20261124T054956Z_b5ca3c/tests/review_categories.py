"""Cross-check all 20 requested types against actual software, numerical and subprocess results."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import *
policy='tests/policy_cases.csv';edge='tests/quadratic_edge_receipt.json';coverage='prefix_coverage/coverage.json'
native='nonlinear_invariance/directed_point_certificates.json'
q=get(ROOT/edge);c=get(ROOT/coverage);s=get(ROOT/native)['results']['B_policy_scaled']
w='wallclock_monitor/receipt.json';wcases={x['case']:x for x in get(ROOT/w)['observed_cases']}
ex='wallclock_monitor/exit_paths.json'
exe=get(ROOT/ex)['cases']
cats={r['requested_category'] for r in rows(ROOT/policy) if r['result']=='PASS'}
data=[]
def check(n,label,ok,src):
    assert ok,label
    data.append(dict(id=n,requested_test=label,observed='PASS',source=src,sha256=sha(ROOT/src)))
check(1,'新椭球逐轴相邻binary64内外边界',sum(x['form']=='set' and x['adjacent_binary64'] for x in q['adjacent_pairs'])==24,edge)
for n,key,label in [(2,'finger_common','双指共模'),(3,'finger_differential','双指差模'),(4,'warmstart','warmstart一ULP篡改')]:
    check(n,label,key in cats,policy)
check(5,'Schur余项充分门限的24轴边界跨越；未测全域拒绝',sum(x['form']=='remainder' and x['adjacent_binary64'] for x in q['adjacent_pairs'])==24 and s['whole_native_cost_upper'] is None,edge)
check(6,'候选集合转移失败保持拒绝','terminal_transition' in cats,policy)
check(7,'247前缀有限诊断与完整阻断',c['diagnostic_pass_prefixes']==247 and c['full_stop_hold_prefixes']==0,coverage)
check(8,'493分支的HOLD覆盖与完整阻断',c['original_entire_hold_in_candidate_branches']==493 and c['full_stop_hold_branches']==0,coverage)
for n,key,label in [(9,'arm_speed','六轴超速'),(10,'finger_speed','双指超速'),(11,'dwell_interruption','驻留中断'),(12,'hold_drift','保持漂移'),(13,'timestamp','反馈时间戳')]:
    check(n,label,key in cats,policy)
check(14,'真实软件进程忽略TERM时超时终止',wcases['hang']['returncode']==-9 and wcases['hang']['confirmed_exit'],w)
for n,key,label in [(15,'stale_ticket','旧参考复活'),(16,'duplicate_stop','重复STOP'),(17,'model_hash','模型哈希变化'),(18,'terminal_hash','终端哈希变化')]:
    check(n,label,key in cats,policy)
file='tests/bound_feedback_receipt.json'
check(19,'425条原FCL查询计数缺一拒绝',any('missing one of 425' in t['case'] and t['result']=='PASS' for t in get(ROOT/file)['cases']),file)
check(20,'无回执的正常及异常退出、监护进程死亡',len(exe)==3 and all(t['verdict']=='FAULT' for t in exe),ex)
table('tests/20项回归覆盖.csv',data)
print(len(data),'requested categories supported')
