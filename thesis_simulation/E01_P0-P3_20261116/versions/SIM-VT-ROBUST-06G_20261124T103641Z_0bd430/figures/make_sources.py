"""Regenerate graph inputs from specific files and label actual, archived and synthetic evidence."""
from pathlib import Path
import hashlib
import json
import struct
ROOT=Path(__file__).resolve().parents[1]
def obj(rel):return json.loads((ROOT/rel).read_bytes())
def digest(p):return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def emit(n,name,title,caption,paths,**values):
    data=dict(number=n,title=title,caption=caption,input_sha256={str(p):digest(p) for p in paths},**values)
    (ROOT/'figures/numerical_sources'/('%02d_'%n+name+'.json')).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')

def main():
    trial=Path('tests/runtime_normal/ledger/by_trial/NORMAL')
    events_file=trial/'events.jsonl';events=[json.loads(x) for x in (ROOT/events_file).read_text().splitlines()]
    pre=Path('pre_step_transaction/PRE_STEP_ATOMIC_TRANSACTION.json')
    ref=Path('source_inputs/freeze.json');freeze=obj(ref)
    stages=[['SOURCE_LOADED','恢复唯一主状态'],['STATE_108_VERIFIED','逐位复核 108 槽'],['CTRL_READ','读回八路控制参考'],
            ['ROW0_VERIFIED','核对冻结第 0 行'],['FINGERS_VERIFIED','核对双指'],['QUEUE_EMPTY','核查队列'],['SINGLE_OWNER','确认唯一写入者'],
            ['FP_PRE_VERIFIED','核对浮点运行环境'],['TIME_ZERO','核对初始时钟'],['PRE_SAVED','持久化步前状态'],['PRE_FCL','核对 85 对净距'],
            ['PRE_REREAD_EQUAL','主状态逐位回读'],['PRE_LOCKED','锁定步前状态摘要'],['CONSUMED','持久化替身销票记录'],['BUDGET_RESERVED','占用唯一调用预算'],
            ['STEP_ENTER','进入软件替身'],['STOP_LATCHED','返回后冻结参考'],['POST_SAVED','读取完整步后状态'],['POST_FCL','核对步后净距字段'],
            ['AUDIT_PASS','检查终端集合'],['EXIT','封存并退出']]
    indices=[next(i for i,e in enumerate(events) if e['event']==k) for k,v in stages]
    assert indices==sorted(indices)
    emit(1,'transaction','从源状态到单步退出','同一软件替身事务。墙钟含日志落盘时间；相邻事件间隔只描述这次软件重放。',[events_file,pre],events=events,stages=stages)
    names=['起点','状态锁定','凭据消费','预算占用','替身返回','持有锁存','退出']
    emit(2,'budget','一次性预算何时用尽','替身最多调用一次。独立原生预算在全部阶段为零。',[events_file,trial/'CONSUMED.json',trial/'final.json','admission/STEP_BUDGET_RECEIPT.json'],
         labels=names,substitute_available=[1,1,1,0,0,0,0],native_budget=[0]*7,annotations=[[3,'调用前已耗尽'],[6,'无自动补步']])
    path='stop_hold/synthetic_result.json';s=obj(path);ns=lambda k:s[k]/1e9
    dwell=max(ns('dwell_arm_elapsed_ns'),ns('dwell_finger_elapsed_ns'));hs=ns('hold_start_elapsed_ns');he=ns('hold_end_elapsed_ns')
    emit(3,'stop_hold','冻结后八路停稳与有限保持的诊断时序','从替身冻结事件起计。模型时钟由合成反馈生成，墙钟制动时延及实测制动距离均为空。',[path,'stop_hold/synthetic_timeline.csv','stop_hold/frozen/policy.json'],
         windows=[[0,dwell],[dwell,hs],[hs,he]],labels=['连续停稳诊断','新鲜样本进入保持','有限保持'],axis_unit='seconds since freeze',synthetic_drift=s['maximum_hold_drift_by_axis'])
    prebin=trial/'pre.bin';postbin=trial/'post.bin'
    emit(4,'state','108 槽证据中的实际坐标与求解器状态','步前取冻结初态。步后取软件替身生成的 2 ms 向量，仅用于验证验收程序。',[prebin,postbin,ref],
         pre=struct.unpack('<108d',(ROOT/prebin).read_bytes()),post=struct.unpack('<108d',(ROOT/postbin).read_bytes()),reference=freeze['reference'])
    q=trial/'post_fcl.json';ids={(r['i'],r['j']):r for r in obj(q)['pairs']}
    emit(5,'distances','85 对碰撞几何的净距与来源','替身沿用了封存距离，两组数据重合。43.488100 mm 对应连续局部域；实际首步后的最小净距待测。',[q,trial/'pre_fcl.json',ref,'source_inputs/static_fcl_comparison.csv'],
         pairs=[dict(a=r['a'],b=r['b'],i=r['i'],j=r['j'],frozen_m=r['distance_m'],post_m=ids[r['i'],r['j']]['distance_m']) for r in freeze['pairs']],lower_m=freeze['local_clearance_lower_m'])
    p=freeze['P']
    emit(6,'terminal','冻结行 0 的终端集与后继范数上界','图左为 24 维二次型的二维截面。虚线显示证书范数上界；实际首步后继仍待独立观测。',[ref,'source_inputs/full_inclusion.json','source_inputs/strip5_full_domain.json'],
         P_section=[[p[0][0],p[0][1]],[p[1][0],p[1][1]]],state_axes=[0,1],dims=24,radius=freeze['radius'],bound=freeze['p_norm_upper'])
    src='tests/test_summary.json'
    emit(7,'faults','历史断言与本轮验证的覆盖','横轴按各自测试套件计数。通过只表明对应断言成立，同一软件事务可支撑多个断言。',[src],
         groups=obj(src)['groups'])
if __name__=='__main__':main()
