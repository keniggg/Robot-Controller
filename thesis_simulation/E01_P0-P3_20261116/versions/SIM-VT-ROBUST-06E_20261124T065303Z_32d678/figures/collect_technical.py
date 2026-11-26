"""Derive self-contained plot values and bind exact source and plotting-script digests."""
import argparse,csv,json,hashlib,math
from collections import Counter,defaultdict
from pathlib import Path
F=Path(__file__).resolve().parent;R=F.parent;N=F/'numerical_sources';N.mkdir(exist_ok=True)
def sha(p):
    hx=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(2**20),b''):hx.update(b)
    return hx.hexdigest()
def tab(name):
    with (R/name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def js(name):return json.loads((R/name).read_text())
def truth(s):return str(s).strip().lower()=='true'
def pack(idx,title,caption,data,src):
    obj=dict(number=idx,title=title,caption=caption,data=data,inputs=[{'path':str(p),'sha256':sha(R/p)} for p in src])
    dest=N/f'F{idx:02d}.json';dest.write_text(json.dumps(obj,ensure_ascii=False,indent=1,allow_nan=False)+'\n')
def subset(rows,keys):
    return [{k:x[k] for k in keys.split()} for x in rows]
def make(idx):
    if idx in (4,5,6):
        nm={4:'247_prefixes',5:'493_branches',6:'986_subcases'}[idx];p='prefix_final_audit/'+nm+'.csv';r=tab(p);u='prefix_final_audit/final_coverage.json';result=js(u)
        if idx==4:
            pack(idx,'247 个停止前缀进入终端候选的时间',
                 f'同一前缀取最晚分支。有限保持覆盖 {sum(truth(x["finite_hold"]) for x in r)}/247，完整通过 {sum(truth(x["complete"]) for x in r)}/247。\n时间来自离散映射数学边界，实际物理积分 0 步。',
                 {'rows':subset(r,'prefix entry_s at_freeze_in finite_hold terminal_hold_end_s complete')},[p,u])
        if idx==5:
            pack(idx,'493 条时序分支的八路停稳诊断',
                 '横轴按冻结参考前缀及是否存在待处理参考排序。虚线与实线重合时，表示臂与指的持续诊断在同一个边界完成。\n全部曲线取自有限数学图，纵轴为诊断时间。',{'rows':subset(r,'branch arm_dwell_s finger_dwell_s all_settled_s')},[p,u])
        if idx==6:
            keys=['at_freeze_in','original_hold_all_in','finite_hold','complete'];v=[[sum(truth(x[k]) for x in r if int(x['freeze_offset'])==i) for k in keys] for i in range(2)]
            pack(idx,'986 个在途子情况的有限覆盖与完整性',
                 '每条时序分支分别考虑冻结前在途积分偏移 0 和 1，两类各 493 个。有限状态集合的成员关系逐案核对。\n完整性列还要求终端集合全域不变。',{'counts':v,'keys':keys},[p,u])
    elif idx in (8,9):
        p='bench_single_axis/'+('single_axis_trajectory' if idx==8 else 'stop_envelope_by_reference')+'.csv';j='bench_single_axis/trajectory_design.json';r=tab(p)
        if idx==8:
            pack(idx,'Joint1 单轴参考与离散映射的预测状态','247 个有顺序的参考行。其余五轴及两指的参考保持冻结值。\n图中的状态通过离线求值获得，本轮实际控制派发 0 次。',{'rows':subset(r,'t_s j1_reference_relative_rad j1_feedback_relative_rad')},[p,j])
        else:
            pack(idx,'各停止源行的 Joint1 有限停止范围','每个源行检查冻结后 447 个数学边界。左图为有限图上的位置范围，右图为冻结后相对当时状态的附加位移。\n未测量物理制动距离，运行许可为 0 步。',{'rows':subset(r,'source_sim_s j1_cmd_delta_rad j1_min_relative_rad j1_max_relative_rad j1_max_abs_extra_after_freeze_rad')},[p,j])
    elif idx==10:
        p='phase2_data_preparation/coverage.json';a='phase2_data_preparation/missing_and_join_audit.json';r=js(p)['runs'];j=js(a)
        pack(idx,'第二阶段封存观测的字段完整性','采用 V1 逐曝光口径，Q2 有记录包含显式 UNKNOWN。早期 CONTACT-COOBS 没有 Q2、M3 字段。\n4,462 次曝光来自一个 carton 实例。四次运行的数据已在开发阶段查看，独立盲测组为零。',{'rows':r,'partitions':j['partitions'],'causal':j['actual_causal_checks']},[p,a])
    else:
        from collect_terminal import collect
        collect(idx)
def manifest():
    result=[]
    for p in sorted(N.glob('F*.json')):
        g=json.loads(p.read_text());ix=g['number'];stem=p.stem
        files=[p,F/'thesis_png'/(stem+'.png'),F/'thesis_pdf'/(stem+'.pdf'),F/'plot_technical.py',F/'collect_technical.py']
        if ix in (1,2,3,7):files.append(F/'collect_terminal.py')
        if any(not f.exists() for f in files):continue
        result.append({'figure':stem,'title':g['title'],'files':{str(f.relative_to(R)):sha(f) for f in files},'source_bindings':g['inputs'],'render_command':f'python3 -B figures/plot_technical.py {stem}'})
    (F/'figure_manifest.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('ids',nargs='*',type=int);a.add_argument('--manifest',action='store_true');q=a.parse_args()
    if q.manifest:manifest()
    else:
        for i in q.ids or range(1,11):make(i)
