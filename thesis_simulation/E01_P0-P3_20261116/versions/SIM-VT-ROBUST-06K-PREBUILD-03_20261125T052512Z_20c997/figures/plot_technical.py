#!/usr/bin/env python3
"""Rebuild seven PREBUILD-03 figures from sealed local records, without any model APIs."""
import argparse, csv, hashlib, io, json, os
from pathlib import Path
import sys,textwrap
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib import font_manager as fm
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

OUT=Path(__file__).resolve().parent; ROOT=OUT.parent; CASE=ROOT/'tests/acceptance/0'
sys.path.insert(0,str(ROOT/'observer'));from protocol import verify_event
BLUE='#206a91'; GREEN='#12745a'; RED='#a94635'; SLATE='#385065'; GREY='#75828c'; GOLD='#a66d10'
plt.rcParams.update({'font.family':['DejaVu Sans','Droid Sans Fallback'],
 'font.size':10.5,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
 'pdf.fonttype':42,'figure.facecolor':'white','savefig.facecolor':'white','axes.labelcolor':SLATE,'text.color':'#182b36','pdf.compression':8})
metadata={'Creator':'PREBUILD-03 plot_technical.py','CreationDate':None,'ModDate':None}
NAMES={1:'01_counter_timing',2:'02_parent_child_handshake',3:'03_budget_transaction',4:'04_observer_chain',
       5:'05_fault_tests',6:'06_validator_dependencies',7:'07_final_admission'}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def lines(p):return [json.loads(l) for l in p.read_text().splitlines() if l]
def rel(p):return p.relative_to(ROOT).as_posix()
def writej(p,x):
    p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def freeze(i,rows,paths,scope,extra=None):
    docs={rel(p):sha(p) for p in sorted(set(paths))}
    payload={'figure':NAMES[i],'scope':scope,'sources_sha256':docs,'rows':rows}
    if extra:payload.update(extra)
    writej(OUT/'numerical_sources'/(NAMES[i]+'.json'),payload)
    return payload
def save(fig,n):
    fig.savefig(OUT/'thesis_png'/(NAMES[n]+'.png'),dpi=175,facecolor='white')
    fig.savefig(OUT/'thesis_pdf'/(NAMES[n]+'.pdf'),metadata=metadata)
    plt.close(fig)
def header(fig,title,subtitle):
    fig.text(.04,.965,title,ha='left',va='top',size=18,weight='bold')
    fig.text(.04,.901,subtitle,ha='left',va='top',size=10.5,color=SLATE)
def footer(fig,txt):fig.text(.04,.035,txt,ha='left',va='bottom',size=9,color=SLATE)
def xyaxes(fig):
    ax=fig.add_axes([.29,.18,.64,.62]);ax.grid(axis='x',alpha=.22);ax.set_axisbelow(True)
    ax.set_xlabel('单调墙钟相对时间（ms）');return ax
def event_plot(ax,rows):
    n=len(rows);times=[x['t_ms'] for x in rows]; xmax=max(times) if times else 1
    for j,r in enumerate(rows):
        color=r.get('color',BLUE);ax.hlines(j,0,r['t_ms'],color=color,alpha=.35,lw=1.5)
        ax.scatter(r['t_ms'],j,s=42,c=color,zorder=3)
        ax.text(r['t_ms']+.009*max(xmax,1),j,format(r['t_ms'],'.1f'),va='center',fontsize=8.7,color=SLATE)
    ax.set_yticks(range(n),[r['label'] for r in rows]);ax.set_xlim(-.02*xmax,1.11*xmax);ax.set_ylim(n-.3,-.7);ax.spines['left'].set_visible(False);ax.tick_params(axis='y',length=0)
def transaction():
    paths=[CASE/'parent_result.json',CASE/'case.json',CASE/'counter/native_events.jsonl',CASE/'counter/edge_journal.jsonl',CASE/'counter/protocol.jsonl']
    committed=sorted(CASE.glob('ledger/*/*.committed.json'));paths.extend(committed);paths.append(ROOT/'observer/protocol.py')
    d=read(paths[0]);case=read(paths[1]);native=lines(paths[2]);edge=lines(paths[3]);protocol=lines(paths[4]); events=[read(p) for p in committed]
    trial=d['trial_id']; c=d['counter_result']
    assert trial==case['trial'] and d['status']==case['outcome']=='COMPLETED_SOFTWARE_FIXTURE'
    assert all(r['trial_id']==trial and r['nonce']==d['nonce'] for r in events) and all(t['trial_id']==trial for t in d['events'])
    assert all(r['ack']['challenge']==c['challenge'] for r in protocol)
    assert sorted({r['reservation_id'] for r in edge if 'reservation_id' in r})==[c['reservation_id']]
    key=events[0]['public_key_hex'];prev='0'*64
    for j,r in enumerate(events,1):verify_event(r,key,j,prev);prev=r['current_event_hash']
    signed=[r['ack']['fixture_child_proof']['event'] for r in protocol if r['kind'] in ('READY','FINAL_CHECK')]
    assert len(signed)==2 and [r['kind'] for r in signed]==['PARENT_ACK','COUNTER_ARMED']
    assert all(next(w for w in events if w['sequence']==r['sequence'])==r for r in signed)
    assert signed[1]['payload']['first_ack']==signed[0]['current_event_hash']
    assert sum(r['entry'] for r in native)==c['admitted_entries'] and sum(r['normal_return'] for r in native)==c['normal_returns']==1
    assert all(r['process_identity']==native[0]['process_identity'] for r in native)
    return d,native,events,paths
def timing1():
    d,native,events,p=transaction();sim=d['counter_result'];r=[a for a in native if a['kind'] not in ('ready','final_check')]
    label=dict(begin='计数器开始',alloc_call='临时对象分配 · 调用',alloc_return='临时对象分配 · 返回',step_call='替身步 · 调用点',step_body='替身步 · 函数体入口',
               step_return='替身步 · 正常返回',free_call='对象释放 · 调用',free_return='对象释放 · 返回',end='计数器结束')
    t0=r[0]['mono_ns'];rows=[dict(label=label[a['kind']],kind=a['kind'],monotonic_ns=a['mono_ns'],t_ms=(a['mono_ns']-t0)*1e-6,
                       generation=a['generation'],entry=a['entry'],normal_return=a['normal_return'],fixture_sim_time=a['sim_time'],
                       color=GREEN if a['kind'] in ('step_body','step_return') else BLUE) for a in r]
    freeze(1,rows,p,'GDB观测的无模型原生替身',dict(trial_id=d['trial_id'],actual_mj_step=sim['actual_mj_step'],actual_main_integrations=sim['actual_main_integrations']))
    fig=plt.figure(figsize=(9.1,6));header(fig,'计数器在替身函数入口与返回处留下独立记录','同一次无模型事务；以计数器开始为 0 ms。点旁数值为相对时间。')
    event_plot(xyaxes(fig),rows)
    footer(fig,'替身正常返回 1 次；真实 mj_step 调用 0 次。替身寄存器记录的 2 ms 只属于合成数据。');save(fig,1)
def timing2():
    d,native,events,p=transaction(); translated={'IDENTITY_VERIFIED':'身份核对','BUDGET_RESERVED':'构建替身预算预留','PREPARED':'子端准备就绪','PARENT_ACK':'父端 ACK',
        'FINAL_CHECK':'子端最终复核','GRANT':'父端准许替身继续','COUNTER_ARMED':'计数器就绪','STEP_ENTRY':'替身步入口','STEP_RETURN':'替身步返回',
        'STOPPED':'子端停止','COMPLETED':'完成回执','PERMANENTLY_CLOSED':'永久关闭'}
    t0=d['events'][0]['monotonic_ns'];rows=[dict(label=translated[r['state']],state=r['state'],seq=r['sequence'],monotonic_ns=r['monotonic_ns'],
        t_ms=(r['monotonic_ns']-t0)*1e-6,color=GREEN if r['state'] in ('PARENT_ACK','FINAL_CHECK','GRANT') else BLUE) for r in d['events']]
    freeze(2,rows,p,'父进程实际记录的替身握手状态及单调墙钟',dict(trial_id=d['trial_id'],parent_pid=d['parent']['host_pid'],child_pid=d['child']['host_pid'],child_returned_signed_events=['PARENT_ACK','COUNTER_ARMED']))
    fig=plt.figure(figsize=(9.1,6.7));header(fig,'父子握手从身份核对到永久关闭','父进程实际登记的状态；子侧两处签名回读均与本次见证链对应。')
    event_plot(xyaxes(fig),rows);footer(fig,'同一次软件事务的实测墙钟间隔。正式授权 0 份；这些时延没有硬实时最坏上界。');save(fig,2)
def budgets():
    d,native,events,p=transaction();t0=events[0]['monotonic_ns'];r=d['counter_result'];rows=[]
    b=s=ret=0
    for ev in events:
        if ev['kind']=='BUDGET_RESERVED':b=ev['payload']['fixture_build'];assert ev['payload']['formal_build']==0
        if ev['kind']=='STEP_ENTRY':s+=1;assert ev['payload']['reservation_id']==r['reservation_id']
        if ev['kind']=='STEP_RETURN':ret+=1;assert ev['payload']['reservation_id']==r['reservation_id']
        rows.append(dict(kind=ev['kind'],mono_ns=ev['monotonic_ns'],t_ms=(ev['monotonic_ns']-t0)*1e-6,build_reserved=b,step_reserved=s,step_returned=ret,formal_grant=d['formal_grant']))
    freeze(3,rows,p,'事务预算按持久化见证顺序累计；正式预算为零',dict(trial_id=d['trial_id'],step_reservation=r['reservation_id']))
    fig=plt.figure(figsize=(9.3,5.4));header(fig,'构建预留与临时步预留分别记账','一次无模型事务；每条阶梯显示相应事件的累计次数。')
    ax=fig.add_axes([.23,.2,.70,.58]);tt=[r['t_ms'] for r in rows]
    for k,(key,lab,co) in enumerate([('build_reserved','构建替身预留',BLUE),('step_reserved','临时步替身预留',GOLD),('step_returned','临时步替身返回',GREEN),('formal_grant','正式执行授权',SLATE)]):
        vals=np.array([float(r[key]) for r in rows]);y=(3-k)+.46*vals
        ax.step(tt,y,where='post',color=co,lw=2.4);ax.text(tt[-1]+2,y[-1],str(int(vals[-1])),va='center',color=co,weight='bold')
    ax.set_yticks([3.23,2.23,1.23,.23],['构建替身预留','临时步替身预留','临时步替身返回','正式执行授权'])
    ax.tick_params(axis='y',length=0);ax.spines['left'].set_visible(False);ax.set_ylim(-.18,3.7);ax.set_xlim(-2,tt[-1]*1.065);ax.grid(axis='x',alpha=.2);ax.set_xlabel('距首条见证记录的单调墙钟时间（ms）')
    footer(fig,'阶梯上升一次记 1；右端为总数。两次替身预留均有各自的登记节点。');save(fig,3)
def witness():
    d,native,events,p=transaction();rows=[]
    for i,ev in enumerate(events):rows.append(dict(sequence=ev['sequence'],event=ev['kind'],previous=ev['previous_event_hash'],current=ev['current_event_hash'],
            observer_pid=ev['observer_identity']['pid'],hash_verified=True,signature_verified=True,monotonic_ns=ev['monotonic_ns']))
    freeze(4,rows,p+[ROOT/'observer/protocol.py'],'使用随本次事务封存的软件公钥逐条复算摘要并验证Ed25519签名',dict(trial_id=d['trial_id'],off_guest='UNBOUND'))
    fig=plt.figure(figsize=(10,6.2));header(fig,'独立进程见证的 11 条记录形成连续摘要链','每一行的前序摘要对应上一行的当前摘要；图中显示前 10 个十六进制字符。')
    ax=fig.add_axes([.055,.13,.90,.67]);ax.axis('off');data=[[r['sequence'],r['event'],r['previous'][:10],r['current'][:10],'通过'] for r in rows]
    tb=ax.table(cellText=data,colLabels=['序号','事件','前序摘要','当前摘要','摘要与签名复核'],cellLoc='center',loc='center',colWidths=[.10,.29,.20,.20,.21],bbox=[0,0,1,1])
    style_table(tb,len(data),5);footer(fig,'观察者 PID '+str(rows[0]['observer_pid'])+'；父进程 PID '+str(d['parent']['host_pid'])+'。软件签名链在同一虚拟机内核验，机外见证待绑定。');save(fig,4)
def style_table(tb,n,m):
    tb.auto_set_font_size(False);tb.set_fontsize(9.6)
    for i in range(n+1):
        for j in range(m):
            cell=tb[i,j];cell.set_edgecolor('white');cell.set_linewidth(1.2);cell.set_facecolor('#dceaf0' if i==0 else '#f0f4f5' if i%2 else 'white')
            if i==0:cell.get_text().set_weight('bold')
def dependency():
    p=ROOT/'requalification_orchestrator/STAGE_DEPENDENCY_GRAPH.json';d=read(p);items=d['stages']; labels=['输入身份','模型结构','108 槽状态','136 对分类','85 对 FCL','局部连续几何','A_R/32','32 个叶','247 个前缀','493 条时序','986 个子情况']
    assert len(items)==len(labels)==11 and sum(x['invocation']!='gate' for x in items)==8
    paths=[p]+[ROOT/'requalification_orchestrator'/r['source'] for r in items];assert all(sha(f)==r['source_sha256'] for f,r in zip(paths[1:],items))
    freeze(6,[dict(**r,label=l) for r,l in zip(items,labels)],paths,'同一冻结替身输入包的实际调度顺序，额外门与原验证器分列')
    fig=plt.figure(figsize=(10.1,5.8));header(fig,'八个构建后验收器串联为 11 个顺序阶段','每个节点先预留一次尝试，上一节点的持久化回执作为下一节点的输入。')
    ax=fig.add_axes([.045,.20,.91,.57]);ax.axis('off');ax.set_xlim(-.6,3.6);ax.set_ylim(-.4,2.4)
    coords=[(0,2),(1,2),(2,2),(3,2),(3,1),(2,1),(1,1),(0,1),(0,0),(1,0),(2,0)]
    for (x,y),(X,Y) in zip(coords,coords[1:]):
        dx,dy=X-x,Y-y;ax.annotate('',(X-.425*dx,Y-.24*dy),(x+.425*dx,y+.24*dy),arrowprops=dict(arrowstyle='-|>',color=SLATE,lw=1.5))
    for i,((x,y),r,lab) in enumerate(zip(coords,items,labels),1):
        fill='#e3eff4' if r['invocation']!='gate' else '#f7edd9';edge=BLUE if r['invocation']!='gate' else GOLD
        ax.add_patch(FancyBboxPatch((x-.40,y-.21),.8,.42,boxstyle='round,pad=.018,rounding_size=.04',lw=1.4,ec=edge,fc=fill))
        ax.text(x,y,str(i).zfill(2)+'  '+lab,ha='center',va='center',size=10.0)
    ax.legend(handles=[Line2D([0],[0],lw=6,color=BLUE,label='冻结的 Python 验收入口（8）'),Line2D([0],[0],lw=6,color=GOLD,label='调度器附加门（3）')],loc='upper right',bbox_to_anchor=(1,-.035),frameon=False,ncol=2)
    footer(fig,'替身链完成 11/11；新模型原生回执及全域数学输入须另行取得。');save(fig,6)
def faults():
    p=ROOT/'fault_injection/INTEGRATED_TEST_RESULTS.json';cases=read(p)['cases']
    require_ids=sorted(int(c['id']) for c in cases)
    if len(set(require_ids))!=len(cases) or not set(range(1,41)).issubset(require_ids):raise ValueError('fault matrix coverage')
    groups=[(1,3,'独立审批与申请'),(4,11,'输入、运行身份及计数器注册'),(12,18,'原生停点、对象与返回'),(19,24,'持久台账、见证与 ACK'),(25,30,'握手、截止与运行库'),(31,36,'并发、重启与回滚'),(37,40,'构建产物与退出回执')]
    if require_ids[-1]>40:groups.append((41,require_ids[-1],'补充集成测试'))
    rows=[];sources=[p];detail=[]
    for c in cases:
        assert type(c['pass']) is bool
        row=dict(c);rr=row['raw'];q=ROOT/rr
        assert q.is_file() and sha(q)==row['raw_sha256'];sources.append(q);row['raw_file_sha256']=sha(q)
        detail.append(row)
    for lo,hi,label in groups:
        cs=[c for c in cases if lo<=int(c['id'])<=hi]
        if cs:rows.append(dict(label=label,lo=lo,hi=hi,total=len(cs),passed=sum(c['pass'] for c in cs),failed=sum(not c['pass'] for c in cs)))
    freeze(5,rows,sources,'按预登记编号分组的软件故障测试；分母为本轮集成用例',dict(cases=detail))
    fig=plt.figure(figsize=(10.2,6.1));header(fig,'集成故障注入覆盖及预期行为符合数',f'本轮 {len(cases)} 项用例中，{sum(c["pass"] for c in cases)} 项符合预期；统计单位为集成用例。')
    ax=fig.add_axes([.33,.20,.59,.60]);ys=np.arange(len(rows))
    for y,r in zip(ys,rows):
        ax.barh(y,r['passed'],height=.50,color=GREEN);ax.barh(y,r['failed'],height=.50,left=r['passed'],color=RED)
        ax.text(r['total']+.1,y,f"{r['passed']}/{r['total']}",va='center',size=10)
    ax.set_yticks(ys,[f"{r['lo']:02d}–{r['hi']:02d}   {r['label']}" for r in rows]);ax.invert_yaxis();ax.spines['left'].set_visible(False)
    ax.tick_params(axis='y',length=0);ax.grid(axis='x',alpha=.2);ax.set_xlim(0,max(r['total'] for r in rows)*1.14+0.2);ax.xaxis.set_major_locator(MaxNLocator(integer=True));ax.set_xlabel('用例数量')
    footer(fig,'符合预期也包括复现已知缺口：第 36 项确认，同机双存储同时回滚后，替身预算能够再次预留。');save(fig,5)
def finalmatrix():
    p=ROOT/'admission/final_matrix.json';raw=read(p);rows=raw['rows']
    assert len(rows)==len({r['id'] for r in rows}) and rows
    freeze(7,rows,[p],'最终构建资格；逐项状态保留原文',dict(decision=raw['decision'],production_budget=raw['production_budget'],M0_M6=raw['M0_M6']))
    height=max(6.6,2.5+.49*len(rows));fig=plt.figure(figsize=(14,height))
    title='构建前最终资格矩阵'
    fig.text(.04,.97,title,ha='left',va='top',size=19,weight='bold')
    fig.text(.04,.97-.57/height,raw['decision']+'　｜　有效预算 '+str(raw['production_budget'])+'；各项结论的适用范围见末列。',ha='left',va='top',size=10.5,color=SLATE)
    data=[[str(r['id']),str(r['check']),str(r['status']),textwrap.fill(str(r['scope']),width=40)] for r in rows]
    ax=fig.add_axes([.045,.12,.91,.84-.6/height]);ax.axis('off')
    tb=ax.table(cellText=data,colLabels=['序号','核验项','最终状态','本轮证据范围'],cellLoc='left',loc='center',bbox=[0,0,1,1],colWidths=[.052,.28,.12,.548])
    style_table(tb,len(rows),4)
    for i,r in enumerate(rows,1):
        st=str(r['status']).upper()
        color=RED if any(w in st for w in ('BLOCK','DENY','NOT_FOUND','UNBOUND','UNQUALIFIED')) else GOLD if any(w in st for w in ('PARTIAL','NOT_RUN','HOLD','PENDING')) else GREEN
        tb[i,2].get_text().set_color(color)
        for j in (1,2,3):
            col=tb[i,j];txt=col.get_text().get_text();col.get_text().set_ha('left')
            if len(txt)>47:col.get_text().set_fontsize(8.1)
    footer(fig,'有效编译预算为 0。真实 XML 构建、mj_step、正式主状态积分及执行器派发均为 0。');save(fig,7)
def seal():
    payload=[]
    for i,n in NAMES.items():
        paths=[OUT/'numerical_sources'/(n+'.json'),OUT/'thesis_png'/(n+'.png'),OUT/'thesis_pdf'/(n+'.pdf')]
        if any(not p.is_file() for p in paths):continue
        payload.append(dict(index=i,name=n,files=[dict(path=rel(p),sha256=sha(p),bytes=p.stat().st_size) for p in paths],
                            plot_script=rel(Path(__file__).resolve()),script_sha256=sha(Path(__file__).resolve())))
    writej(OUT/'figure_manifest.json',dict(figures=payload,source='actual archived records plus independent software-test observations',scope='technical only'))
    src=[p for p in OUT.rglob('*') if p.is_file() and p.name!='SHA256SUMS' and '__pycache__' not in p.parts and p.suffix not in ('.tmp','.pyc')]
    (OUT/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(OUT).as_posix()+'\n' for p in sorted(src)))
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--figures',nargs='+',type=int,default=list(NAMES))
    todo=ap.parse_args().figures
    functions={1:timing1,2:timing2,3:budgets,4:witness,5:faults,6:dependency,7:finalmatrix}
    for i in todo:functions[i]()
    seal();print('figures written:',todo)
