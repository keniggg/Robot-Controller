"""Read archived receipts only. No model or project module is imported."""
import argparse,csv,hashlib,json
from collections import Counter
from pathlib import Path

BLUE="#146c80";RED="#a43844";GREEN="#286849";AMBER="#96601a"
def require(condition,label):
    if not condition:raise ValueError(label)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(out,obj):
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+"\n",encoding='utf-8')
def card(name,*lines,color=BLUE):return dict(name=name,lines=list(lines),color=color)
LABELS={'IDENTITY_VERIFIED':'绑定模型摘要与进程身份','EXTERNAL_CHALLENGE':'取得见证 challenge','EXTERNAL_BUDGET_RESERVED':'见证账本预留','REQUEST':'本地持久化请求','BUDGET_RESERVED':'本地持久化预留','PREPARED':'子端准备就绪','PARENT_ACK':'父端应答','FINAL_CHECK':'子端最终检查','GRANT':'授予替身一次性额度','COUNTER_ARMED':'计数器就绪','NO_MODEL_FIXTURE_ENTRY_GATE':'无模型入口复核','STEP_ENTRY':'替身入口','STEP_RETURN':'替身正常返回','STOP':'计数器停止','FINAL_RECONCILIATION':'外部与本地最终对账','COMPLETED':'本地完成','EXIT':'持久化退出'}
ROLL={'SNAPSHOT_BOTH_STORES':'保存父端及观察者副本','NEW_PARENT':'启动父进程','EXTERNAL_RESERVED':'见证预留','SIGNED_OBSERVER_COMMITTED':'观察者签名提交','PARENT_COMMITTED':'父端提交','OBSERVER_EXITED':'首次观察者退出','FIRST_PARENT_EXIT':'首个父进程退出','RESTORE_PARENT_AND_OBSERVER_FROM_SNAPSHOT':'恢复两份旧本地副本','DENY':'重复请求被拒绝'}
CN_MATRIX=['临时 MjData 身份','SDK 入口计数','真实 TryCompile 正常返回','入口后崩溃处理','独立构建审批','父子双向握手','积分入口端到端覆盖','一次性预算事务','本地独立观察进程','快照外防双库回滚','生产信任源','最终构建准入']
class Inputs:
    def __init__(self,root):self.root=root;self.prov={}
    def path(self,name):
        path=self.root/name;h=digest(path);self.prov[name]=dict(path=name,bytes=path.stat().st_size,sha256=h);return path
    def js(self,name):return json.loads(self.path(name).read_bytes())
    def jl(self,name):return [json.loads(line) for line in self.path(name).read_bytes().splitlines()]
    def csv(self,name):
        with self.path(name).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def build(root,output):
    acc=Inputs(root)
    def submit(fid,title,sub,kind,footer,**kw):
        write(output/(fid+'.json'),dict(id=fid,title=title,subtitle=sub,kind=kind,footnote=footer,sources=list(acc.prov.values()),**kw))
        acc.prov.clear()
    scene='integration/qualification/normal/'
    def normal():
        trace=acc.csv('integration/accepted_timeline.csv');r=acc.js(scene+'external_reservation.json')
        p=acc.js(scene+'parent_result.json');x=acc.js(scene+'integrated_exit.json');log=acc.jl(scene+'integration.jsonl')
        require(all(row['trial_id']==p['trial_id']==r['trial_id'] and row['nonce']==p['nonce']==r['nonce'] and row['joined_external_hash']==r['current_event_hash'] for row in trace),'different transactions')
        require(all(row['binding']['trial_id']==p['trial_id'] for row in log),'log transaction identity')
        require(x['reservation_anchor']['reservation_hash']==r['current_event_hash'] and p['real_steps']==0,'normal binding')
        byname={i['kind']:i for i in log}
        t0=log[0]['mono_ns']
        for t in trace:
            e=byname[t['stage']]
            require(int(t['monotonic_ns'])==e['mono_ns'] and abs((e['mono_ns']-t0)/1e6-float(t['elapsed_ms']))<1e-6,'clock interpretation')
        return trace,r,p,x,log
    trace,r,p,x,log=normal()
    prod=acc.js('trust_domains/current_binding_review.json')
    for file in ['off_guest_witness_client','off_guest_witness_server','off_guest_witness_verifier']:
        acc.path('off_guest_witness/'+file+'.py')
    require(x['off_guest']=='UNBOUND' and prod['external_endpoint'] is None,'external status changed')
    submit('01_witness_architecture','见证服务与快照边界','同主机测试服务已有预留回执。独立机外服务地址和受托公钥均未绑定。','blocks','箭头文字表示实际交互方向。单个进程的独立 PID 不提供机外部署证明。',
        cards=[card('父端监督进程',f"PID {p['parent']['host_pid']}；本地事务与退出回执",'请求 → 见证客户端','从父进程读取真实单调时钟'),card('见证客户端与验证器','发送 challenge 与预算绑定摘要','验证签名、服务代次、序号和账本头','已签预留 → 本地事务'),card('本地观察者与无模型子进程',f"观察者 PID {p['observer']['pid']}；子端 PID {p['child']['host_pid']}",'父端应答及计数器事件受监督','双方各有进程身份和持久记录'),card('测试见证账本',f"账本序号 {r['sequence']}；替身构建额度已预留 {r['consumed_build_budget']} 次",'同机软件服务独立保存账本','生产域 OFF_GUEST_WITNESS 为 UNBOUND',color=AMBER)],
        trial_id=r['trial_id'],external_reservation_hash=r['current_event_hash'],deployment=x['off_guest'])
    trace,r,p,x,log=normal()
    q=next(a['detail']['challenge'] for a in log if a['kind']=='EXTERNAL_CHALLENGE')
    require(q['challenge']==r['challenge'] and q['binding_digest']==r['binding_digest'] and q['client_challenge']==r['client_challenge'],'challenge binding')
    selected=['EXTERNAL_CHALLENGE','EXTERNAL_BUDGET_RESERVED','REQUEST','BUDGET_RESERVED','GRANT','FINAL_RECONCILIATION','EXIT']
    rows=[dict(name=LABELS[a['stage']],ms=float(a['elapsed_ms']),annotation=('账本序号 '+str(r['sequence']) if a['stage']=='EXTERNAL_BUDGET_RESERVED' else '')) for a in trace if a['stage'] in selected]
    submit('03_challenge_budget','挑战应答与预算的两次持久化','同一软件事务中，服务的已签预留早于本地预算提交，之后才确认子端许可。','timeline',f"trial {r['trial_id'][:12]}  ·  替身预留 {r['consumed_build_budget']} 次；正式构建及积分预算均为 0。时间均取自同一父端记录。",rows=rows,trial_id=r['trial_id'],budget_receipt={k:r[k] for k in ['sequence','current_event_hash','previous_event_hash','challenge','client_challenge','binding_digest','consumed_build_budget','consumed_step_budget']})
    keys=acc.csv('trust_domains/KEY_BINDING_AUDIT.csv');raws=acc.csv('trust_domains/SIGNATURE_DOMAIN_TESTS.csv')
    for k in keys: acc.path(k['source'])
    require([k['domain'] for k in keys]==['TEST_SIGNING','RELEASE_CANDIDATE','PRODUCTION_AUTHORIZATION','OFF_GUEST_WITNESS'],'signature domains changed')
    cn=['软件替身签名','历史候选发布','正式构建授权','机外见证']
    detail=[['仅软件域 fixture_attestation','测试用有效期和吊销清单'],['已复核历史 06H manifest','当前正式票据数量为 0'],['独立审批主体、公钥及来源未绑定','正式审批回执 NOT_FOUND'],['独立服务公钥及部署来源未绑定','本机测试见证使用隔离签名域']]
    cards=[card(cn[i],k['domain'],detail[i][0],detail[i][1],color=BLUE if k['key_sha256'] else AMBER) for i,k in enumerate(keys)]
    submit('04_domain_separation','四个签名域的证据与用途','已登记的测试密钥和历史发布密钥各自绑定特定用途。正式审批和机外见证仍缺独立来源。','blocks','图内适用范围来自各域登记及验签回执。完整公钥指纹、时效和吊销要求见随图数值源。',cards=cards,domains=keys,domain_test_count=len(raws))
    trace,r,p,x,log=normal()
    confirms={'CONFIRMED_ENTRY_GATE':'确认替身入口前账本','CONFIRMED_COUNTER_STOP':'确认停止时账本','CONFIRMED_FINAL_RECONCILIATION':'确认最终对账前账本'}
    rows=[]
    for a in log:
        stage=a['kind']
        if stage in LABELS: name=LABELS[stage]
        elif stage.startswith('CONFIRMED_BEFORE_'): name='确认 '+LABELS[stage[len('CONFIRMED_BEFORE_'):]]
        else: name=confirms[stage]
        rows.append(dict(seq=a['seq'],name=name,ms=(a['mono_ns']-log[0]['mono_ns'])/1e6,stage=stage))
    require(rows and [x['seq'] for x in rows]==list(range(1,len(rows)+1)),'missing rows')
    submit('05_supervision','父子监督与见证复核的完整顺序',f"正常无模型事务，共 {len(rows)} 个事件。按列自上而下阅读，时间从父端绑定身份起算。",'table',f"trial {r['trial_id'][:12]}  ·  替身入口 {p['counter_result']['admitted_entries']} 次，正常返回 {p['counter_result']['normal_returns']} 次，真实 mj_step 0 次。",rows=rows,trial_id=r['trial_id'],separate_clock='同一采集日志 MONOTONIC；未用服务端 UTC 差计算时延')
    sdk=acc.csv('sdk_coverage/INTEGRATOR_ENTRYPOINT_AUDIT.csv');st=acc.js('sdk_coverage/static_evidence.json')
    sets=[('公开步进入口与积分核',{x['name'] for x in sdk[:10]}),('编译、装载与对象生命周期',{x['name'] for x in sdk[10:17]}),('向量、解析与回调分派',{x['name'] for x in sdk[17:20]}),('插件与回调指针槽',{x['name'] for x in sdk[20:25]}),('TryCompile 内部调用位置',{x['name'] for x in sdk if x['category']=='inside_TryCompile'})]
    require(len(sdk)==31 and sum(len(k) for _,k in sets)==31 and all(x['relative_pc'] for x in sdk),'SDK group changed')
    rows=[]
    for name,names in sets:
        matched=sum(x['registered_03']=='True' for x in sdk if x['name'] in names);rows.append(dict(name=name,values=[matched,len(names)-matched],members=sorted(names)))
    submit('06_sdk_coverage','冻结 SDK 的积分相关入口覆盖','31 个函数、指针槽或内部调用位置。颜色表示是否具有 PREBUILD-03 的停点注册记录。','bars','停点注册与命中分别记账。历史注册未触发；本轮静态审计未加载 SDK、未触发真实编译或积分。',rows=rows,segments=[dict(name='历史已注册',color=BLUE),dict(name='仅静态定位',color=AMBER)],unit='位置数',full_records=sdk,static_inputs=st['inputs'],dynamic_hits_03=st['historical_hits'],current_dso_load=st['current_dso_load'])
    raw=acc.js('anti_rollback/raw/case_05.json')
    roll_all=acc.csv('anti_rollback/ROLLBACK_TIMELINE.csv')
    roll=[a for a in roll_all if str(a['case_id']).upper().lstrip('W').lstrip('0')=='5']
    readback=next(a for a in roll if a['event']=='EXTERNAL_DB_READBACK')
    roll=[a for a in roll if a['event']!='EXTERNAL_DB_READBACK']
    raw_events=raw['evidence']['steps']
    require(len(roll)==len(raw_events) and [int(x['monotonic_ns']) for x in roll]==[x['monotonic_ns'] for x in raw_events],'rollback series')
    require(raw['observed']=='REMOTE_DENY:USED_REQUEST_ID' and len(raw['evidence']['external_receipts'])==1,'case5 result')
    rows=[]
    for a in roll:
        ev=a['event'];known=a['witnessed_sequence'];dt=(int(a['monotonic_ns'])-int(roll[0]['monotonic_ns']))/1e6
        rows.append(dict(name=ROLL[ev],ms=dt,annotation='签名序号 '+str(known) if known else '',negative=ev=='DENY',reported_sequence=known or None,pid=a['reporter_pid'],event=ev))
    submit('02_rollback','两个本地账本回滚后的重复请求','案例 W05。首次预留已由测试见证持久化，父端与本地观察者随后恢复到旧副本。','timeline','尾部未取得新签名序号。服务保存一份预留，第二个父进程收到 USED_REQUEST_ID。此次恢复的是本机软件副本。',rows=rows,deferred_db_readback=readback,observed=raw['observed'],scope=raw['evidence']['snapshot_scope'])
    suite=acc.js('fault_injection/QUALIFICATION_RESULTS.json');cases=suite['cases']
    groups=sorted({r['group'] for r in cases})
    cn={'witness':'见证服务与回滚','parent':'父子监督与计数器','trust':'签名域与正式信任'}
    rows=[]
    for k in groups:
        relevant=[c for c in cases if c['group']==k]
        for c in relevant: require(digest(acc.path(c['raw']))==c['sha256'],'case SHA '+c['id'])
        yes=sum(c['passed'] is True for c in relevant);rows.append(dict(name=cn.get(k,k),values=[yes,len(relevant)-yes],ids=[c['id'] for c in relevant]))
    submit('07_faults','本轮故障注入的逐组结果',f"独立编号 {suite['total']} 项，其中 {suite['passed']} 项符合预登记的软件判据。历史 PREBUILD-03 的 43 项不计入。",'bars','一次测试通过表示收到了预期结果。失联、异常退出和拒绝可以是预期结果。',rows=rows,segments=[dict(name='符合预期',color=GREEN),dict(name='与预期不符',color=RED)],unit='本轮不同用例数')
    mat=acc.js('admission/MATRIX.json');require(len(mat['rows'])==12,'matrix incomplete')
    rows=[]
    for (cn,r) in zip(CN_MATRIX,mat['rows']):
        acc.path(r['source']);rows.append(dict(name=cn,original_check=r['name'],status=r['status'],description=r['reason']))
    submit('08_admission','新台架的最终构建资格','12 项分别记录软件、原生 SDK、正式审批和机外部署的证据范围。','matrix',f"最终决策 {mat['decision']}  ·  正式预算 {mat['formal_budget']}  ·  真实积分 {mat['real_steps']} 步。",rows=rows,decision=mat['decision'])
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--version',type=Path,default=Path(__file__).resolve().parents[1]);p.add_argument('--output',type=Path)
    a=p.parse_args();build(a.version.resolve(),(a.output or a.version/'figures/numerical_sources').resolve())
