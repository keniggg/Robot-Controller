from collections import defaultdict
from math import isfinite
from collect_technical import pack,tab,js,subset,truth,R
def collect(idx):
    if idx==7:
        p='wallclock_watchdog/historical_latency.csv';j='wallclock_watchdog/latency_summary.json';r=tab(p);assert len(r)==32
        seeds=[];extras=[]
        for ack in sorted((R/'wallclock_watchdog/sessions').glob('*.ack')):
            rel=str(ack.with_suffix('.result').relative_to(R));z=js(rel);pts={x['event']:x for x in z['events']}
            if z['reason'] is None and 'published' in pts and 'frozen' in pts:
                seeds.append((pts['frozen']['freeze_ns']-pts['published']['monotonic_wall_time'])/1000);extras.append(rel)
        assert seeds and min(seeds)>=0
        pack(idx,'软件 STOP 发布到冻结及落盘确认的墙钟分布',
            '06D 有 32 次跨进程实测。06E 单列具有完整发布和冻结回执的已封锁软件场景，不合并失败场景的缺失响应。\n横轴为单调墙钟，单次观测最大值与配置期限均不能证明最坏调度上界。',
            {'series':{'06D 发布至冻结':[float(a['freeze_us'])for a in r],'06D 发布至落盘确认':[float(a['durable_ack_us'])for a in r],'06E 发布至冻结':seeds},'summary':js(j)},[p,j,*extras]);return
    if idx==1:
        p='terminal_candidates/terminal_candidate_comparison.csv';m='terminal_candidates/membership_summary.csv'
        ms={r['candidate']:r for r in tab(m)}; comparison=tab(p)
        status=[];names=[];src=[p,m]
        for name in 'ABCD':
            r=ms[name];q=next(a for a in comparison if a['candidate']==name)
            path=f'terminal_candidates/terminal_candidate_certificates/{name}_linear.json';src.append(path)
            shapes=js(path)['forms']; pdef=all(float(form['pivot_P'])>0 for form in shapes.values());loss=all(float(form['pivot_loss'])>0 for form in shapes.values())
            status.append([2 if pdef else 1,2 if loss else 1,2 if int(r['prefix_sustained_finite'])==247 else 1,2 if q['native_full_domain']=='PASS' else 1])
            names.append({'A':'A 方向椭球','B':'B 耦合分块','C':'C 分层集合','D':'D 多区域'}[name])
        reduced='terminal_candidates/A_R32_finite.json';sm=js(reduced);src.append(reduced)
        labels=[*names,*['A 半径 1/'+x['candidate'][3:] for x in comparison if x['candidate'].startswith('A_R')]]
        at=[int(x['freeze_rows']) for x in comparison];times=[int(x['latest_finite_suffix'])*2 for x in comparison]
        pack(idx,'终端集合的冻结时覆盖与持续入集时间',
             '四种集合族及 A 的三个缩小半径子方案均保留 24 维。持续入集时间取自有限图上的末段。\n原生全域包含条件须独立证明，详见终端候选表。',{'names':labels,'at_freeze':at,'latest_ms':times,'proof_criteria':['positive_form','linear_contraction','finite_suffix','native_invariance'],'proof_status_family':status,'comparison':comparison,'membership':list(ms.values()),'reduced':sm},src);return
    p='interval_branch_bound/cells.csv';r=tab(p)
    if idx==2:
        by=defaultdict(list)
        for a in r:
            if a.get('candidate',a.get('set','A'))!='A':continue
            t=int(a['strip']);by[f'区间 {t}'].append(dict(lo=float(a['lo']),hi=float(a['hi']),depth=int(a['depth']),status=a['status']))
        assert len(by)==8
        pack(idx,'八个双指共模区间的细分记录','显示原半径 A。绿色为空交集，蓝色为已处理或待证的可行区间，纵坐标为细分深度。\n保留空交集、已处理单元及其子代，完整父子身份见原始数值表。',
             {'by_strip':dict(sorted(by.items()))},[p,'terminal_candidates/unresolved_8_strips.csv']);return
    if idx==3:
        series=defaultdict(list);counts=[0,0]
        for a in r:
            if a.get('real_cost_upper') not in ('',None):
                x=float(a['real_cost_upper'])
                if isfinite(x) and x>0:series[a['candidate']].append(x/float(a['budget']))
            if truth(a['terminal_leaf']) and a['status']!='EMPTY_PROVED':
                val=a.get('native_remainder_upper');counts[0 if val not in ('',None) and isfinite(float(val)) else 1]+=1
        assert sum(map(len,series.values()))>0
        pack(idx,'条件余项上界与原生整步余项的可核验性',
             '左图统计已求值单元的条件二次代价上界与预算之比，竖线为预算。父子单元相关。\n右图只计可行终端叶的原生余项字段，已证明为空的叶已扣除。',
             {'series':dict(series),'native_counts':counts,'unit':'weighted normalized quadratic cost (dimensionless)'},[p,'interval_branch_bound/protocol.json'])
