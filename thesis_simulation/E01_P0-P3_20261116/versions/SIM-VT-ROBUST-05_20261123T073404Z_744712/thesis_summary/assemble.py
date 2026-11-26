"""Verify upstream hashes and assemble comparable, separately denominated thesis evidence."""
import csv,hashlib,json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
sources={}; rows=[]; figure_sources=[]
def source(key,relative):
    matches=sorted(R.parent.glob('SIM-VT-'+key+'_*'))
    assert len(matches)==1,(key,matches)
    d=matches[0];p=d/relative
    manifest=dict(((line[68:] if line[66:].startswith('./') else line[66:]),line[:64]) for line in (d/'SHA256SUMS').read_text(encoding='utf-8-sig').splitlines() if len(line)>65)
    h=hashlib.sha256(p.read_bytes()).hexdigest()
    assert manifest[relative]==h,(key,relative)
    sources[d.name+'/'+relative]=h
    return p
def js(k,p):return json.loads(source(k,p).read_text(encoding='utf-8-sig'))
def tab(k,p):
    with source(k,p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def csvout(p,data):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
def add(topic,key,denom,groups,baseline,result,failure,scope):
    rows.append(dict(topic=topic,study=key,denominator=denom,physical_groups=groups,baseline=baseline,result=result,failure=failure,scope=scope))
scores=tab('QUALITY-02','evaluation/policy_summary.csv')
pol={z['policy']:z for z in scores if z['trial']=='all' and z['method']=='V1' and z['scope']=='all_regular'}
q0,age,q1=map(pol.get,('Q0','Q-age','Q1'))
ov=next(x for x in tab('QUALITY-02','evaluation/contact_overlap_summary.csv') if (x['trial'],x['method'],x['policy'],x['scope'])==('view_contact_01','V1','Q1','gate_scored_contact_acquired_nonzero_overlap'))
add('区域覆盖选择性拒识','QUALITY-02',f"{q1['scored_exposures']} 个常规曝光，{q1['usable_exposures']} 个符合 IoU≥0.50",3,f"Q0 错收 {q0['false_accept']}，Q-age 误拒 {age['false_reject']}",f"Q1 错收 {q1['false_accept']}、误拒 {q1['false_reject']}，保留 {q1['usable_accepted']} 个合格曝光", 'view_clip_01 的裁切重显暴露了区域内部一致性的局限','已见开发组；V1 与 V2 共用曝光')
add('接触阶段跟踪的可观测性','QUALITY-02',f"{ov['unique_regular_exposures']} 个接触曝光、{ov['unique_tactile_samples']} 份非零抽象触觉",1,'仅按旧锚点年龄门时，接触期保留 0/27',f"Q1 有效跟踪与非零触觉重叠 {float(ov['longest_contiguous_s']):.3f} s",'该段独立接触检测锚点不足','view_contact_01 的因果回放，取自以上三组中的一组')
diag=js('DETECTOR-DIAG-01','results/diagnostic_readback.json')
add('冻结检测器的观察条件','DETECTOR-DIAG-01',f"{diag['frames']} 个指定原曝光；其中接触 {diag['contact_exposures']}",diag['physical_sources'],'原固定置信度与实例掩码规则',f"{diag['low_confidence_frames']} 帧止于置信度筛选；f1391 匹配候选最高分 {diag['target_match_max_f1391']:.3g}",'RGB-D 仍有采样时也可缺少合格语义锚点','封存曝光离线推理；其他未查帧的前阈值原因未知')
reg=js('REGION-RECOVERY-01','results/coobservation_summary.json')
off={z['arm']:z for z in reg if z['method']=='V1' and z['gate']=='Q2'}
add('RGB-D 区域恢复的同帧对照','REGION-RECOVERY-01',f"{off['M3']['contact_exposures']} 个接触曝光",1,f"M0 合格 {off['M0']['qualified_visual_tactile_exposure_count']}",f"M3 合格 {off['M3']['qualified_visual_tactile_exposure_count']}；连续 {off['M3']['longest_qualified_contiguous_s']:.3f} s",'低质量旧预测与无合法输入时仍须拒用','CONTACT-COOBS 源的同帧回放，无新增初始化')
co=js('CONTACT-COOBS-01','results/contact_full_archive_readback.json')
add('原在线接触基线','CONTACT-COOBS-01',f"{co['formal_exposures']} 个曝光；接触曝光 {co['contact_sampled_exposures']}",1,'原跟踪及质量门',f"V1 合格接触曝光 {co['methods']['V1']['verified_contact_sampled_exposures']}",'有图像和触觉但同帧质量资格不足','与 M3-ONLINE 共享起点及相同反馈序列')
recovered=[]
for key in ('M3-ONLINE-01','M3-INDEP-01','M3-REAPPEAR-01'):
    j=js(key,'results/coobs/coobservation_summary.json');v=j['per_method_visual']['V1']; kval=j['per_method']['V1']['M3']['qualified_coobs']
    recovered.append(dict(study=key,contact_exposures=j['contact_sampled_exposures'],formal_exposures=j['formal_exposures'],
        median_m0=v['contact_iou_m0']['p50'],median_m3=v['contact_iou_m3']['p50'],qualified=kval['unique_contact_sampled_exposures'],
        paired_tactile=kval['unique_tactile_samples'],continuous_s=kval['longest_continuous_s'],all_nonzero=j['tactile_nonzero_delivered']))
    z=recovered[-1]
    add('实际交付与接触共观测',key,f"{z['formal_exposures']} 个曝光；接触 {z['contact_exposures']} 帧",1,
        f"接触候选 M0 的 IoU 中位数 {z['median_m0']:.4f}",f"M3 中位数 {z['median_m3']:.4f}；合格曝光 {z['qualified']}，配对非零触觉 {z['paired_tactile']}，连续 {z['continuous_s']:.3f} s",
        '末端 13 个候选均被 Q2 记为 UNKNOWN' if key=='M3-REAPPEAR-01' else '合格范围限本初始化和已采样接触阶段',
        {'M3-ONLINE-01':'沿用 CONTACT-COOBS 起始源组','M3-INDEP-01':'新增独立初始化，同一 carton 代理','M3-REAPPEAR-01':'新增独立初始化，同一 carton 代理'}[key])
re=js('M3-REAPPEAR-01','results/reappearance/summary.json')
add('完全出画和重新入画','M3-REAPPEAR-01',f"{re['full_out_exposures']} 个完全出画曝光；1 个连续出画事件",1,'完全出画时要求拒识',
    f"错发可用掩码 {re['full_out_wrong_available_exposures']}；f{re['first_reentry']['frame_id']} 重新入画，f{re['first_new_anchor_after_reentry']['frame_id']} 新锚，f{re['first_qualified_m3_after_first_new_anchor']['frame_id']} 首帧恢复",
    '首次重新入画与成功检测之间存在延迟','与上一行同组；一次重显事件')
poses=tab('ROBUST-04A','results/七状态碰撞与观察几何.csv');c=js('ROBUST-04A','certificate_binding/coverage.json')
exp=js('OBSPOSE-03','results/physical_exposure_readback.json')
obs=[p for p in poses if p['state'] in ('A_N','W_N','B_N')]
add('A/W/B 规划与成像几何','ROBUST-04A / OBSPOSE-03','7 个静态查询状态；A/W/B 三个名义端点',0,'固定腕部相机和同一 carton 几何','名义完整投影入画率 '+ ' / '.join(f"{float(p['projected_in_frame_fraction'])*100:.4f}%" for p in obs),
    f"OBSPOSE-03 前序历史运动被 {exp['formal_reason']} 截止，正式曝光 {exp['formal_exposures']}",'方法 B 动态源组为 0；历史 OBSPOSE 轨迹是另一条路径')
add('连续鲁棒几何证书','ROBUST-02 / ROBUST-04A','37,617 行参考与连续区间证明；1 组历史误差依据',0,'固定名义手指',
    f"全场环境下界 {c['fixed_finger_box_mm']['world']:.6f} mm；源小双指盒条件下 {c['conditioned_box_mm']['world']:.6f} mm",
    f"旧轨迹 {c['raw_trace_exceedances'][-1]['outside_source_box']:,}/{c['raw_trace_exceedances'][-1]['old_formal_integrations']:,} 步超过小双指盒",
    '方法 B 无新的物理执行；数值为几何下界')
sup=json.loads((R/'tests/archival_replay/summary.json').read_text());syn=json.loads((R/'tests/cases.json').read_text())
add('仅记录动态安全监督器','ROBUST-05',f"{sum(x['rows'] for x in sup):,} 个历史边界；{len(syn)} 个原合成场景",len({x['group'] for x in sup}),
    '独立检查请求、接收、八轴锁存、速度驻留及后续漂移',f"历史回放授权 {sum(x['grants'] for x in sup)} 次；另检验缺失路径索引、驻留反馈断档和八轴身份缺失",
    '生产八轴停稳链和近障碍制动预算缺证','离线软件和历史回放，零新增运动')
csvout(R/'thesis_summary/第一阶段实验台账.csv',rows)
csvout(R/'figures/numerical_sources/historical_visual_quality.csv',recovered)
for key in ('QUALITY-02','REGION-RECOVERY-01','M3-ONLINE-01','M3-INDEP-01','M3-REAPPEAR-01','ROBUST-02','ROBUST-04A'):
    d=next(R.parent.glob('SIM-VT-'+key+'_*'))
    for png in sorted((d/'figures/thesis_png').glob('*.png')):
        verified=source(key,png.relative_to(d).as_posix())
        pdf=d/'figures/thesis_pdf'/(png.stem+'.pdf')
        if pdf.exists():source(key,pdf.relative_to(d).as_posix())
        manifest=d/'figures/figure_manifest.json'
        if manifest.exists():source(key,manifest.relative_to(d).as_posix())
        figure_sources.append(dict(study=key,figure=png.stem,png=str(png),pdf=str(pdf) if pdf.exists() else '',sha256=hashlib.sha256(verified.read_bytes()).hexdigest(),original_manifest=str(manifest) if manifest.exists() else '',origin='archived_original'))
csvout(R/'thesis_summary/历史论文图索引.csv',figure_sources)
csvout(R/'thesis_summary/上游文件核验.csv',[dict(relative_to_versions=k,sha256=v) for k,v in sorted(sources.items())])
header='# 第一阶段论文证据与实验完成度\n\n同一物理过程中的曝光、触觉样本和决策分别计数。V1/V2 共享曝光。表中源组数在每一研究问题内计数，各行之间有重叠。\n\n'
table='| 研究问题 | 来源及分母 | 对照和结果 | 失败或外推边界 |\n|---|---|---|---|\n'
for x in rows:
    table+=f"| {x['topic']} | {x['study']}，{x['denominator']}（本研究问题源组 {x['physical_groups']}） | {x['baseline']}。{x['result']} | {x['failure']}。{x['scope']} |\n"
tail='\n## 尚待补证\n\n常规接触和重新入画分别有可审查的在线成功与失败案例。多物体泛化、预注册的独立泛化检验、真实电子皮肤与视觉融合收益都缺少相应证据。方法 B 目前完成观察几何、冻结路径及离线检验，实际动态误差、八轴制动距离和实际 A/B 正式曝光仍待测。\n\n第二阶段可并行准备独立初始化与物体实例登记、按完整源组划分数据、因果图像和触觉 ID 对账、冻结质量门负对照，以及仿真八轴停止事件字段和离线回放。正式 M0–M6 保持 HOLD。\n\n逐项分母与限度见 thesis_summary/第一阶段实验台账.csv，旧图和文件哈希见同目录索引。'
grades='\n## 按研究问题判断完成度\n\n| 研究问题 | 当前能支持的结论 | 尚缺的验证 |\n|---|---|---|\n| 视觉可见性、出画与重入画 | 已观测一次完整出画、回到视场、新锚点及后续 M3 恢复 | 未见物理源组中的恢复率和时间分布 |\n| M3 掩码恢复和 Q1/Q2 | 相同曝光的基线、质量门拒用和坏例可对账 | 更多初始位姿和物体，冻结门限后的独立检验 |\n| 视触觉时序接口 | 两次条件下记录到接触曝光与有效非零抽象触觉，重入画轨迹末段保留失败记录 | 多源公平划分、失效工况覆盖和实物视触觉对齐 |\n| A/W/B 观察规划及端点几何 | 冻结构型、静态 FCL 和条件连续证书可复核 | 各端点实际曝光、带跟踪误差的动态余量 |\n| 动态监督与停止 | 轨迹误差、夹指停闭证据和监督器软件回放已完成 | 运动中八轴同时冻结、远障碍台架制动包络、独立反馈复核 |\n'
(R/'reports/第一阶段论文证据与实验完成度.md').write_text(header+table+grades+tail,encoding='utf-8')
print(len(rows),len(figure_sources),len(sources))
