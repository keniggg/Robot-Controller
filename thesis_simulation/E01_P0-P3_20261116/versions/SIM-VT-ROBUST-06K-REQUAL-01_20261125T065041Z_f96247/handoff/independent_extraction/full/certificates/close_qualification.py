"""Close discrete mathematical qualification within its frozen model, runtime and STOP fiber."""
import ast,csv,hashlib,json,math,sys
from fractions import Fraction as Q
from pathlib import Path
import numpy as np
from bind_terminal import O,ROOT,PRIMARY,read,put,sha,STAGES
PARENTS={
 'F':'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f',
 'E':'SIM-VT-ROBUST-06E_20261124T065303Z_32d678',
 'H':'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06',
 'I':'SIM-VT-ROBUST-06I_20261124T124347Z_aadca7'}
def rows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def csvsave(p,r):
    with p.open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(r[0]));w.writeheader();w.writerows(r)
def checked_parent(label,rel,out,idx):
    root=ROOT.parent/PARENTS[label]
    path=root/rel;d=sha(path)
    assert any(line.split(None,1)[0]==d and line.split(None,1)[-1].lstrip('* ')==rel for line in (root/'SHA256SUMS').read_text().splitlines())
    copy=out/(label+'_'+path.name);copy.write_bytes(path.read_bytes())
    idx.append(dict(path=str(path),sha256=d,parent_manifest_sha256=sha(root/'SHA256SUMS'),local=copy.relative_to(ROOT).as_posix()))
    return copy
def main():
    folder=O/'operational_binding';folder.mkdir(exist_ok=False)
    sources=[]
    ldl_source=checked_parent('F','terminal_invariance/rebuild_domain.py',folder,sources)
    old_bounds=rows(checked_parent('F','terminal_invariance/domain_limits.csv',folder,sources))
    bands=rows(checked_parent('E','terminal_candidates/unresolved_8_strips.csv',folder,sources))
    watch=checked_parent('F','watchdog/receipt.json',folder,sources)
    release=checked_parent('H','release_candidate/RELEASE_CANDIDATE_MANIFEST.json',folder,sources)
    trust=checked_parent('I','off_guest_witness/deployment_status.json',folder,sources)
    post=checked_parent('H','independent_observer/verify.py',folder,sources)
    put(folder/'sources.json',sources)
    # Reuse just the named exact arithmetic procedures; the old module has archived absolute I/O outside these functions.
    mod=ast.parse(ldl_source.read_text());primitives=[n for n in mod.body if isinstance(n,ast.FunctionDef) and n.name in ('bounds','ldl_solve')]
    assert len(primitives)==2
    ns={'Q':Q,'np':np,'math':math};exec(compile(ast.Module(body=primitives,type_ignores=[]),str(ldl_source),'exec'),ns)
    term=read(O/'inputs/F/terminal_invariance/strip5_full_domain.json')
    state=read(PRIMARY/'equilibrium.json');shape=np.load(O/'inputs/E/terminal_candidates/shapes.npz',allow_pickle=False)
    assert np.array_equal(np.array(term['P']),shape['A_P']) and np.array_equal(term['W'],shape['A_W'])
    refs=np.load(O/'inputs/E/bench_single_axis/bench_path.npz',allow_pickle=False)['ref']
    assert np.array_equal(refs,term['frozen_references']) and len(refs)==247
    policy=read(O/'inputs/D/settling_criteria/policy.json')
    dom=read(O/'geometry/local_geometry.json');c=term['center_template'];D=term['scale_D'];P=[[Q(x) for x in row] for row in term['P']]
    assert np.array_equal(c[:8],state['q8']) and np.array_equal(c[8:16],state['dq8']) and np.array_equal(c[16:],state['qacc_warmstart'])
    calculated=[]
    def channel(name,ix,weights,limits,span=None):
        a=[Q(0)]*24
        for j,w in zip(ix,weights):a[j]=Q(D[j])*Q(w)
        sq,piv=ns['ldl_solve'](P,a);sq/=1024
        centers=[sum(Q(r[0] if j==0 else c[j])*Q(w) for j,w in zip(ix,weights)) for r in refs]
        lo=ns['bounds'](min(centers),sq)[0];hi=ns['bounds'](max(centers),sq)[1]
        width=ns['bounds'](Q(0),4*sq)[1]
        assert lo>=limits[0] and hi<=limits[1] and (span is None or width<=span)
        calculated.append(dict(channel=name,lower=lo,upper=hi,same_row_width=width,all_247_rows_pass=True))
        return sq,centers[0]
    for i in range(8):
        channel('q'+str(i+1),[i],[1],(dom['lower'][i],dom['upper'][i]),policy['maximum_drift_by_axis'][i]);lim=(policy['arm_speed_rad_s']+policy['finger_speed_m_s'])[i]
        channel('v'+str(i+1),[8+i],[1],(-lim,lim))
    for name,ix,w,k in [('finger position sum',[6,7],[1,1],'coupling_residual_m'),('finger common velocity',[14,15],[.5,.5],'common_speed_m_s'),('finger differential velocity',[14,15],[-.5,.5],'differential_speed_m_s'),('finger relative velocity',[14,15],[-1,1],'relative_slider_speed_m_s')]:
        sq,center=channel(name,ix,w,(-policy[k],policy[k]))
        if k=='coupling_residual_m':
            partition=[]
            for band in bands:
                lo=Q(float(band['lower_m']));hi=Q(float(band['upper_m']))
                disjoint=(hi<center and (center-hi)**2>sq) or (lo>center and (lo-center)**2>sq)
                partition.append(dict(strip=int(band['strip']),lower_m=float(lo),upper_m=float(hi),disjoint=disjoint))
            assert [r['strip'] for r in partition if not r['disjoint']]==[5]
            assert Q(partition[5]['lower_m'])<=center<=Q(partition[5]['upper_m'])
            csvsave(folder/'strips.csv',partition)
    for old,new in zip(old_bounds,calculated):
        assert old['channel']==new['channel'] and [float(old[k]) for k in ('minimum','maximum','width_within_frozen_row')]==[new[x] for x in ('lower','upper','same_row_width')]
    assert len(calculated)==20;csvsave(folder/'terminal_limits.csv',calculated)
    capture=ROOT/'qualification/operator_got'
    file=capture/'calls.jsonl'
    events=[x for x in (json.loads(l) for l in file.read_bytes().splitlines()) if x['kind']=='sdk_got_before_model_release'];assert len(events)==1
    ident=read(O/'bound_math/model_operator_identity.json');got=events[0]['entries'];runtime=read(capture/'runtime_hashes.json');fp=read(capture/'native_runtime.json')['fp']
    native=read(capture/'STATIC_QUALIFICATION.json')
    assert native['model_sha256']==ident['model_sha256'] and native['state_sha256']==sha(PRIMARY/'state_before.bin') and native['restoration_exact'] and native['real_counts'].get('mj_step',0)==0
    assert set(got)=={'cos','sin'} and ident['sdk_sha256'] in runtime.values()
    for name,item in got.items():
        req=ident['abi_relocations'][name];lib=Path(item['actual_library']).resolve()
        assert runtime[str(lib)]==req['libm_sha256'] and item['sdk_got_offset']==req['sdk_elf_relocation'] and item['libm_image_offset']==req['live_IFUNC_offset']
        assert fp[name]['offset']==item['libm_image_offset']
    assert fp['fegetround']==0 and not fp['mxcsr']&((3<<13)|(1<<15)|(1<<6)) and not fp['x87_control']&(3<<10)
    put(folder/'actual_abi.json',dict(events_sha256=sha(file),model_sha256=native['model_sha256'],runtime_hashes_sha256=sha(capture/'runtime_hashes.json'),cpu_contract='pinned IFUNC offsets/libm code with FE_TONEAREST and FTZ/DAZ off',got=got,fp=fp))
    q=read(O/'reader_results/summary.json');assert len(q)==4 and all(v['status']=='PINNED_EVIDENCE_CONSISTENT' and v['fixture'] is False for v in q.values())
    receipts=O/'reader_results';digest=sha(ROOT/'MODEL_EVIDENCE_math.json')
    final_rows=read(receipts/'inflight_986'/digest/'computed_rows.json')
    archived=rows(O/'finite/986_inflight.csv')
    for new,ref in zip(final_rows,archived):
        assert all(int(new[k])==int(ref[k]) for k in ['prefix','branch','last_reference_row','offset','entry','terminal_end'])
        assert new['terminal_drift_by_axis']==json.loads(ref['terminal_drift_by_axis'])
    assert len(final_rows)==len(archived)==986
    finite=read(O/'finite/numeric_receipt.json')
    td=read(O/'terminal/numeric_receipt.json')
    assert td['root_successor_upper']<1/32 and dom['unresolved']==0
    cols=rows(O/'inputs/J/certificate_rebinding_matrix.csv')
    treatment=[
    ('PASS','新MJB重构2222项Taylor序列化数据，63个节点的41个输出逐位复现。原生舍入预算据同SDK、libm、实际GOT和约束等价迁移。','certificates/terminal/numeric_receipt.json'),
    ('PASS','第5条带完整二叉划分32叶，其他7条按精确投影判空。','certificates/operational_binding/strips.csv'),
    ('PASS','按原生有限状态图逐前缀复算，247项全。','certificates/finite/247_prefix.csv'),
    ('PASS','冻结行 / 下一行及最后一行合并，493种原时序关联。','certificates/finite/493_timing.csv'),
    ('PASS','独立检查986行、494个不同末行与偏移组合；旧离散状态/包络在同一算子与输入下迁移。','certificates/finite/986_inflight.csv'),
    ('PASS','新MJB几何及实际变换参与85个成对方向投影和保守位移界计算。','certificates/geometry/local_geometry.json'),
    ('PASS','新模型加载后108项读回逐位一致。','qualification/primary/STATIC_QUALIFICATION.json'),
    ('PASS','冻结双指软等式，位置和共模、差模速度诊断随247条固定参考纤维复核。','certificates/operational_binding/terminal_limits.csv'),
    ('PASS_STATIC','247行八路参数与同状态0行控制参考绑定；物理计数0。','checks/control_record/receipt.json'),
    ('PASS_SOFTWARE','唯一写入者、锁存、过期双生产者和崩溃重启闭锁在零运动接口验收。','checks/control_record/receipt.json'),
    ('REUSABLE_PROTOCOL_ONLY','06F历史看门狗协议可复用。正式动态台架监控、实际超时或制动未运行。','certificates/operational_binding/F_receipt.json'),
    ('INVALID_UNDER_NEW_IDENTITY','旧正预算发布与票据无本次动态执行资格。','certificates/operational_binding/H_RELEASE_CANDIDATE_MANIFEST.json'),
    ('INVALID_UNDER_NEW_IDENTITY','旧生产根与机外见证未绑定。新项目研究授权仅覆盖这次离线构建。','certificates/operational_binding/I_deployment_status.json'),
    ('NOT_STARTED','尚无主状态首步。静态场景复核不能提供首步后证据，原审计框架可供后续身份绑定。','certificates/operational_binding/H_verify.py')]
    assert len(cols)==len(treatment)==14
    result=[]
    for r,(status,how,evidence) in zip(cols,treatment):
        result.append(dict(item_id=r['编号'],subject=r['审查对象'],historical_classification=r['classification'],current_status=status,method_or_limit=how,receipt=evidence,receipt_sha256=sha(ROOT/evidence)))
    csvsave(O/'certificate_requalification_matrix.csv',result)
    put(O/'qualification_matrix.json',dict(status='PASS_STATIC_MATH_WITH_FROZEN_ASSUMPTIONS',mjb_sha256=ident['model_sha256'],scope='A_R/32 + fixed STOP fiber, eight-axis local bench only; no actual dynamic stopping or new actuator permission',actual_new_physical_rollouts=0,actual_math_reader_stages=list(q),oracle_input_values=ident['taylor_reconstruction']['serialized_values'],terminal_nodes=63,terminal_leaves=32,empty_strips=7,terminal_root_successor_P_upper=td['root_successor_upper'],fixed_reference_vectors=len(refs),distinct_reference_vectors=term['distinct_reference_vectors'],full_range_pairs=len(dom['pair_lower_m']),minimum_local_distance_m=dom['minimum_m'],finite_counts=finite['counts'],finite_graph_vertices=finite['vertices'],latest_entry_ns=finite['last_entry_ns'],latest_hold_end_ns=finite['last_hold_end_ns'],native_abi_receipt_sha256=sha(folder/'actual_abi.json'),old_protocol_rows=len(result),matrix_sha256=sha(O/'certificate_requalification_matrix.csv'),validations_sha256=sha(O/'reader_results/summary.json'),limits='No proof for new disturbances, different initial state, timing, kernel, references, contact mode or entry point. Model requalification gives no executable production grant.'))
if __name__=='__main__':main()
