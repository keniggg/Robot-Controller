"""Publish exact copies of read-only static receipts and summarize the supported per-pair fields."""
import csv,shutil,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fcl_inputs import *
def copy_checked(p,q):
    assert not q.exists()
    shutil.copyfile(p,q);assert sha(p)==sha(q)
def publish():
    native=D/'source_fcl';archive=native/'isolated';iso=read(archive/'isolation_result.json');summary=read(archive/'query_summary.json')
    assert iso['passed'] and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts']
    rows=[];files={}
    for pose,cond in [('source','actual')]+[(p,mode) for p in LEG for mode in ('N','S')]:
        role=pose+'_'+cond;src=archive/(role+'_receipt.json')
        if not src.exists():continue
        dst=native if pose=='source' else D/('pose_'+pose)
        rr=dst/('fcl_'+cond+'.json');cc=dst/('fcl_'+cond+'_pairs.csv')
        copy_checked(src,rr);copy_checked(archive/(role+'_pairs.csv'),cc);r=read(rr)
        assert sha(cc)==r['pair_evidence_sha256'];fs=r['request']
        rows.append(dict(role=role,pose=pose,condition=cond,row_index=fs['index'],time_s=fs['native_elapsed_s'],q8_sha256=fs['q8_sha256_le'],
          left_m=r['readback'][6],right_m=r['readback'][7],readback_exact=r['exact_q8_readback'],
          status=r['status'],joint_bounds_ok=r['bounds'],collision=r['collision'],contact_pair_count=len(r['contacts']),
          world_min_m=r['minimum_world']['m'],world_min_pair=' / '.join([r['minimum_world']['a'],r['minimum_world']['b']]),
          self_min_m=r['minimum_self']['m'],self_min_pair=' / '.join([r['minimum_self']['a'],r['minimum_self']['b']]),
          enumerated_pairs=r['possible_pairs'],unexcluded_pairs=r['eligible_pairs'],numeric_distances=r['individual_distances_returned'],**r['named_distance_m']))
        files[role]={'query':ref(rr),'all_pairs':ref(cc)}
    assert len(rows)==summary['requested_rows']
    csvpath=native/'all_seven_rows.csv'
    with csvpath.open('x') as fp:
        w=csv.DictWriter(fp,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    delta=[]
    for pose in LEG:
        rs=[r for r in rows if r['pose']==pose]
        if len(rs)!=2:continue
        n,s=rs
        entry={'pose':pose,'reference_row':n['row_index'],'N_world_pair':n['world_min_pair'],'S_world_pair':s['world_min_pair'],
               'N_collision':n['collision'],'S_collision':s['collision'],'left_signed_change_um':(s['left_m']-n['left_m'])*1e6,'right_signed_change_um':(s['right_m']-n['right_m'])*1e6}
        for key in ['world_min_m','self_min_m','Link7_carton','Link7_table','Link8_carton','Link8_table']:
            entry[key+'_S_minus_N_um']=(s[key]-n[key])*1e6
        delta.append(entry)
    diffpath=D/'finger_comparison/fcl_S_minus_N.csv'
    if delta:
        with diffpath.open('x') as fp:
            w=csv.DictWriter(fp,fieldnames=delta[0]);w.writeheader();w.writerows(delta)
    dump(native/'fcl_results.json',dict(summary=summary,source_receipt=ref(D/'restored_state/restore_receipt.json'),
           isolation=ref(archive/'isolation_result.json'),requests=ref(archive/'actual_input_rows.json'),native_metadata_source=ref(archive/'source_metadata.json'),
           six_state_metadata=ref(archive/'six_poses_metadata.json') if len(rows)>1 else None,individuals=files,table=ref(csvpath),
           finger_contrast=ref(diffpath) if delta else None,baseline_manifest=ref(native/'frozen_inputs.json')))
    t=['# 源起点与 A、W、B 的八轴原生静态 FCL 核验','',
       '源状态取本版恢复回执的八个独立实测值。A、W、B 六轴来自冻结方法 B 的同一条轨迹。N 使用该行名义双指，S 使用本轮恢复的同一对实测双指。S 描述在冻结六轴位置下替换双指坐标的静态条件，无法证明机械臂实际到达了这些构型。','',
       '|构型|冻结行|世界最小间隙 mm|最近世界几何对|自碰最小间隙 mm|接触对数|限位|','|---|---:|---:|---|---:|---:|---|']
    for r in rows:
        idx='源第 128 步' if r['row_index'] is None else str(r['row_index'])
        t.append(f"|{r['role']}|{idx}|{r['world_min_m']*1000:.6f}|{r['world_min_pair']}|{r['self_min_m']*1000:.6f}|{r['contact_pair_count']}|{'通过' if r['joint_bounds_ok'] else '阻断'}|")
    t.extend(['','## 覆盖与有效范围','',
      f"每行从具有碰撞几何的 10 个机器人链接和 3 个冻结场景对象列出 45 个自身候选对、30 个机器人–场景候选对。按原 ACM 有 {rows[0]['unexcluded_pairs']} 对进入全场判定；允许对与实际接触各自列在逐对 CSV。宽相位可跳过明确分离的几何，候选清单不表示程序逐对执行了窄相距离计算。原只读接口同时给出世界/自碰最近对、两指对 carton/有限工作台四个指定对的实际距离。两指对固定安装板也进入全场检查，其单对正距只在成为最近对时可由接口取得。位于正间隙状态的其他对可引用所属域的原生全局最小值作下界。世界物体彼此的接触属于独立的物理支撑核验。",'',
      '各次查询在内存重建同一冻结三物体与原 SRDF ACM。与源归档逐项核对 ACM、模型与场景身份，仅原固定装配对 base_link–observed_support 在内存被允许。原接口不签发安装合同，未建立新契约、执行轨迹或连接硬件。','',
      f"新提交 {summary['requested_rows']} 行指定八轴状态，使用 {summary.get('native_process_calls',1)} 个顺序原生调用；每个调用内部会对同一固定源起点做一次预置有效性检查。查询逐行保留完整八轴输入与 SHA-256、真实读回、所有报告的接触、命名距离、原始 ACM 及世界对象。操作没有 MuJoCo 调用和控制写入。",'',
      '数据入口为 source_fcl/fcl_results.json、source_fcl/all_seven_rows.csv 和 finger_comparison/fcl_S_minus_N.csv。每个构型的 fcl_*_pairs.csv 均区分显式对距、全局最近对距及接口未提供的单对距离。'])
    (D/'reports/源起点与三个关键构型原生FCL核验.md').write_text('\n'.join(t)+'\n')
if __name__=='__main__':publish()

