"""Publish the scored result with denominators and clock/range definitions."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    p=ROOT/'prefix_final_audit';r=read(p/'final_coverage.json');sub=rows(p/'986_subcases.csv')
    finite=read(p/'A_R32_finite.json');w=read(p/'owner_receipt.json');big=read(p/'finite_geometry_preview.json')
    inend=[z['at_original_hold_end_in']=='True' for z in sub]
    maxv=lambda k:max(float(z[k]) for z in sub)
    ratio=lambda k,n:str(k)+'/'+str(n)
    table=[]
    for lab,key in [('请求前缀','prefixes'),('是否有一行参考已在途','branches'),('再区分是否已有一个原生边界在途','subcases')]:
        a=r[key];n=a['cases']
        table.append(f"| {lab} | {n} | {ratio(a['at_freeze_in'],n)} | {ratio(a['in_original_hold'],n)} | {ratio(a['finite_hold'],n)} | {ratio(a['complete'],n)} |")
    pth=ROOT/'reports/P4_247前缀与493停止时序复核.md'
    with pth.open('x') as f:
        f.write(f"""# 247 个 STOP 请求前缀的终端核验

**候选 {r['terminal_candidate']} 能在每一种封存停止时序中进入并保持 0.200 s。原生任意时长不变性仍为 UNKNOWN，首次积分保持 BLOCKED。** 复算从原 247 行单轴路径的真实封存数学状态出发。八路状态含六轴、两条独立滑轨，保留了求解器 warmstart。原八路 STOP 所有者逐事件执行 986 次，输出逐行与封存回执相同。所有模拟时序来自 2 ms 数学边，软件回放未测量物理停止或 Linux 最坏墙钟时间。[所有者回读](../prefix_final_audit/owner_receipt.json) · [冻结图与来源摘要](../prefix_final_audit/final_coverage.json)

| 计数单位 | 总数 | 冻结时全部入集 | 原 HOLD 全部在集内 | 延长后有一段合格 HOLD | 严格全域停止资格 |
|---|---:|---:|---:|---:|---:|
""")
        f.write('\n'.join(table)+'\n\n')
        f.write(f"""每个前缀覆盖所有允许的时序。最后一个参考行没有下一行可在途，因此一共有 493 个参考时序，各有两个原生在途情况。聚合一格要求其下所有情况通过。仅按最后接受的参考行及零原生在途计数，冻结时有 **{r['final_reference_rows_at_freeze_inside']}/247** 行在新集合内。在原 0.202–0.402 s 保持窗内，满足全窗入集的为 {finite['original_0p202_to_0p402_entire_candidate_branches']}/493 个参考时序，到原保持终点入集的为 {finite['original_end_in_candidate_branches']}/493。扩大观察记录至边界 447，最晚冻结后 {r['subcases']['latest_entry_s']:.3f} s 入集，最晚 {r['subcases']['latest_terminal_hold_end_s']:.3f} s 完成同时满足驻留、原锚定漂移和候选包含的连续 0.200 s 保持。原半径 A 的独立比较结果为 {big['at_freeze_original']}/247 个参考行在冻结时入集。所有计数来自同一条数学参考及其分支。[逐前缀索引](../prefix_final_audit/247_prefixes.csv) · [逐参考时序](../prefix_final_audit/493_branches.csv) · [逐在途情况](../prefix_final_audit/986_subcases.csv)

原所有者的 ALL_SETTLED 在冻结后 0.200 s 驻留完成时出现。下一个 2 ms 边界进入 HOLD，正式有限保持至少再查 0.200 s。上述时刻是从对应冻结边界起算。候选较小时允许继续读取先前已封存的附加数学边，同时核验最初 ALL_SETTLED 位置锚定的漂移和连续速度条件，不能重置该锚点。证书中 whole-set 完成只在有限窗及原生全域不变性同时通过时为真。[实际来源事件](../prefix_final_audit/owner_events.csv) · [区间驻留与保持计算](../prefix_final_audit/boundary_criteria.py)

在原有限 HOLD 全程，六轴最大位移外包跨度为 {maxv('max_hold_arm_drift_rad')*1e3:.6f} mrad，指轨最大跨度为 {maxv('max_hold_finger_drift_m')*1e6:.6f} µm。冻结至原 HOLD 结束的八路峰值上界分别为臂 {maxv('peak_arm_rad_s'):.8g} rad/s、指轨 {maxv('peak_finger_m_s')*1e6:.6f} µm/s、双指共模 {maxv('peak_common_m_s')*1e6:.6f} µm/s、差模 {maxv('peak_differential_m_s')*1e6:.6f} µm/s。所有相关数学状态的位置区间都位于封存 85 对几何证书域，域内净距保守下界 {float(sub[0]['minimum_static_domain_clearance_lower_m'])*1e3:.6f} mm。没有把每个时刻标为新 FCL 查询。[独立小集合核查](../prefix_final_audit/A_R32_finite.json)

原生有限 Newton、线性求解和浮点分支尚有全域传递缺口。有限观察窗和理想实数模型包含结果可供后续证明复算，当前十项台架身份的读回与 P5 软件看门狗均不能启动积分。首次运动范围仍为空，本轮无物理试次。[原生包含证据](../nonlinear_invariance/native_inclusion.json) · [单轴台架检查](P4P6_单轴台架零运动预检.md)
""")
if __name__=='__main__':main()
