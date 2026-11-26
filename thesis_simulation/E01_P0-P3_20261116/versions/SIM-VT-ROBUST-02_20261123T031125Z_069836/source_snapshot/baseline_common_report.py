"""Generate the shared-segment evidence table after independent tree verification."""
from pathlib import Path
import csv,json,numpy as np
from baseline_io import D,rd,save,writecsv
def main():
    base=D/'continuous_certificates/common_tighter';r=base/'isolated';rece=rd(r/'result.json');assert rd(base/'independent_verification.json')['passed']
    a=np.load(r/'strengthened_common.npz');ph=a['phase'];before=a['inherited_lower_m'];after=a['world_self_and_pairs_m'];ix=a['source_index'];target=rece['budget']['goal_m']
    rows=[]
    for stage in list(dict.fromkeys(ph.tolist()))+['ALL_INHERITED']:
        mask=np.ones(len(ph),bool) if stage=='ALL_INHERITED' else ph==stage
        ids=np.flatnonzero(mask);i=ids[int(np.argmin(after[ids,0]))];j=ids[int(np.argmin(after[ids,1]))]
        rows.append(dict(stage=stage,rows=len(ids),original_world_lower_mm=1000*before[ids,0].min(),new_world_lower_mm=1000*after[i,0],original_self_lower_mm=1000*before[ids,1].min(),new_self_lower_mm=1000*after[j,1],world_weakest_source_row=int(ix[i]),self_weakest_source_row=int(ix[j]),world_target_uncovered_rows_before=int(np.sum(before[ids,0]<target)),world_target_uncovered_rows_after=int(np.sum(after[ids,0]<target))))
    writecsv(base/'stage_summary.csv',rows)
    lead='固定目标已在全部继承时刻和六维误差盒中证得。' if rece['goal_proved_complete'] else '预算内仍有时刻的整盒下界未达到固定目标。完整继承段保留了更强或同等的已证下界。'
    s=['# 继承轨迹的误差盒连续下界','',lead,'', '| 段 | 行数 | 原世界下界 mm | 补强后世界下界 mm | 自碰下界 mm | 目标未证行数 |','| --- | ---: | ---: | ---: | ---: | ---: |']
    for a in rows:
        s.append('| %s | %d | %.7f | %.7f | %.7f | %d |'%(a['stage'],a['rows'],a['original_world_lower_mm'],a['new_world_lower_mm'],a['new_self_lower_mm'],a['world_target_uncovered_rows_after']))
    s+=['','实际补证范围包括 move_A 的 619 个原时刻与 hold_A 的 667 个恒定保持参考。每个受检查时刻包含原参考中心左右各 1 ms，按五次轨迹单调进度涵盖其闭区间。将原误差盒的 16 个互不重叠子盒与 10 段时间窗相交，以原模型的关节半径界估计该区域内的最大表面位移。每个新中心的静态世界距离扣除一次位移界，自碰扣除两倍，并保留 10 nm 数值项。','',
    '唯一只读原生 FCL 进程处理 %d 个新中心。最终分区有 %d 个终端单元，其中 %d 个单元仅证明低于目标的正下界。每个时间窗的误差–进度覆盖质量均为 1。独立读回逐个核对二分、八轴中心、原生距离与所得界。其余 %d 个继承时刻原证书按位保留。'%(rece['new_native_center_rows'],rece['terminal_cells'],rece['unresolved_goal_cells'],rece['unchanged_rows']),'',
    '此表只含原路径的公共前缀和 B 保持段。计算完整候选路径的世界和自碰下界，须分别与该候选新 A→B 段的证书取最小值。新中心均为静态查询；积分、曝光和执行器写入均为零。']
    (base/'继承路径补证.md').write_text('\n'.join(s)+'\n')
if __name__=='__main__':main()
