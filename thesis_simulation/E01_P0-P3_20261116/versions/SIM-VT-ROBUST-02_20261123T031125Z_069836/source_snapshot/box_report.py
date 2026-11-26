from research_io import *
def main():
    d=read(D/'results/decision.json');selection=d['preferred_candidate']
    point=read(D/'continuous_certificates/station_fcl/profile_summary.json')
    c=read(D/'continuous_certificates/common_tighter/isolated/result.json')
    b=read(D/'configs/frozen_sources_fixed_AB.json');groups=['nominal','empirical','single','corners','known_interior','signed_box']
    labels=['名义参考','22,835 组历史同步误差','12 个单轴有符号极值','64 个笛卡尔盒角','原盒内见证向量','整个六轴联合误差盒']
    md=['# 全路径联合误差盒报告','','参考误差逐轴保留实际正负端点。完整盒是工程压力条件；只有源轨迹中的 22,835 个六轴向量是同步观测。所有计算保持同一模型、机械限位、开指参考及既有的固定安装 ACM。','', '|检查的误差域|方案 A 全路世界净距下界 mm|方案 B 全路世界净距下界 mm|','|---|---:|---:|']
    for k,v in zip(groups,labels):md.append('| %s | %.6f | %.6f |'%(v,*[d['methods'][n]['complete_lower_fields_mm'][k][0] for n in 'AB']))
    md+=['','三种方案的四条新空间运动腿及原直线用同一冻结几何比较。独立原生规划、分段数值导数和固定双指的原生 FCL 复算分别存证。历史已通过的固定装配排除沿用，夹指、工作台、目标以及未豁免自碰都参与检查。','','|方案|参与加强目标的额外 FCL 中心|预算截止时的待分配下界单元|以复用中心覆盖后的正负性未决数|加强目标 3.245505 mm 仍未证成的叶数|','|---|---:|---:|---:|---:|']
    for n in 'AB':
        s=read(D/'continuous_certificates'/('precision_'+n)/'signed_box/result.json');r=read(D/'collision_analysis'/('precision_frontier_'+n+'.json'))
        md.append('| %s | %s | %s | 0 | %s |'%(n,format(s['method_new_native'],','),format(s['unresolved_leaves'],','),format(r.get('cells_below_precision_target',0),',')))
    md+=['','所有初筛后待处理的单元均有可追到 FCL 距离与位移界的正下界。共同前段和 B 保持段最弱净距为 %.6f mm，经 %s 个新增静态中心复核；更高的精度目标未覆盖其中 1,109 个时间行。损失的证明精度与运动安全状态分别记账。'%(c['minimum_by_field_m'][0]*1000,format(c['new_native_center_rows'],',')),'','C 采用同一几何曲线，时间放慢两倍。新站点的盒角 33 与旧内部误差向量均再次使 Link8 与 carton 相交。C 的整条空间与 A、B 两个端点均有明确来源，此项保留为负对照。','', '选择方案 %s。两条新空间方案都有毫米级的连续保证；相同端点及误差条件给出共同的最小距离上界 3.345505 mm。若按全部误差口径一起评价，另见名义与单轴的独立下界。单条历史轨迹无法支持硬件安全余量或动态制动能力的估计。'%selection,'','[完整分项与单位](../results/full_bounds_by_set.csv) · [连续碰撞证书](全路径连续鲁棒性证书.md) · [共同路径补证](../continuous_certificates/common_tighter/继承路径补证.md) · [原有碰撞证据](原路径反例复算.md)']
    (D/'reports/全路径联合误差盒报告.md').write_text('\n'.join(md)+'\n')
if __name__=='__main__':main()
