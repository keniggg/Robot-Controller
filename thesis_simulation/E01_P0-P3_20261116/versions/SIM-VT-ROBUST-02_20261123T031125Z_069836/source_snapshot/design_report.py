"""Render the research report from the frozen whole-reference and optical state receipts."""
import csv
from design_core import *
def main():
    paths=read(D/'candidate_paths/legs.json')['candidates'];vals=read(D/'results/design_validation.json')
    cert=read(D/'results/observation_waypoint_cover.json');jr=read(D/'configs/design_jerk.json')
    with (D/'results/design_observation_samples.csv').open() as f:vis=list(csv.DictReader(f))
    with (D/'candidate_paths/design_coarse_roster.csv').open() as f:co=list(csv.DictReader(f))
    txt="""# 三种路径设计与运动学比较

三条候选沿用冻结的 SMALL_CORRECTION、原 B、两指参考 −25/+25 mm 以及原沉降状态。整段运动用 2 ms 网格记录。命令参考的 0–31680 行逐字节保留源目录 path_SMALL_CORRECTION 的起始保持、衔接、经 VIA_PITCH 到 A 的运动与 A 保持。改动段从第 31681 行开始，B 保持 667 行的八轴参考也逐字节保留。三条候选均为离线轨迹，独立新物理源组数为 0。

## 空间设计与原生规划

A 在原转移中点的 Joint2、Joint3 添加抬升偏移，分别枚举 6 与 3 个取值。18 项均进入筛查。在选定的第 17 号（从 0 编号）构型，Joint2 增加 0.12 rad、Joint3 增加 0.05 rad，光心比原直线中点高 61.46 mm，两指最低顶点高 53.37 mm。A 的名义入画率为 71.928%，完整投影面积为原 A 的 39.446%，低于另为 B 冻结的 40% 观察要求。

B 的 1,033 个有限候选由固定种子及 9 个固定构型构成。观察点准入要求名义和已登记的 25 个同步误差均满足入画率至少 50%、完整投影面积至少为名义 A 的 40%、工作距离 80–220 mm，且处于原裁剪深度与关节限位内。667 项通过筛选，最多 12 项进入细评。B 选中第 996 号，其名义入画率 60.596%、完整面积比 40.771%、工作距离 191.776 mm。筛查用原安装相机 FK、carton 完整投影及实际碰撞网格，全程没有新图像。

A/B 的粗筛在每腿 7 个内部位置求两指对有限工作台和 carton 的四项分离下界，使用名义状态及旧碰撞所在的盒角。细评使用每腿 13 个含端点位置、64 个盒角、25 个同步误差和名义状态。在通过本方法约束的候选中比较最小下界，并使用内部区段及路径长度区分受同一端点限制的构型。完整清单在 candidate_paths/design_coarse_roster.csv 和 design_fine_roster.csv。上述网格仅用于设计候选；全场连续 FCL 证据另在 continuous_certificates 目录。

原 RRTConnect/IPTP 静态求解四段 A/B 直线，每段均返回两个规定端点。每段原生轨迹中间没有偏离设计直线的额外路径点。A 两腿稠密复核数 31、20，B 两腿为 33、29。原规划器继承封存的实测双指 −24.999546/+25.000444 mm，最终指定的固定八轴参考为 −25/+25 mm，其独立 FCL 结果单独记账。首个隔离器启动沿用了父版 SSD 输出根，写盘守卫拒绝；新版本沿用本轮正确绑定的隔离器再执行，源文件、无硬件/无网络边界与四份原始回执见 candidate_paths/native_waypoints。规划器及其固定场景所有者均保持原实现。

## 速度、加速度、jerk 与连续性

每一腿沿关节直线取 q(u)=q₀+Δq(10u³−15u⁴+6u⁵)，0≤u≤1。端点位置、速度、加速度连续，速度与加速度在每个新中间点归零。jerk 在每段内有界，在连接处允许有限跳变；完整左右极限留在 results/design_validation.json。原六轴速度上限为 0.08/0.08/0.04/0.04/0.08/0.04 rad/s，加速度上限均为 0.75 rad/s²。没有可溯源的原平台 jerk 硬上限。空间路径冻结后、三条完整定时数组生成前，额外登记从完整封存参考推导的六轴共同设计上限 2.730695 rad/s³，来源为原衔接段 Joint3。修改段的时长同时满足原生规划耗时、速度、加速度与本研究 jerk 限制。

|方案|A 到 B 时长 s|完整时长 s|完整行数|A 到 B 弧长 rad|最大速度 rad/s|最大加速度 rad/s²|最大 jerk rad/s³|
|---|---:|---:|---:|---:|---:|---:|---:|
"""
    for k,r in vals.items():
        txt+='|%s|%.3f|%.3f|%d|%.6f|%.6f|%.6f|%.6f|\n'%(k,r['transfer_duration_s'],r['whole_duration_s'],r['dense_readback_rows'],r['transfer_length_rad'],r['transfer_max_v'],r['transfer_max_a'],r['transfer_max_jerk'])
    txt+="""
后三列是改动段的全关节解析绝对峰值；完整分段六轴表在 results/design_analytic_limits.csv。三种完整轨迹都包含原衔接段的 2.730695 rad/s³ 峰值。按正反五点差分独立复核内部节点导数，并逐接点验证位置、速度与加速度。原生 B 第一腿计划需要 4.164287 s，按原生下界与 2 ms 网格取 4.166 s；其他新空间腿分别为 A 的 4.410+4.410 s、B 第二腿的 6.372 s。

C 保留原几何，A 至 B 用时从 8.820 s 增为 17.640 s。C 的每偶数相位样本逐字节复现原线的全部 4,410 个位置，解析速度、加速度、jerk 分别缩为 1/2、1/4、1/8。原反例第 33952 行精确映射到 C 第 36223 行。使用同一误差向量后几何身份仍相同。减速能改变研究参考的时间导数，实际跟踪误差是否随之变化需新的反馈，本轮没有该项物理证据。

## B 中间点的光学覆盖

|集合|合格数/分母|入画率范围 %|完整面积相对名义 A 范围 %|工作距离范围 mm|
|---|---:|---:|---:|---:|
"""
    labels={'nominal':'名义','pre_25':'预登记 25 个误差','corners_64':'原盒 64 角','synchronous_22835':'原同步误差'}
    for r in vis:
        if r['candidate']=='B':
            txt+='|%s|%s/%s|%.3f–%.3f|%.3f–%.3f|%.3f–%.3f|\n'%(labels[r['set_name']],r['passed'],r['n'],100*float(r['fov_min']),100*float(r['fov_max']),100*float(r['area_fraction_min']),100*float(r['area_fraction_max']),1000*float(r['range_min_m']),1000*float(r['range_max_m']))
    txt+='\n独立连续光学证书检查 %d 个节点，证成 %d 个叶盒，剩余未解叶盒 %d。冻结完整有符号盒上的入画比例下界为 %.5f%%，完整投影面积相对名义 A 的下界为 %.5f%%。这给出相机几何对观察条件的证据。实际色彩、深度、遮挡及语义检出仍需传感记录。有限集来自同一物理源；角点和相邻样本各自不增加独立试次数。\n'%(cert['tested_nodes'],cert['certified_leaves'],cert['unresolved_leaves'],100*cert['full_box_fov_lower'],100*cert['full_box_relative_area_lower'])
    txt+="\n复算顺序为 design_search.py、在本轮绑定的隔离根调用 design_native_r2.py、design_trajectories.py、design_validate.py 和 design_visibility.py。源索引为 results/design_sources.json，逐条路径、整数共享结点和各 trajectory.npz SHA-256 见 candidate_paths/legs.json。每个 NPZ 保存 ref、phase、t_s、v_ref、a_ref 和 jerk_ref。B 的连续观察证明及数值界见 results/observation_waypoint_cover.json。原始时序、搜索设置与离线复核均没有物理积分、控制写入、感知推理和硬件连接。\n"
    with (D/'reports/三种路径设计与运动学比较.md').open('x') as f:f.write(txt)
if __name__=='__main__':main()