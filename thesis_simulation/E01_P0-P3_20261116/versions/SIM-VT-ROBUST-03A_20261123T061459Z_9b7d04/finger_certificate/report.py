"""Write the Chinese research report directly from the audited rows."""
import csv,json
from pathlib import Path
import numpy as np
from verify import OUT,ROOT,DIAG

def coverage():
    j=json.loads((OUT/'summary.json').read_text())
    ds=np.load(DIAG/'tracking/joint_feedback.npz')
    keep=ds['local_step']>0
    errors=(ds['q_native'][keep,6:]-ds['ctrl'][keep,6:])*1e6
    limit=np.array(j['unit_axis_displacement_norm_bounds_um']);ex=np.abs(errors)>limit
    steps=ds['local_step'][keep]; source=ds['source_step'][keep]
    summary=[]
    for name,flags in zip(['left','right','either'],[ex[:,0],ex[:,1],ex.any(1)]):
        ii=np.flatnonzero(flags);idx=int(ii[0]) if len(ii) else None
        summary.append(dict(reported_finger=name,old_dynamic_rows=len(flags),outside_source_abs_bound=int(flags.sum()),
                        first_old_local_step=int(steps[idx]) if idx is not None else None,first_old_source_step=int(source[idx]) if idx is not None else None))
    with (OUT/'previous_source_check.csv').open('w',encoding='utf-8-sig',newline='') as h:
        w=csv.DictWriter(h,list(summary[0]));w.writeheader();w.writerows(summary)
    return j,summary

def main():
    j,hist=coverage()
    def read(name):
        with (OUT/name).open(encoding='utf-8-sig') as h:return list(csv.DictReader(h))
    rows=read('conditioned_bounds.csv');src=read('source_check.csv')
    def row(scope,f):return next(r for r in rows if r['scope']==scope and r['arm_error_set']=='signed_box' and r['field']==f)
    names={'world':'所有保留的机器人–世界对','self':'所有保留的机器人自碰对','Link7_table':'左指–有限工作台','Link7_carton':'左指–carton','Link8_table':'右指–有限工作台','Link8_carton':'右指–carton'}
    report=['# 双指偏移与连续证书','',
        '**验收为 PARTIAL。** 对第 128 步实测双指位移，以及事先限定在该对绝对位移以内的假设区间，可在原证书上给出正的连续距离下界。全程真实双指偏差的适用域尚缺依据。旧 OBSPOSE-03 的 22,835 个物理步中，至少一侧有 %d 步超出源起点小区间，首次在旧局部第 %d 步。'% (hist[-1]['outside_source_abs_bound'],hist[-1]['first_old_local_step']),'',
        '### 模型与碰撞对','',
        '归档源为 128 步、0.256 s 的沉降末态。左、右滑指位置参考分别为 −25 和 +25 mm，实测减参考为 +%.9f 和 +%.9f µm。已核对方案 B 的 37,617 行八轴参考、原前缀、两条空间腿和最终保持段。两指参考全程固定。每个转轴的六维误差是实际减参考，22,835 个归档值的各轴极值组成有符号盒，其 64 个角与六对端点的完整笛卡儿积相等。'%tuple(j['source_signed_offsets_um']),'',
        '两个冻结模型都把 Link7 和 Link8 定义为独立的末端滑动几何，局部关节轴分别为 (0,0,−1)、(0,0,+1)，范数都为 1。每个指体各有一份有效碰撞网格，手掌、腕相机和另一手指均不在其子树。原 MuJoCo 通过软等式耦合两指；归档 FCL 的研究 URDF 独立读入两指实测槽。公式对任意六轴姿态逐点成立，不要求两指误差具有相反符号。',
        '', '逐对复核 10 个含碰撞体的机器人连杆与三个冻结世界物体。45 个机器人自身组合中有 16 个保留，29 个由原 SRDF 排除；30 个机器人–世界对中有 29 个保留，唯一额外排除为固定安装对 base_link–observed_support。原生回执列出的 45 个活动对与这份清单完全一致。Link7–Link8 已在 SRDF 排除，其距离没有纳入自碰证书。支撑、carton 和安装对象都使用原规划场景变换；MuJoCo 中 carton 有自由关节，运动或变形的目标另需依据。三个环境物体间的相互接触属于另一检查范围。','',
        '### 从单位滑轴到距离界','',
        '保持相同的六轴姿态时，末端滑体的平移为 R·a·δ，R 是刚体旋转且 ||a||=1。体上任一点的位移范数等于 |δ|。若两个体的最大点位移分别为 h₁、h₂，三角不等式给出 d′ ≥ d−h₁−h₂。两侧都移动的一般上界是 %.9f µm；结合原 ACM，实际保留的每个碰撞对至多含一个滑指，全局环境及自碰各最多扣 %.9f µm。其他连杆相对固定世界及彼此的距离不因双指平移改变。'% (j['generic_two_moving_bodies_sum_um'],j['active_world_self_max_microns'][0]),'',
        '在相同的路径进度 s、六轴误差 e 处应用这个界，再对原证成的全部 s、e 取下确界。双指额外扣减对冻结值 δ 恒定，也覆盖区间内任意变化的双指位置，前提是左右分别满足 |δ(t)|≤|δ₁₂₈|。原两腿 1 ms 保守位移、原误差盒位移界和 10 nm 数值余量均已含于父证书，报表只追加滑指扣减。浮点运算取向外舍入。','',
        '|字段|完整路径父下界 mm|额外扣减 µm|完整路径条件下界 mm|A→W 条件下界 mm|W→B 条件下界 mm|','|---|---:|---:|---:|---:|---:|']
    for f,name in names.items():
        r=row('full_path',f)
        report.append('|%s|%.8f|%.9f|%.8f|%.8f|%.8f|'%(name,float(r['fixed_nominal_lower_mm']),float(r['additional_finger_loss_um']),float(r['transferred_lower_mm']),float(row('new_leg_0',f)['transferred_lower_mm']),float(row('new_leg_1',f)['transferred_lower_mm'])))
    report+=['','W 是原方案 B 的中间观察点。两腿原证书直接叶共 20,964 个，转移补证叶 19,200 个，正裕量未决为 0。可选较高精度目标仍有 19,200 个单元未达。对名义、实测、单轴、64 角、已知内部与全误差盒分别计算，完整路径全独立集合中的最保守下界为 %.9f mm。'%j['lowest_all_separate_sets_mm'],'',
        '### 同一源构型的原生读回与全程证据缺口','',
        '在同一六轴源姿态，第一份历史 FCL 回执采用名义双指，第二份采用源双指实测。另核对源八轴原始状态与 ROBUST-03 原生读回逐位相同。源况世界最小距从 %.9f mm 到 %.9f mm，差 %.9f µm。四个指–环境字段及自碰字段也均在解析界内。该对照的两行均为归档读取。'%(float(src[0]['nominal_fcl_mm']),float(src[0]['measured_fcl_mm']),float(src[0]['observed_signed_change_um'])),'',
        '前次单源物理轨迹左指误差范围 [%.6f, %.6f] µm，右指为 [%.6f, %.6f] µm。它在旧轨迹上提前停止，方案 B 没有全程的双指实测反馈。单个起点、旧轨迹样本区间和轨迹中的固定指令分别记账。如果仅以机械坐标全域作为边界，左右最大偏离名义值均为 25 mm；同一粗略不等式的全局环境下界为 %.6f mm，无法由此判断是否碰撞。'%(j['previous_dynamic_source_finger_error_min_um'][0],j['previous_dynamic_source_finger_error_max_um'][0],j['previous_dynamic_source_finger_error_min_um'][1],j['previous_dynamic_source_finger_error_max_um'][1],j['mechanical_domain_world_bound_mm']),'',
        '如需签发新的联合几何证书，先给出有来源的目标轨迹双指区间。保持原模型、原 ACM、场景变换和原限位，使用双指独立的原生八轴 FCL 在源起点、衔接点、A、W、B、两腿及前后段最小裕量见证处核查名义和预登记滑指区间角点。用同一六轴路径及误差盒复查查询身份、每对距离及八轴回读，并在全部时间/误差子域计入两指剩余半宽。角点或有限站点可检查接线，连续覆盖另需保留单元证明和未决计数。该查询方案仅登记。','',
        '复算使用系统 Python 和 NumPy，依次运行 finger_certificate/verify.py、finger_certificate/report.py。脚本仅打开冻结文件。核心证据见 [机器结果](../finger_certificate/summary.json)、[所有碰撞对](../finger_certificate/pairs.csv)、[条件下界分解](../finger_certificate/conditioned_bounds.csv)、[历史同构型 FCL 读回](../finger_certificate/source_check.csv)、[旧轨迹超界计数](../finger_certificate/previous_source_check.csv)、[查询方案](../finger_certificate/planned_native_queries.json)及[输入 SHA-256](../finger_certificate/source_hashes.csv)。']
    (ROOT/'reports/双指偏移与连续证书.md').write_text('\n'.join(report)+'\n')
if __name__=='__main__':main()
