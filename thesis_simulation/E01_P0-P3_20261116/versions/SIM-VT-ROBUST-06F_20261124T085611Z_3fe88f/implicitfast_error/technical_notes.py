"""Create technical readouts from sealed proof reconstruction, including per-axis signed-unit errors."""
from tail_bounds import *
def main():
    n=get(O/'native_newton_recheck.json');t=get(O/'implicit_tail_receipt.json');e=get(O/'native_transfer.json');p1=get(F/'roundoff_joint_bounds/joint_coefficient_error.json')
    s=get(F/'strip5_branch_bound/full_inclusion.json');m=get(F/'strip5_branch_bound/direct_metric_certificate.json')
    assert e['sources'][str((F/'roundoff_joint_bounds/joint_coefficient_error.json').relative_to(V))]==n['coefficient_source']==s['coefficient_source_sha256']
    body=['# P2　有限 Newton 与 implicitfast 的逐阶段误差复核','',
    '这份回执检查冻结 2 ms 台架模型在一个输入点上的二进制后继，与同一点的解析刚体后继之差。输入域是 247 个锁存参考各自的 24 维终端椭球，包含全部两指位置、八路速度和八路 warmstart。所有运算在数值证明程序中完成。实际台架曝光、运动与物理积分均为 0。','',
    '## 从同一个输入到两个不同的加速度','',
    '令 J=(0,0,0,0,0,0,1,1)，d 为原生单行软等式刚度倒数因子，f 为无约束广义力。受约束驻点满足 H a=f+Jᵀ d a_ref，H=M+JᵀdJ。隐式速度增量采用另一解 y，满足 K y=f+Jᵀλ，K=M+h diag(kd)，λ=d(a_ref−Ja)。warm 复制求解器返回的 a。原程序使用 y 更新速度，再用新速度更新位置。','',
    '对同一状态建立 r=δf−δM a。r 同时进入两次求解，第二次另计 δM(a−y)。等式标量项取 d_native δa_ref+δd(a_ref−Ja)。原生求解器分支误差、增量更新约束力、隐式分解与末端写回各计一次。保留同源误差符号的方向增益，对各通道分别用三角不等式合成，八路有限 Newton 误差则由二范数和 Cauchy–Schwarz 传播。另用 H、K 逆的区间绝对值逐项独立复算。','',
    '| 核验项目 | 全域上界或实际判定 | 来源 |','|---|---:|---|',
    f"| 同点 δM 最大项 | {max(map(max,p1['mass_abs'])):.8g} | roundoff_joint_bounds/joint_coefficient_error.json |",
    f"| 同点 δfree 最大项 | {max(p1['free_abs']):.8g} | 同上，联合误差另按 r 传播 |",
    f"| warm 与 smooth 的最小代价差 | {n['warm_selector_margin']:.9g} | native_newton_recheck.json |",
    f"| Hessian 最小特征值下界 | {n['lambda_H_lower']:.9g} | 逐主元定向 LDL |",
    f"| 搜索方向线性系统求解误差上界 | {n['search_action_residual_before_line_search']:.9g} | 原梯度、分解、回代与方向误差合成 |",
    f"| 有限 Newton 同系数加速度误差二范数上界 | {n['terminal_worst_acceleration_l2_error']:.10g} | 所有八维 warm 与实际提前退出分支 |",
    f"| 更新后缩放梯度上界 / 原生阈值 | {n['computed_final_scaled_gradient_upper']:.9g} / {n['gradient_stop_tolerance']:.2g} | 原生终止判据 |",
    f"| 约束力增量舍入 | {t['incremental_constraint_force_abs']:.8g} | CG 更新与实际加速度的有界差 |",
    f"| 隐式矩阵最小实际主元下界 | {min(v[1] for v in t['positive_pivots_lower']):.9g} | 每一主元与 mjMINVAL 比较 |",
    f"| 隐式系数形成、LDL 与回代最大轴误差 | {max(t['implicit_solve_abs_error']):.9g} | 原生稀疏树回代顺序 |",
    f"| 两次最终写回最大轴舍入，速度 / 位置 | {max(t['qvel_writeback_abs_error']):.8g} / {max(t['qpos_writeback_abs_error']):.8g} | 旋转轴用 rad，滑动轴用 m |",
    '| warm 复制附加舍入 | 0 | 原生同类型八元素复制；求解器误差仍随 warm 传播 |','',
    f"所有浮点通道的 W 范数合计上界为 {e['final_upper']['Schur_W']:.10g}，P 范数上界为 {e['final_upper']['terminal_P']:.10g}。分量绝对值独立复算得到 W 上界 {e['independent_absolute_response']['Schur_W']:.10g}。各通道对数值预算的贡献见 error_channels.csv，各轴单位和三个写回分量见 state_output_error.csv。",'',
    '## 调用与源代码定位','',
    '在冻结 3.2.3 的 engine_core_constraint.c 第 1453 行，正则项 R 经过下限保护，其全域下界超过 10，第 1541 行存储 d=1/R。engine_solver.c 的 CGupdateGradient、CGprepare、CGeval、CGsearch 及 mj_solCGNewton 决定初始梯度、搜索斜率、线搜索和梯度退出。单等式模式使代价沿实际方向为二次式。实际搜索长度过小、极小一次项导致原点回退、正常非零商及接受首步后梯度结束均有误差界。','',
    'engine_forward.c 第 711 行复制 warm，973–996 行组装 MhB 并调用 mj_factorI 和 mj_solveLD，第 742、745 行分别推进速度及位置。engine_core_smooth.c 第 1315、1393 行定义稀疏分解与三角回代。位置逐轴写回见 engine_support.c 第 1507 行。在这些表达式的区间副本上用向外舍入传播，原生函数未被调用。','',
    '复算顺序为 recheck_newton.py、tail_bounds.py、coupled_transfer.py。脚本要求原版父文件、冻结 NumPy 数组和本轮系数回执，运行时使用 Python 的 -B 选项。数值适用于已绑定的二进制、运行库、舍入模式、单软等式和固定参考。改变编译环境、输入配对或碰撞模式时需重新核查。','']
    (O/'P2_原生离散更新误差合成.md').write_text('\n'.join(body))
    terms=[]
    for i in range(8):
        axis=f'J{i+1}' if i<6 else ['L','R'][i-6]
        unit='rad' if i<6 else 'm'
        terms.append(dict(axis=axis,position_unit=unit,velocity_unit=unit+'/s',warm_unit=unit+'/s2',implicit_solve_same_coeff_abs=t['implicit_solve_abs_error'][i],q_write_only_abs=t['qpos_writeback_abs_error'][i],v_write_only_abs=t['qvel_writeback_abs_error'][i],warm_copy_only_abs=0,state_q_total_abs=e['native_vs_real_qpos_upper'][i],state_v_total_abs=e['native_vs_real_qvel_upper'][i],state_warm_total_abs=e['native_vs_real_warm_upper'][i]))
    with (O/'state_output_error.csv').open('w',newline='') as fp:
        w=csv.DictWriter(fp,fieldnames=terms[0]);w.writeheader();w.writerows(terms)
    folder=F/'strip5_branch_bound';records=s['radii'];root=records[0]
    body=['# P3　第 5 条带的全域后继包含','',
    '证书对象是固定参考条件下的一步包含 F_float(X)⊆X。端点、速度、warm 和两侧实际滑动坐标保留在同一椭球内。以零为起点编号，只有条带 5 与集合相交，其余七条的空交由独立精确有理二次型投影核验。','',
    '| 半径 | 路线 A，W²上界 / 预算下界 | 路线 B，后继 P 范数上界 / 半径 | 路线 C，叶数 / 未决叶数 |','|---|---:|---:|---:|']
    for r in records:
        d=r['radius_den'];body.append(f"| 1/{d} | {r['A_W_squared_upper']:.10g} / {r['A_W_squared_budget_lower']:.10g} | {r['B_P_norm_upper']:.10g} / 1/{d} | {r['C_leaves']} / {r['C_unresolved']} |")
    body+=['','## 三条计算路径','',
        'A。对真实归一化输入 z 与完整扰动 e 使用定向 LDL 验证的 48 维块矩阵。它推出 V(Az+e)≤ρ²V(z)+eᵀWe。全部有向实数 Taylor 余项与原生浮点误差先取 W 范数再相加、平方，和同一半径的预算作比较。','',
        f"B。对精确有理数 0.9926 逐主元核验 ρ²P−AᵀPA 正定，最小正主元下界为 {min(m['contraction_24_positive_pivots']):.7g}。用完整相关 Taylor 传播得到的 24 个后继余项外界，直接定界其 P 范数。最终上界等于 0.9926r 加实数余项及浮点余项的 P 范数上界。",'',
        'C。以经 72 位有向验证的生成矩阵包住真实 24 维椭球。首个生成元沿双指和坐标布置，另按子树从位置、速度、warm 或手指 warm 选取第二生成元。每条切分把父区间精确分为相接的闭子区间，其余 22 个生成元保留对球约束的外包。按区间宽度与实数 W 余项排名细分，不从孤立采样推断覆盖率。每个半径保存 63 个节点、32 个叶，strip5_cells.csv 保留父标识、输入和输出哈希、实际单元余项及祖先可复用的界。','',
        '复算先执行 prepare_oracle.py 和 real_cover.py，再执行 direct_metric.py、full_coverage.py。前者仅编译、运行代数区间表达式。每个据以验收的父版源码及数据均按父 SHA256SUMS 逐字节核验，明细见 parent_source_verification.json。关联的实数投影、原生模型、W/P 与历史候选的身份见 full_inclusion.json 和 oracle_build.json。','',
        '该结论只涉及无碰撞局部台架的固定参考后继算子。每个前缀的有限进入和保持证据另见 prefix_rebinding；实际停止能力、运动授权与硬件行为须单独判定。','']
    (folder/'P3_三条全域计算路线.md').write_text('\n'.join(body))
if __name__=='__main__':main()
