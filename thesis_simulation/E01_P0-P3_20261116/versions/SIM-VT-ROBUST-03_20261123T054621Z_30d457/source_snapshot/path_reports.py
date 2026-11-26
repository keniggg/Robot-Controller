"""Research reports from the two new readbacks; only local artifact formatting."""
from path_identity import D,P,FIELDS,rows,jsonfile,save
from pathlib import Path

def main():
    a=jsonfile(D/'path_binding/path_identity.json');c=jsonfile(D/'certificate_binding/certificate_readback.json')
    t=rows(D/'path_binding/historical_stations.csv'); bounds=rows(D/'certificate_binding/six_field_bounds.csv')
    path_lines=['# 方案 B 的参考、连接点与历史静态站点','',
        'ROBUST-02 方案 B 的完整位置参考共 37,617 行，网格 2 ms，计划时长 75.232 s。已逐字节读回父版本 SHA256SUMS 的 %d 项。每个 NPZ 数组另附形状、dtype 和 C 顺序原始字节哈希。'%a['parent_files_verified'],'',
        '|段|参考行（含首行，不含下一段首行）|路径时间（s）|','|---|---:|---:|',
        '|源伺服保持|0–99|0–0.198|','|原伺服参考到实测六轴的衔接|100–349|0.200–0.698|',
        '|向 VIA 运动|350–27891|0.700–55.782|','|VIA 至 A|27892–31013|55.784–62.026|',
        '|A 保持|31014–31680|62.028–63.360|','|A 至观察中间点 W|31681–33763|63.362–67.526|',
        '|W 至 B|33764–36949|67.528–73.898|','|B 保持|36950–37616|73.900–75.232|','',
        '两条新空间直线以标量五次多项式 10u³−15u⁴+6u⁵ 连接。A、W、B 共享端点行，腿长分别为 4.166 和 6.372 s。逐行重建位置、一阶与二阶导数均与归档一致，最大绝对差低于 10⁻¹²。共 31,681 行原前缀和 667 行 B 保持，与 ROBUST-01 对应行的八轴位置和阶段标签逐位相同。归档源实测积分时刻为 %.15g s，表中以完整参考首行为路径时间零点。'%a['source_physical_time_s'],'',
        '第 0 行等于八路位置伺服参考。第 350 行的六个转轴等于源实测构型。全轨迹滑指参考左右均固定为 −25/+25 mm，源实测为 −24.999546247/+25.000444224 mm。源实测、控制参考、路径首行和第 350 行使用不同字段。','',
        '## 关键状态的历史证据','',
        '|状态|行|世界 / 自碰最小距 mm|Link7 桌 / carton mm|Link8 桌 / carton mm|矩阵复算入画比例|','|---|---:|---:|---:|---:|---:|']
    for r in t:
        path_lines.append('|%s|%s|%.6f / %.6f|%.6f / %.6f|%.6f / %.6f|%.5f%%|'%(r['point'],r['trajectory_row'] or '源实测',*[float(r[f+'_mm']) for f in FIELDS],100*float(r['offline_matrix_frustum_fraction'])))
    path_lines+=['','第一行使用 OBSPOSE-03 对同一八轴实测状态的原生读回。其余行依据 ROBUST-01 或 ROBUST-02 已存的名义指位读回；A、W、B 另与 ROBUST-02 对应站点核对，W 对账两条腿的共同端点。逐行原文件、索引、最近对、实测或参考标记收录在表中。这里的新查询数为零，本轮其他模块的独立起点查询单独记账。',
        '', '入画比例按冻结模型 Link1–Link6、相机光心、GL 至光学坐标、内参、已沉降目标及原投影裁切算法做矩阵运算。源位姿复算的相机世界位置误差上限 %.3g m，光学旋转元素误差上限 %.3g。A、W、B 与原直接投影结果在 10⁻⁹ 内一致。源与 VIA 等没有直接投影值的单元格留空，另列本次复算值。入画证据描述几何投影，未观测遮挡、实际深度、锚点或曝光。W 的旧六轴误差盒光学证书覆盖 40 个叶盒，入画比例保守下界 50.43548%%，完整投影面积相对名义 A 下界 40.01835%%。'%(a['projection_check_camera_pos_max_abs_m'],a['projection_check_camera_rotation_max_abs']),
        '', '完整路径 SHA-256 为 '+a['path_sha256']+'。源轨迹、模型、相机模型、原生静态回执与视觉投影源码均从各自清单读回。复算使用系统 Python，设置 PYTHONNOUSERSITE=1 与 PYTHONDONTWRITEBYTECODE=1，依次运行 source_snapshot/path_identity.py、path_certificate.py、path_reports.py。',
        '', '数值与来源见 [路径身份](../path_binding/path_identity.json)、[逐站证据](../path_binding/historical_stations.csv)、[完整父清单读回](../path_binding/parent_sha_readback.csv)和[跨版本来源](../path_binding/verified_external_sources.csv)。']
    save('reports/方案B路径绑定与历史关键点.md','\n'.join(path_lines)+'\n')
    cert=['# 方案 B 连续证书与本轮场景的适用条件','',
        '历史证书与冻结场景、最终路径、两段时长及固定双指参考绑定。定点原生复查与可执行的动态许可另行判定。','',
        '|核查条件|读回及复算结果|','|---|---|',
        '|模型与来源|MJCF '+c['model_sha256']+'，%d 项证书来源重新计算 SHA-256，包括原生二进制、模型、网格、URDF、SRDF、误差集、源状态及轨迹。|'%c['scene_roster_count'],
        '|空间覆盖|完整参考共享前后段逐位相同。两条变化腿按几何进度 v∈[0,1] 与六轴有符号误差盒做积域验证。两腿覆盖质量均为 1。|',
        '|误差证据|误差定义为实际减参考，22,835 个六轴联动误差来自一个物理源。全盒的 64 角和 12 个单轴极值、名义零偏分别登记；名义零偏及部分单轴点超出有符号盒。|',
        '|时间余量|每腿另扣 1 ms，按 ΣRᵢ·abs(Δqᵢ)·1.875·0.001/T 计算；最终两腿各扣 %.8f、%.8f mm，自碰取两倍。另扣 10 nm 数值余量。老时长较短的第一腿扣 %.8f mm。|'%(1000*c['leg_final_one_ms_additive_m'][0],1000*c['leg_final_one_ms_additive_m'][1],1000*c['leg_preliminary_one_ms_additive_m'][0]),
        '|完整正性|粗证书 55 叶零未决；精细证书 %d 直接叶和 %d 转移叶。逐一核对 %d 个误差树节点，对每个终端误差盒验两腿的 v 区间恰好铺满。正性未决 0。|'%(c['precision_direct_leaves'],c['precision_frontier_cells'],c['signed_box_tree_nodes']),
        '|较高精度目标|3.245505 mm 仍有 19,200 个单元未达。它们全部有正的保守下界。|',
        '|固定指位|全路径的 FCL 查询使用左 −0.025 m、右 +0.025 m。误差盒只含六个转轴。实测双指与这对名义值间的偏差不属于该盒。|','',
        '|集合|世界|自碰|Link7–桌|Link7–carton|Link8–桌|Link8–carton|','|---|---:|---:|---:|---:|---:|---:|']
    for r in bounds:
        cert.append('|%s|%s|'%(r['error_set'],'|'.join('%.6f'%float(r['full_path_'+k+'_mm']) for k in FIELDS)))
    cert+=['','上表单位为 mm。完整路径的每个字段取原共享段与两条变化腿证书下界的较小值。全有符号盒全程世界下界为 2.706169 mm，自碰下界为 76.672244 mm。单轴集合最小下界 1.272983 mm；两者覆盖的集合不同。其余可动连杆相对环境的全程正下界为 34.561959 mm。前沿移用核对的最坏数值差 %.3g m。'%c['per_cell_frontier_transfer_formula_max_abs_m'],'',
        '该证据支持冻结路径、固定双指及已登记六轴误差范围内的几何判断。同一条件下实际时钟、位置伺服响应、可见性和接触仍须按所处阶段的执行守卫验收。只读恢复停在 CTRL 槽缺失时，当前 A、W、B 和接点的原生查询数保持为 0。源起点上的单点 FCL 对账可以核验八轴几何一致性。','',
        '数据见 [连续证书复算](../certificate_binding/certificate_readback.json)、[六字段全程下界](../certificate_binding/six_field_bounds.csv)和[模型与原生来源](../certificate_binding/source_roster_readback.csv)。']
    save('reports/方案B连续证书绑定与适用范围.md','\n'.join(cert)+'\n')
if __name__=='__main__':main()
