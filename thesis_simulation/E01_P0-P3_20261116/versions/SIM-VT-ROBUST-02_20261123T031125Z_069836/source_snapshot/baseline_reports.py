"""Build targeted parent-path and fixed observation endpoint reports, with source denominator."""
import csv,gzip
import numpy as np
from baseline_io import D,R,C,GR,L,PATH,rd,save,writecsv,verified
def readcsv(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def raw(s):return '| '+' | '.join(map(str,s))+' |'
def risk():
    confirmed=rd(D/'collision_analysis/baseline_native_import_r2/isolation_result.json');assert confirmed['passed']
    ref=np.load(PATH/'offline_reference.npz');ts=ref['time_s'];phase=ref['phase']
    out=[]
    for kind in ('corners','joint_box'):
        ar=np.load(GR/('coverage_'+kind+'.npz'))['lower_m'];idx=np.flatnonzero(ar[:,0]<=0)
        chunks=np.split(idx,np.where(np.diff(idx)!=1)[0]+1)
        probe=np.load(GR/('probe_'+kind+'.npz'));is_hit=probe['distance_m'][:,0]<0
        ids=probe['center_time_index'][is_hit];pair=probe['nearest_pairs'][probe['nearest_lookup'][is_hit,0]];q=probe['q8'][is_hit];ds=probe['distance_m'][is_hit,0];groups=probe['delta_group'][is_hit];lab=probe['delta_labels']
        for i,p,depth,vec,off in zip(ids,pair,ds,q,groups):
            out.append(dict(set=kind,ref_index=int(i),elapsed_s=float(ts[i]),group_index=int(off),group_label=int(lab[off]),native_pair=str(p),signed_fcl_m=float(depth),in_user_window=int(33993<=i<=36090),**{'q%d'%(k+1):float(v) for k,v in enumerate(vec)}))
        yield dict(name=kind,nonpositive_lower_rows=len(idx),outside_before=int((idx<33993).sum()),outside_after=int((idx>36090).sum()),nonpositive_ranges=[[int(x[0]),int(x[-1])]for x in chunks if x.size],actual_contact_probes=int(is_hit.sum()),observed_time_indices=np.unique(ids).tolist(),nonpositive_elapsed_s=[float(ts[idx[0]]),float(ts[idx[-1]])],actual_pairs=sorted(set(pair)))
    writecsv(D/'collision_analysis/baseline_direct_collision_probes.csv',out)
def main():
    ids=verified();risks=list(risk());save(D/'results/baseline_risk_ranges.json',risks)
    fixed=rd(D/'configs/frozen_sources_fixed_AB.json');vis=readcsv(D/'results/baseline_optical_summary.csv')
    native=rd(D/'collision_analysis/baseline_native_import_r2/replayed.json');st=readcsv(D/'collision_analysis/baseline_stage_bounds.csv')
    err=rd(D/'error_sets/source_recheck.json');evalr=rd(D/'results/baseline_path.json')
    observations=['# 固定端点与视觉任务','','A 使用 ROBUST-01 已封存的 SMALL_CORRECTION。B 使用原操作性观察端点。每个端点的 667 个保持参考逐位相同，名义双指保持左 −25 mm、右 +25 mm。此处的“入画比例”以已绑定箱体和印刷面投影轮廓为分母，用其与 653×489 像幅的交集面积作分子。它只评价视锥裁切，无法给出像素实际可见性、检测成功率或交付时延。','',raw(['端点','名义入画','光心至目标 mm','光轴深度 mm','完整轮廓 px²','图内轮廓 px²','原生 FCL 名义世界净距 mm']),raw(['---']*7)]
    for r in 'AB':
        a=fixed['poses'][r];v=a['optics'];x=next(w for w in native['rows'] if w['kind']=='hold_'+r)
        observations.append(raw([r,'%.6f%%'%(100*v['fov_ratio']),'%.6f'%(1000*v['range_m']),'%.6f'%(1000*v['axial_m']),'%.2f'%v['full_area_px2'],'%.2f'%v['in_frame_area_px2'],'%.6f'%(1000*float(x['native']['world']))]))
    observations+=['','相机绑定在 Link6，按原测量安装关系从 GL 轴转到 CV 光学轴。原 URDF 的 Link6→Grasp_base 和 Grasp_base→tool0 均为固定变换，后者平移为 [−0.2, −0.3, 131.18] mm。每个端点的八轴构型、世界坐标中的 tool0 与光学 4×4 变换、内参、近远裁剪、纸盒自由体位姿、三个场景物体和源哈希见 `configs/frozen_sources_fixed_AB.json`。tool0 为模型工具标记，本文未引入实物夹垫工作中心。','',raw(['端点','误差组','样本数','入画范围 %','满足本端名义范围','最大光心偏移 mm','最大相机偏转 °','完整投影面积 px²']),raw(['---']*8)]
    for a in vis:
        observations.append(raw([a['role'],a['group'],a['n'],'%.4f–%.4f'%(100*float(a['min_frustum_fraction']),100*float(a['max_frustum_fraction'])),a['visual_design_band_rows'],'%.4f'%float(a['max_camera_translation_from_nominal_mm']),'%.4f'%float(a['max_camera_rotation_from_nominal_deg']),'%.1f–%.1f'%(float(a['min_full_area_px2']),float(a['max_full_area_px2']))]))
    observations+=['','A 的名义范围是仅底边裁切且入画比例 20–24%，B 的名义下限是 90%。历史组与 25 条代表行有重叠。每一行均把封存接近轨迹的六轴误差加到固定目标场景的 A 或 B，再用同一安装关系计算光心、光轴、工具标记和投影。从这一批误差可得 B 的 3,520/22,835 个反事实低于 90%；B 的样本仍全部有正投影。部分角点越出设计带，整盒满足名义观察面积目标尚未得到保证。','',
    '误差源为 OBSPOSE-03 同一物理试次的 22,835 个有效步。已从原反馈逐条重建实际六关节减去当步控制参考，并检查源步、原生仿真时钟、12 个逐轴端值、25 条既定子集和 64 个非对称角点。单轴其他维置零，是额外对照；联合盒中 J2、J3、J4、J6 的区间均不含零。所有名义、误差样本和替代固定指位计算均独立记录。','',
    '模型 SHA-256 为 `'+fixed['frozen_model_sha256']+'`。全部科学输入先按父版清单核验，再作数值复算。局部来源见 `configs/frozen_sources_baseline.json`；整套冻结误差集见 `error_sets/sets.npz`；逐行数值见 `results/baseline_optical_A.npz` 和 `baseline_optical_B.npz`。本轮这些核验新增物理积分、曝光、推理和设备连接均为零。']
    (D/'reports/固定端点与视觉任务.md').write_text('\n'.join(observations)+'\n')
    path=['# 原路径反例复算','','小幅修正 A 与原 B 均在各自保持段有正的连续联合盒下界。原 A→B 的 move_B 段存在经当轮原生 FCL 复算的盒角及内部相交，碰撞对均为 Link8–diagnostic_target。','',raw(['口径','参考索引','名义路径时间 s','扰动编号','原生有符号距离 mm','同向量曾实际同步观测']),raw(['---']*6)]
    for x in native['rows']:
        if x['role']=='nominal':continue
        kind='盒角' if x['kind']=='corners' else '子盒中心';which='首个' if x['role']=='first' else '全部直接探针最深'
        path.append(raw([kind+'，'+which,x['index'],'%.3f'%(x['index']*.002),x['error_index'],'%.9f'%(float(x['native']['world'])*1000),x['vector_is_observed']]))
    path+=['','本轮使用同一原生可执行文件、SRDF、固定安装契约、测量相机网格、有限工作台、沉降目标与精确双指位，分别由原参考加上对应误差构造状态。一个孤立的 FCL 查询进程处理四个反例及两个名义保持端点。逐状态八轴从 MoveIt 逐位读回，保留原 ACM、碰撞体身份、关节限位与全部返回的接触。相交的负数取该对已返回接触中最大的报告深度的负值。','',
    '首个角点相交发生在指定分析窗开始前 41 步。附表保留 33,993–36,090 之间的所有 2,098 个 2 ms 参考时刻，同时另存所有直接相交探针，避免漏掉窗外的更早反例。全 move_B 原生查询中角点 127 条、内部代表 3 条直接相交。间隙下界小于零也可能只是局部估计保守，应据实际原生探针识别相交。','',raw(['区段','名义最近 mm','同步经验下界 mm','12单轴下界 mm','64角点下界 mm','连续盒下界 mm']),raw(['---']*6)]
    for lab in ['hold_A','move_B','hold_B','requested_33993_36090']:
        vals=[next(z for z in st if z['stage']==lab and z['error_set']==k) for k in ['nominal','empirical','single','corners','joint_box']]
        path.append(raw([lab]+['%.9f'%(float(v['world_minimum_m'])*1000) for v in vals]))
    w=evalr['limiting_leaf']
    path+=['','0 基参考步 34,356，对应名义 68.712 s。经验集合的世界间隙下界为 **%.9f nm**。其证书来自第 %d 组、共 %d 个真实误差成员，代表误差为历史第 %d 步。组中心原生世界间隙为 %.9f µm，扣除误差组与连续时间余量和数值预留合计 %.9f µm。这个纳米数描述该冻结几何证书的剩余量。执行轨迹的实测最小距离、制造或安装精度均未在本轮以该精度测量。'%(evalr['world_lower_m']*1e9,w['group'],w['group_size'],w['witness_error_local_step'],w['direct_world_m']*1e6,w['group_and_time_deduction_m']*1e6),'',
    '从原始正叶、分组成员、原五次曲线、冻结杆长、10 nm 数值预留及 3,386 条微区间原生距离，独立核算 1,693 个残余成员单元，重建全部 36,758 个参考的最终经验界。对应 839,368,930 个时间–误差组合，实际物理误差仅来自一个源组。独立误差盒的内部和角点可以破坏该经验结果。','',
    '逐时刻索引、八轴、名义四个指体专对距离、全场世界/自碰和不同误差集合下界见 `collision_analysis/baseline_risk_window.csv`。空的碰撞探针计数字段表示该时刻没有该集合的直接探针。完整探针反例、风险时段和证书来源分别见 `baseline_direct_collision_probes.csv`、`results/baseline_risk_ranges.json` 和 `results/baseline_path.json`。','',
    '第一次隔离入口因同目录模块未加入导入路径而在调用 FCL 之前退出。该错误和后续成功的单进程回执均已保留，分别在 `collision_analysis/baseline_native/` 与 `baseline_native_import_r2/`。原生拒绝类别和原模型均保持封存。']
    (D/'reports/原路径反例复算.md').write_text('\n'.join(path)+'\n')
if __name__=='__main__':main()
