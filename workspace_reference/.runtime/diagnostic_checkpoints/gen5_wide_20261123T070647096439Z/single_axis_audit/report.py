import pathlib,json,csv,hashlib
p=pathlib.Path(__file__).parent;d=json.loads((p/'audit.json').read_text());rows=[]
for r in d['steps']:
 a=r['one_pair'];g=r['all_same_state_combinations'];j=int(r['step'][-1]);x=dict(step=r['step'],terminal=r['state'],phase='passive_after_failed_action' if r['failed_post_source'] else 'post_hold_20s',pre_ns=r['pre_ns'],command_ns=r['command_ns'],post_ns=r['post_ns'],joint=j,feedback_delta_deg=r['q_change_deg'][j-1],rgb_deg=a['rgb_deg'],fk_deg=a['fk_deg'],angle_delta_deg=a['rgb_minus_fk_deg'],axis_deg=a['axis_separation_deg'],rot_error_deg=a['rotation_vector_disagreement_deg'],center_shift_mm=a['center_shift_mm'],center_normal_mm=a['abs_board_normal_shift_mm'],np=r['n_frames_pre']['n'],nq=r['n_frames_post']['n'])
 x.update(zip(['center_dx_mm','center_dy_mm','center_dz_mm'],a['center_delta_base_mm']))
 for k in ['rgb_minus_fk_deg','center_shift_mm','rotation_vector_disagreement_deg']:
  for f in ['min','max']:x[k+'_'+f]=g[k][f]
 rows.append(x)
with (p/'per_step.csv').open('x') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
text="""# 固定板单关节动作与纯 RGB 姿态核对

六个完成的动作均有 20 秒静止记录。末次 J3 的原状态是 failed，原因是 fresh measured and wire reference evidence unavailable，其原运行缺少后验收样本。第七行只使用另行采集的 84 帧被动观测，保留原状态。以曝光的原始纳秒时间和六轴实际反馈关联每步指令前、后样本。除待测轴，其余五轴在相应两端反馈相同。

| 顺序与实测关节变化（°） | RGB / FK（°） | RGB 减 FK 全范围（°） | 主样本相对轴方向差 / 整体旋转失配（°） | 基座系板中心三维位移范围（mm） | 前后匹配曝光数 |
|---|---:|---:|---:|---:|---:|
"""
for i,r in enumerate(rows,1):
 text+=f"| {i} · J{r['joint']} {r['feedback_delta_deg']:+.3f} | {r['rgb_deg']:.3f} / {r['fk_deg']:.3f} | {r['rgb_minus_fk_deg_min']:+.3f} 至 {r['rgb_minus_fk_deg_max']:+.3f} | {r['axis_deg']:.2f} / {r['rot_error_deg']:.3f} | {r['center_shift_mm_min']:.3f}–{r['center_shift_mm_max']:.3f} | {r['np']}/{r['nq']} |\n"
text+="""
前六行单值以指令前最后快照与动作归档的 post_hold 快照计算，末行单值对应后续被动静止站的中间曝光。各范围纳入两次相邻指令间六轴反馈与相应端点相同的全部唯一归档曝光，组合含重复使用的曝光，各行不构成同动作多次独立重复。J4 后端同反馈状态只有一帧，不能单独估计该站重复性。下一步开始前 J6 已另变约 0.088°，故那组曝光没有并入 J4 后端。共有三组被动样本，依次 90、92、84 帧。

两次 J3 的板中心位移最大，前后静止样本各站中心最大波动不超过 0.103 mm。两次 J3 的主样本纯 RGB 角减 FK 符号相反。两次 J5 的基座系位移向量约为 (−0.26,+0.65,−0.29) 和 (−0.24,+0.74,−0.29) mm。J1 的整体旋转失配跨曝光为 0.238–0.311°，前后两站各自的接受曝光内旋转展开最大为 0.084° 和 0.038°。这支持 J3 相关的中心漂移、J1 相关的朝向偏差在本段有可复现信号；仅凭轨迹无法识别具体物理根因。单步转角只有约 1.3–1.9°，对单位旋转轴归一化会放大观测波动，方向夹角不能当作机械轴真实倾斜；恒定手眼也能改变轴的坐标表示。

## 从原点到当前被动站

核对两站 station_frames.json 哈希后，用 91×84=7644 个相关曝光组合独立算得，RGB 17.860–17.894°，FK 17.641°，差 +0.219–+0.253°，中位 +0.234°。两站接受曝光内的最大静止角展开分别为 0.035° 和 0.056°。在板固定、沿用实测视觉和当前 FK 的条件下，固定手眼不能改变两姿态的相对转角大小。该角差高于本轮短时重复性，仍不能在系统视觉偏差、安装/结构或反馈误差间确定根因。板中心三维位移中位 7.171 mm，单板中心法向分量中位 1.055 mm，沿初站法向取整板九点的最大位移中位 1.754 mm。原十八站候选手眼对应的板中心三维位移中位 3.611 mm，本次只引用原归档。以上各量的着眼点与抓取 7 mm 目标足印检查不同。

旋转比较使用 C0_T_board · inv(C1_T_board) 与 inv(B_T_C0) · B_T_C1，轴同在初站相机坐标。板中心坐标为 (0.090, 0.0675, 0) m。使用归档发布的 RGB 位姿，本轮未重测角点。audit.json 含各输入绝对路径和 SHA256、每个观测的原始时间戳、实际关节反馈、几何指纹、原位重复性和逐步向量；cumulative.json 是单独复算的原点至当前结果。本次只读归档，未读大 bag、访问设备、启动 ROS 或拟合模型。
"""
(p/'REPORT.md').write_text(text)
with (p/'per_step.csv').open() as f:assert len(list(csv.DictReader(f)))==7
files=['REPORT.md','audit.json','cumulative.json','per_step.csv','analyze.py','verify_cumulative.py','report.py','stdout','stderr']
(p/'SHA256SUMS').write_text(''.join(hashlib.sha256((p/n).read_bytes()).hexdigest()+'  '+n+'\n' for n in files))
