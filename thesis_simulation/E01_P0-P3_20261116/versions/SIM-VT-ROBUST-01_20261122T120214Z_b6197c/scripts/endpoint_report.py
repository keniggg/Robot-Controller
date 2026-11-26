"""Write the endpoint report from verified native receipts and row-wise output, with denominator and scope."""
from pathlib import Path
import csv,json
D=Path(__file__).resolve().parents[1];C=D/'collision_analysis';rd=lambda p:json.loads(p.read_bytes())
def vals(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
S=rd(C/'endpoint_runs/all_summary.json');env=rd(C/'endpoint_other_links/environment_scope.json');status=vals(C/'endpoint_status.csv');fd=vals(C/'endpoint_fd/six_axis_fd.csv');direc=vals(C/'endpoint_directionality.csv')
def row(r):return '| '+' | '.join(map(str,r))+' |'
lines=['# 终点碰撞与敏感度','',
'本轮按同一已沉降 carton 与固定工作台对四个名义构型进行原生 MoveIt/FCL 静态检查。每个误差样本都加到候选姿态的六个臂关节，再向原生状态对象提交并逐位读回八个关节。左右滑动指的输入在每个状态都分别为 −0.025 m 与 +0.025 m。22,835 行来自一条物理源。它们在这里构成终点上的静态反事实，25 行预注册子集同时出现在完整历史序列中。','',
'## 四个终点','',row(['终点','名义全场净距 mm','历史碰撞 / 22,835','子集碰撞 / 25','单轴 / 12','有符号盒顶点 / 64','整盒结论','整盒世界/自碰下界 mm']),row(['---']*8)]
for a in status:
    world=a['box_proven_world_mm'];selfm=a['box_proven_self_mm']
    lines.append(row([a['candidate'],'%.5f'%float(a['nominal_world_mm']),a['historical_collision_rows'],a['sampled25_collisions'],a['single12_collisions'],a['corners64_collisions'],a['box_status'],('%.5f / %.5f'%(float(world),float(selfm))) if world else '盒内反例或证书不足']))
lines+=['','全部原生专对与每种误差的结构化统计见 `collision_analysis/endpoint_categories.csv`。`collision_analysis/endpoint_runs/<构型>/all_states.csv.gz` 逐行给出 `q1…q8`、`e1…e6`、原历史索引与源步、原生限位、全场/自碰最近对、所有返回的碰撞对及四个指体–桌/目标距离。用 `error_sets/sets.npz` 与原始误差相加后已逐行复核。四个姿态的完整筛查共 %s 条原生状态；有限差分、标称非夹指核验和连续盒中心单独计数。'%format(sum(x['total_query_rows'] for x in S.values()),','),'','## 原 A 的失效对象与机理','']
c=S['ORIGINAL_A']['category']['historical'];m=c['minima'];nom=S['ORIGINAL_A']['category']['nominal']['minima']
lines+=['原 A 名义最近对为 Link8–工作台，净距 %.6f mm。将实际同步出现的六轴误差逐一施加到此终点后，%d 行 Link8 接触工作台，其中 %d 行同时记录 Link7–工作台。历史误差索引 %d 给出全场最小报告间隙 %.6f mm；同一误差定义下 Link8–carton 的最小距离仍为 %.6f mm。原 OBSPOSE-03 在途中发生的 Link8–carton 实际接触与本表的终点反例有不同时间、构型和对象。旧 TRACK-DIAG 的八轴扰动也必须单列。'%(1000*nom['world']['distance_m'],c['contact_pair_counts']['Link8/carton_work_support'],c['contact_pair_counts'].get('Link7/carton_work_support',0),m['world']['error_index'],m['world']['distance_m']*1000,m['Link8_carton']['distance_m']*1000),'',
'## 六轴局部敏感度与双轴诊断','',
'原 A 在其他关节为名义值时，用 ±10⁻⁵ rad 中心差分计算各轴导数。完整表同时给出 ±10⁻⁴、±10⁻⁶ rad、两侧斜率和最近对身份。表中正号表示沿轴正方向转动会增大该构型的对应净距。','',row(['关节','全场最近对 mm/rad','Link8–桌 mm/rad','Link8–carton mm/rad']),row(['---']*4)]
for x in fd:
    if x['candidate']=='ORIGINAL_A' and float(x['h_rad'])==1e-5:
        lines.append(row([x['joint']]+['%.4f'%float(x[k]) for k in ['world_mm_per_rad','Link8_table_mm_per_rad','Link8_carton_mm_per_rad']]))
lines+=['','每个终点还检查 J2 单轴 17 个带符号偏差、J3 单轴 17 个偏差和两轴 17×17 种组合。其他四轴保持名义值，J2、J3 的正向偏差是人为设定的敏感度对照，历史中这两个关节均没有正误差。原 A 的 J2 单轴 %d/17 个、J3 单轴 %d/17 个、联合 %d/289 个状态触发碰撞。这些频次只描述离散诊断网格。可据全场最小间隙与四个指定对各自的导数辨别主导因素，不能用相邻时序样本或这些网格点估计独立概率。'%(S['ORIGINAL_A']['category']['J2_signed']['collision'],S['ORIGINAL_A']['category']['J3_signed']['collision'],S['ORIGINAL_A']['category']['J2J3_grid']['collision']),'',
'## 距离、连续覆盖和可核验范围','',
'正间隙由原生 FCL 求最近距离。全场世界采用带原始 ACM 的 `distanceRobot`，自碰采用 `distanceSelf`；原场景验证为零隐式 padding。四个指定对象对分别使用 MoveIt 已加载的原始网格、世界几何和位姿执行 FCL 距离查询。对原 `scene.checkCollision` 返回的碰撞，表中负值取该对最多 32 个返回接触点中最大报告深度的负值。碰撞域的全局数值取该域所有已报告碰撞对的最深值。它和正欧氏间隙组成有符号诊断字段，不具有实体最小平移穿透的通用含义。MuJoCo 的 `contact.dist` 属于另一求解器的约束记录，本轮没有新约束或接触力测量。','',
'对连续六轴盒，先按真实返回状态检查是否存在盒内反例。若未找到，则在盒中心求原生全场及自碰距离，再按原 URDF 的运动子树与冻结 STL 顶点到各轴的保守半径 rᵢ，为半宽 hᵢ 计算 R=Σrᵢhᵢ。所有静态世界对的净距下界为中心间隙减 R，所有自碰对的下界为中心间隙减 2R，另减 10⁻⁸ m 浮点预算。初始半径还按本轮精确 ±25 mm 指位重算，采用的既有上界逐轴均更大。无法在父盒证明正下界时，二分 rᵢhᵢ 最大的轴；不能覆盖的盒保持未认证。角点全通过不能代替此步骤。每个成功端点的子盒及上下界详见 `continuous_cells.json`。每轴界源于一条历史轨迹，证明只覆盖锁定的几何、指位、目标和指定误差盒。','',
'另用原始原生接口核对 Link1–Link6、Grasp_base 与工作台、安装支撑、carton 的全部 21 对。在名义姿态上逐对取原生距离，再用六轴误差盒的运动上界给非夹指运动件保守下界。该分支只读原生已沉降指位，七个被核验件均在滑动指上游，其变换不依赖双指位置。每个扰动样本的全场主检查仍使用精确 ±25 mm。四个终点的非夹指整盒下界依次为 '+ '、'.join('%.3f mm'%(env['poses'][n]['other_links_entire_box_lower_bound_m']*1000) for n in S)+'。见 `endpoint_other_links/environment_scope.json`。','',
'原生判定沿用固定基座–安装支撑的唯一研究豁免、原始 SRDF、运动连杆桌面及目标碰撞检查。每个批次有原始对象和前后 ACM 的机器可读回执。选择最终方案还须结合观察几何和整条规划路径；所有终点核验均无新物理步、无曝光、无推理和设备接入。']
lines+=['','## 双向扰动的数值对账','',row(['终点','轴','负端 / 正端 mrad','负端 / 名义 / 正端全场 mm','负侧 / 正侧碰撞数，各 8']),row(['---']*5)]
for v in direc:
    lines.append(row([v['candidate'],v['axis'],'%.3f / %.3f'%(float(v['negative_endpoint_mrad']),float(v['positive_endpoint_mrad'])),'%.4f / %.4f / %.4f'%(float(v['negative_world_mm']),float(v['zero_world_mm']),float(v['positive_world_mm'])),v['negative_collisions']+' / '+v['positive_collisions']]))
lines+=['','沿不同方向最近碰撞对可以切换。这里的全场净距与每个特定指体–目标净距分别输出，可据每行的对象名和专对距离识别切换。对原 A，J2 较大的负向扰动能单独使 Link8 碰桌，单独 J3 的最大历史负偏差仍保留正净距；两者联合的反例更多。STRICT_LOCAL 的 12 个单轴实测端点均通过，但实际同步的六轴组合仍出现碰撞。','',
'四个姿态的全场判定采用 MoveIt 1.1.16 / FCL 0.6.1。安装支撑 `observed_support` 和有限工作台 `carton_work_support` 是不同世界对象，指体碰工作台属于须保留的碰撞。旧 A 处，扰动的物理索引仅表示误差来源；原实际轨迹在该步的姿态和指位另见原物理归档。各姿态在可见性及工作距离的改动见 `candidate_poses/shortlist.json`。']
(D/'reports/终点碰撞与敏感度.md').write_text('\n'.join(lines)+'\n')


