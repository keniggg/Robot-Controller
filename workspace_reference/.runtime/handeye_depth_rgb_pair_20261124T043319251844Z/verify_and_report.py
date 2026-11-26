from pathlib import Path
import json,hashlib,csv
import numpy as np
D=Path(__file__).resolve().parent
r=json.loads((D/'RESULTS.json').read_text())
plan=json.loads((D/'FROZEN_PLAN.json').read_text());binding=json.loads((D/'CANONICAL_BINDING.json').read_text())
data=[np.load(D/('frame%d_measurement.npz'%i)) for i in range(2)]
ids=r['common_corner_ids']
p0,p1=[np.array([d['depth_corners_link'][list(d['ids']).index(i)] for i in ids]) for d in data]
T=np.array(r['motions']['depth_correspondences']['T_camera0_camera1'])
H=np.linalg.inv(T);f=p0@H[:3,:3].T+H[:3,3]-p1;b=p1@T[:3,:3].T+T[:3,3]-p0
rms=lambda e:float(np.sqrt(np.mean(np.sum(e*e,axis=1)))*1000)
np.testing.assert_allclose(rms(f),r['registration']['point_residual_mm']['rms'],atol=1e-10)
np.testing.assert_allclose(rms(f),rms(b),atol=1e-10)
a,c=p1.mean(0),p0.mean(0);u,s,v=np.linalg.svd((p1-a).T@(p0-c));rot=v.T@np.diag([1.,1.,np.linalg.det(v.T@u.T)])@u.T
tb=c-rot@a
np.testing.assert_allclose(rot,T[:3,:3],atol=1e-10);np.testing.assert_allclose(tb,T[:3,3],atol=1e-10)
identities=[]
for fr,cr,fit in zip(plan['frames'],binding['frames'],r['frames']):
 g=json.loads(Path(fr['geometry_path']).read_text());ca=json.loads(Path(cr['canonical_path']).read_text())
 assert hashlib.sha256(Path(fr['geometry_path']).read_bytes()).hexdigest()==fr['geometry_sha256']
 assert hashlib.sha256(Path(cr['canonical_path']).read_bytes()).hexdigest()==cr['sha256']
 identities.append({'geometry_path':fr['geometry_path'],'geometry_sha256':fr['geometry_sha256'],'canonical_path':cr['canonical_path'],'canonical_sha256':cr['sha256'],'source_stamp_ns':fr['stamp_ns'],'accepted_stamp_ns':fr['accepted_stamp_ns'],'accepted_joint_positions_rad':g['accepted_positions_rad'],'accepted_joint_positions_deg':np.degrees(g['accepted_positions_rad'][:6]).tolist(),'camera_fingerprint':fr['camera_model_fingerprint'],'message_records':{k:fit['identity'][k] for k in ['RGB_record','depth_record','accepted_record']}})
(D/'INPUT_IDENTITIES.json').write_text(json.dumps(identities,indent=2))
with (D/'common_corner_registration.csv').open('w',newline='') as out:
 w=csv.writer(out);w.writerow(['corner_id','camera0_x_m','camera0_y_m','camera0_z_m','camera1_x_m','camera1_y_m','camera1_z_m','fit_residual_x_mm','fit_residual_y_mm','fit_residual_z_mm','fit_residual_norm_mm'])
 for i,point0,point1,residual in zip(ids,p0,p1,f):w.writerow([i,*point0,*point1,*(1000*residual),1000*np.linalg.norm(residual)])
def stats(a):
 a=np.array(a);return {'n':len(a),'median_mm':float(np.median(a)),'p05_mm':float(np.percentile(a,5)),'p95_mm':float(np.percentile(a,95)),'mean_mm':float(np.mean(a))}
spacing=[]
by={v:i for i,v in enumerate(ids)}
for P in [p0,p1]:
 values={'horizontal':[],'vertical':[]}
 for i in ids:
  if i%11<10 and i+1 in by:values['horizontal'].append(1000*np.linalg.norm(P[by[i+1]]-P[by[i]]))
  if i+11 in by:values['vertical'].append(1000*np.linalg.norm(P[by[i+11]]-P[by[i]]))
 spacing.append({k:stats(v) for k,v in values.items()})
(D/'COMMON_NEIGHBOR_COMPARE.json').write_text(json.dumps({'same_common_corner_ids':ids,'columns_from_actual_detector_id_grid':11,'declared_spacing_comparison_only_mm':15.,'frames':spacing},indent=2))
check={'forward_and_inverse_rigid_residuals_match':True,'reverse_SVD_matches_inverse_transform':True,'raw_source_and_canonical_hashes_match':True,'accepted_stamp_and_joints_verified_in_analysis':True,'same_sdk_geometry_generation_verified_in_analysis':True,'message_duplicates_checked_byte_for_byte':True,'common_points':len(ids),'rigid_forward_RMS_mm':rms(f),'rigid_reverse_RMS_mm':rms(b),'scale_applied':1.0,'physical_commands':0,'handeye_fit_calls':0}
(D/'DELIVERABLE_CHECK.json').write_text(json.dumps(check,indent=2))
lines=['两帧无尺度深度与 RGB 角点刚体配准','',
'已固定真实大平移批首次 baseline 与 adaptive s17_j5。两帧曝光整数纳秒时间戳分别为 1795493227242773056 和 1795494566487032651；后者 J3 为19.951°。固定后只读取这两帧，没有追读随后新站。',
'',
'RGB 使用已封存 canonical source_uv 和 corner_ids，原像素载荷 SHA 与 bag 精确匹配；深度使用同曝光、对齐整流的16UC1和记录的米制尺度。两帧 SDK 几何指纹、代次、设备、K/D一致。ROI由实际角点凸包向内腐蚀5px获得，不使用15mm板尺寸推定空间范围。',
'',
'深度平面分别保留32778和25427个内点，平面内点深度法向残差RMS为0.396和0.450mm。共同76个角点的原source_uv射线与各自深度平面相交后，使用无尺度SVD刚体配准，RMS为0.189mm、p95为0.349mm。前后向矩阵和独立反向SVD复核一致。',
'',
'所有下表相对运动均表示相机1在相机0的camera_link坐标域中的位姿。平移向量差直接在该域比较；转角差是两旋转矩阵的相对角。没有相减跨主机时间戳。','',
'| 方法 | 相机平移 mm | 相机转角 ° | 相对深度平移向量差 mm | 相对深度旋转差 ° | 预测深度对应点RMS mm |',
'|---|---:|---:|---:|---:|---:|']
names={'depth_correspondences':'深度+RGB无尺度刚体','monocular_PnP':'单目PnP','joint_FK_deployed':'实测关节FK＋现用X','joint_FK_PARK':'实测关节FK＋冻结PARK X'}
for k,m in r['motions'].items():
 lines.append('| %s | %.3f | %.3f | %.3f | %.3f | %.3f |'%(names[k],m['translation_norm_mm'],m['rotation_deg'],m['versus_depth_translation_vector_difference_mm'],m['versus_depth_rotation_difference_deg'],m['predicting_depth_corner_positions_residual_mm']['rms']))
lines+=['','两帧在相同共同角点上的水平、垂直邻距中位数见COMMON_NEIGHBOR_COMPARE.json；约为15.08–15.14mm。15mm只在此项比较中使用，空间点重建和刚体配准都没有设置比例尺或做深度重缩放。','',
'这对冻结数据中，两种视觉重建的相对运动更接近，FK模型预测仍有约2.66–3.01mm平移向量差。该对照依赖SDK深度尺度、K、对齐、整流以及板平面假设，也依赖角点检测，不能当作独立量具真值或据此直接认定机械形变。它只覆盖这一次约9.14°的J3变化与相应约49mm相机位移。',
'',
'原始两份bag与几何文件保留原位；没有重新计算整份大bag SHA。INPUT_IDENTITIES.json保留精确消息与canonical绑定，两个frame_measurement.npz保存原角点射线交点与ROI；common_corner_registration.csv给出76点逐点残差。实际运行退出码0，stdout/stderr随档。']
(D/'REPORT.md').write_text('\n'.join(lines)+'\n')
hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in D.iterdir() if p.is_file() and p.name not in ['SHA256SUMS.json','evidence_index.json']}
(D/'SHA256SUMS.json').write_text(json.dumps(hashes,indent=2))
(D/'evidence_index.json').write_text(json.dumps({'directory':str(D),'files':hashes,'source_geometry_and_canonical':identities,'physical_commands':0,'handeye_fit_calls':0,'scope':'Read-only frozen two-frame measurement. No depth scaling or new handeye solving.'},indent=2))
print('verified',D,len(hashes),'files')
print('common spacing',spacing)
