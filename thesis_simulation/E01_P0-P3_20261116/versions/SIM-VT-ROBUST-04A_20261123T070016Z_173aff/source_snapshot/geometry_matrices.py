"""Read frozen URDF/MJCF transforms as matrices. No simulator, renderer or FCL call."""
import csv, hashlib, importlib.util, itertools, json, sys
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
VERSIONS=ROOT.parent
R0=VERSIONS/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
R1=VERSIONS/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
R2=VERSIONS/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
R3=VERSIONS/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
OBS=VERSIONS/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
INPUTS={}
INDICES={}
JOINTS=['Joint%d'%i for i in range(1,7)]+['left_finger','right_finger']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def checked(root,rel):
    if root not in INDICES:
        INDICES[root]=dict((z.split('  ',1)[1],z.split('  ',1)[0]) for z in (root/'SHA256SUMS').read_text().splitlines() if z.strip())
    p=root/rel;dig=sha(p);assert INDICES[root][rel]==dig,p
    INPUTS[str(p)]=dig;return p
def getj(p):return json.loads(p.read_text())
def putj(p,v):p.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def qhash(a):return hashlib.sha256(np.array(a,dtype='<f8').tobytes(order='C')).hexdigest()
def v(s):return np.fromstring(s,sep=' ')
def trans(R=None,t=(0,0,0)):
    m=np.eye(4)
    if R is not None:m[:3,:3]=R
    m[:3,3]=t
    return m
def rodrigues(axis,q):
    axis=np.asarray(axis,dtype=float);assert abs(np.linalg.norm(axis)-1.)<1e-12
    a,b,c=axis;K=np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])
    return np.eye(3)+np.sin(q)*K+(1.-np.cos(q))*(K@K)
def rotation(quat):
    w,x,y,z=np.array(quat,dtype=float)/np.linalg.norm(quat)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def mjpose(e):return trans(rotation(v(e.get('quat','1 0 0 0'))),v(e.get('pos','0 0 0')))
def urpose(e):
    roll,pitch,yaw=v(e.get('rpy','0 0 0'))
    R=rodrigues([0,0,1],yaw)@rodrigues([0,1,0],pitch)@rodrigues([1,0,0],roll)
    return trans(R,v(e.get('xyz','0 0 0')))
def apply(T,p):return p@T[:3,:3].T+T[:3,3]
def positional(q):return np.asarray(q,dtype=np.double).tolist()
def verified_joint_limits(m,u):
    """Joint position and position-servo input are distinct domains."""
    assert m.find('compiler').get('angle')=='radian'
    ranges=[]
    for name in JOINTS:
        j=m.find('.//worldbody//joint[@name="%s"]'%name)
        u_limit=u.find('joint[@name="%s"]/limit'%name)
        servo=m.find('actuator/position[@joint="%s"]'%name)
        xy=v(j.get('range'))
        assert np.array_equal(xy,[float(u_limit.get(k)) for k in ['lower','upper']])
        assert servo.get('ctrllimited')=='true'
        cmd=v(servo.get('ctrlrange'))
        ranges.append((xy,cmd))
    return ranges
def record_joint_positions(q8,ranges):
    values=[]
    for i,(value,(position,command)) in enumerate(zip(q8,ranges)):
        values.append(dict(joint=JOINTS[i],index=i,unit='rad' if i<6 else 'm',q=float(value),
          mechanical_lo=float(position[0]),mechanical_hi=float(position[1]),
          mechanical_margin_lo=float(value-position[0]),mechanical_margin_hi=float(position[1]-value),
          within_mechanical_bounds=bool(position[0]<=value<=position[1]),
          servo_reference_lo=float(command[0]),servo_reference_hi=float(command[1]),within_servo_domain_if_used_as_command=bool(command[0]<=value<=command[1])))
    return values
class StaticGeometry:
    def __init__(self,target):
        xf=checked(R0,'models/frozen_scene/model.xml');uf=checked(R0,'models/research/observed_state_measured_camera_collision.urdf')
        self.m=ET.parse(xf);self.u=ET.parse(uf);self.target=trans(rotation(target[3:]),target[:3])
        self.ident={'mjcf':sha(xf),'urdf':sha(uf)}
        self.joint_ranges=verified_joint_limits(self.m,self.u)
        self.G=getj(checked(R1,'geometry/pose_geometry_inputs.json'))
        self.cam=self.m.find('.//body[@name="Link6"]/camera[@name="unknown_rgbd"]')
        assert self.cam.get('mode')=='fixed' and np.max(abs(mjpose(self.cam)-self.G['T_Link6_cameraGL_verified']))<1e-14
        assert np.array_equal(self.G['T_cameraGL_opticalCV'],np.diag([1.,-1.,-1.]))
        C=self.cam;w,h=map(int,C.get('resolution').split());sensor=np.float32(v(C.get('sensorsize'))).astype(float)
        foc=np.float32(v(C.get('focal'))).astype(float)*[w,h]/sensor
        pp=np.float32(v(C.get('principal'))).astype(float)*[w,h]/sensor
        self.intr=[*foc,(w-1)/2.-pp[0],(h-1)/2.+pp[1],w,h]
        assert np.array_equal(self.intr,self.G['intrinsics_fxfycxcywh'])
        self.nearfar=self.G['near_far_m']
        pr=checked(R0,'source_snapshot/native/reappear_geometry.py')
        spec=importlib.util.spec_from_file_location('frozen_outline',str(pr));self.clip=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.clip)
        box=self.m.find('.//geom[@name="carton_side_proxy"]');skin=self.m.find('.//skin[@name="carton_top_skin"]');bone=skin.find('bone')
        assert box.get('type')=='box' and len(skin.findall('bone'))==1 and bone.attrib==dict(body='diagnostic_target',bindpos='0 0 0',bindquat='1 0 0 0',vertid='0 1 2 3',vertweight='1 1 1 1')
        sides=apply(mjpose(box),np.array(list(itertools.product((-1.,1.),repeat=3)))*v(box.get('size')))
        self.world=apply(self.target,np.concatenate((sides,v(skin.get('vertex')).reshape(4,3))))
        self.names=['Link%d'%i for i in range(1,9)]
    def fk(self,q8):
        states=dict(zip(JOINTS,q8)); mt={};parent=self.m.find('worldbody')
        for i,label in enumerate(self.names):
            if i<6:
                chainparent=parent; prior=np.eye(4) if i==0 else mt[self.names[i-1]]
            else:
                chainparent=self.m.find('.//body[@name="Link6"]');prior=mt['Link6']
            node=chainparent.find('body[@name="%s"]'%label);j=node.find('joint');kind=j.get('type','hinge')
            assert j.get('name')==JOINTS[i] and j.get('ref','0')=='0'
            axis=v(j.get('axis'));pivot=v(j.get('pos','0 0 0'));q=states[j.get('name')]
            move=trans(rodrigues(axis,q)) if kind=='hinge' else trans(t=axis*q)
            assert kind in ('hinge','slide') and abs(np.linalg.norm(axis)-1)<1e-12
            mt[label]=prior@mjpose(node)@trans(t=pivot)@move@trans(t=-pivot);parent=node
        ut={'base_link':np.eye(4)};nxt=list(self.u.findall('joint'))
        while nxt:
            current=[n for n in nxt if n.find('parent').get('link') in ut];assert current
            for n in current:
                joint=n.get('name');typ=n.get('type');U=ut[n.find('parent').get('link')]@urpose(n.find('origin'))
                if typ!='fixed':
                    axis=v(n.find('axis').get('xyz'));q=states[joint];assert typ in ('revolute','prismatic')
                    U=U@(trans(rodrigues(axis,q)) if typ=='revolute' else trans(t=axis*q))
                ut[n.find('child').get('link')]=U;nxt.remove(n)
        tool=self.u.find('joint[@name="Grasp2tool"]');palm=self.u.find('joint[@name="Joint6_to_gripper_base"]')
        assert tool.get('type')=='fixed' and palm.get('type')=='fixed' and np.array_equal(urpose(palm.find('origin')),np.eye(4))
        tool_offset=urpose(tool.find('origin'))
        markers=[g for g in self.m.findall('.//body[@name="Link6"]/geom') if g.get('pos') and np.array_equal(mjpose(g),tool_offset)]
        assert len(markers)==1 and markers[0].get('contype')==markers[0].get('conaffinity')=='0'
        mt['tool0']=mt['Link6']@tool_offset;mt['Grasp_base']=mt['Link6'].copy()
        return mt,ut
    def sample(self,role,condition,q8,index,identity):
        mt,ut=self.fk(q8);camgl=mt['Link6']@mjpose(self.cam);cv=camgl@trans(np.diag([1.,-1.,-1.]))
        dist=float(np.linalg.norm(cv[:3,3]-self.target[:3,3]));direction=self.target[:3,:3].T@(cv[:3,3]-self.target[:3,3])/dist
        optical_axis_target=self.target[:3,:3].T@cv[:3,2]
        xyz=(self.world-cv[:3,3])@cv[:3,:3];z=xyz[:,2]
        assert z.min()>self.nearfar[0] and z.max()<self.nearfar[1]
        fx,fy,cx,cy,w,h=self.intr;uv=xyz[:,:2]/z[:,None]*[fx,fy]+[cx,cy]
        hull=self.clip.outline(uv.tolist());clipped=self.clip.crop(hull,w,h)
        full=self.clip.area(hull);inside=self.clip.area(clipped);ratio=inside/full
        names=['tool0','Grasp_base','Link7','Link8']
        return dict(state=role,condition=condition,trajectory_index=index,q8=positional(q8),q8_order=JOINTS,
           q8_units=['rad']*6+['m']*2,q8_sha256_f64le=qhash(q8),q8_identity_basis=identity,model_sha256=self.ident,
           joint_limits=record_joint_positions(q8,self.joint_ranges),
           semantics='static matrix arithmetic from frozen assets; no physical step, camera exposure or collision observation',
           transform_convention='T_world_from_frame, homogeneous 4x4; distance m, angles rad. MJCF world is base_link frame.',
           mjcf_world_transforms={r:mt[r].tolist() for r in names},urdf_world_transforms={r:ut[r].tolist() for r in names},
           mjcf_minus_urdf_translation_norm_m={r:float(np.linalg.norm(mt[r][:3,3]-ut[r][:3,3])) for r in names},
           tool_and_finger_landmarks='tool0 fixed frame and Link7/Link8 body-frame origins; no inferred pad surfaces or work centre',
           target_world_from_carton=self.target.tolist(),camera_world_from_gl=camgl.tolist(),camera_world_from_optical_cv=cv.tolist(),
           camera_origin_world_m=cv[:3,3].tolist(),camera_optical_rotation_to_world=cv[:3,:3].tolist(),
           optical_forward_axis_carton_frame=optical_axis_target.tolist(),view_direction_carton_to_camera_in_carton=direction.tolist(),
           target_center_distance_m=dist,target_center_axial_z_m=float((self.target[:3,3]-cv[:3,3])@cv[:3,2]),
           camera_intrinsics=dict(fx=fx,fy=fy,cx=cx,cy=cy,width_px=w,height_px=h,near_far_m=self.nearfar),
           full_polygon_uv_px=hull,in_frame_polygon_uv_px=clipped,target_vertex_min_depth_m=float(min(z)),target_vertex_max_depth_m=float(max(z)),
           full_projected_area_px2=full,in_frame_projected_area_px2=inside,in_frame_fraction=ratio,
           projected_bbox_uvuv_px=np.r_[uv.min(0),uv.max(0)].tolist(),
           projection_definition='12 vertices of frozen visible side box and printed face; convex outline clipped against [-0.5,w-0.5] by [-0.5,h-0.5], no occlusion, appearance or depth readback')
def main():
    # Supervisor supplies an explicit P2 PASS before invoking this script.
    if sys.argv[1:]!=['--p2-approved']:raise SystemExit('P2 authorization required')
    receipt=ROOT/'restored_state/restore_receipt.json';p2=getj(receipt)
    assert p2['p2_pass'] is True
    obs=getj(checked(OBS,'audit/init/independent_camera_settled/observed_start.json'))
    restored=np.array(p2['q8'],dtype=float);assert np.array_equal(restored,obs['qpos'][:8])
    path=checked(R2,'candidate_paths/B/trajectory.npz');q=np.load(path)['ref']
    legs=getj(checked(R2,'candidate_paths/legs.json'))['candidates']['B'];assert sha(path)==legs['trajectory_sha256'] and len(q)==37617
    restored_target=np.asarray(p2['carton_free_qpos']);assert np.array_equal(restored_target,obs['carton_free_qpos'])
    parent_code=checked(VERSIONS/'SIM-VT-ROBUST-04_20261123T063323Z_79d93a','source_snapshot/geometry_matrices.py');assert sha(parent_code)=='65ef45bd9c07f3ad6d2952ee40c0065920949cfeff58e6d6eca600dc97fb809f'
    geometry=StaticGeometry(restored_target);assert geometry.ident['mjcf']==obs['model_sha256']
    source=geometry.sample('SOURCE','S',restored,None,'restored_state/restore_receipt.json#q8')
    assert np.max(abs(np.array(source['camera_origin_world_m'])-obs['camera_world_pos_m']))<1e-12
    assert np.max(abs(np.array(source['camera_optical_rotation_to_world'])-np.array(obs['camera_optical_rotation_to_base']).reshape(3,3)))<1e-12
    history=checked(R3,'path_binding/historical_stations.csv')
    with history.open(encoding='utf-8-sig') as f: archived={r['point']:r for r in csv.DictReader(f)}
    allrows=[source];pairs=[]
    output=ROOT/'state_readback';putj(output/'geometry_source.json',source)
    stages=[('A',31681,'leg0_A'),('W',33764,'leg1_W'),('B',36950,'hold_B')]
    for role,i,key in stages:
        nominal=q[i].copy();assert np.array_equal(nominal,legs['waypoints_q8'][len(pairs)])
        hybrid=np.r_[nominal[:6],restored[6:]]
        n=geometry.sample(role,'N',nominal,i,'ROBUST-02 candidate_paths/B/trajectory.npz#ref[%d,:]'%i)
        s=geometry.sample(role,'S',hybrid,i,'ROBUST-02 row %d arm + restored source measured slides'%i)
        assert np.allclose(n['in_frame_fraction'],float(archived[key]['offline_matrix_frustum_fraction']),rtol=0,atol=1e-12)
        assert n['in_frame_fraction']==s['in_frame_fraction'] and n['camera_world_from_optical_cv']==s['camera_world_from_optical_cv']
        shifts={}
        for frame in ['tool0','Grasp_base','Link7','Link8']:
            mat='mjcf_world_transforms';mn=np.array(n[mat][frame]);ms=np.array(s[mat][frame])
            assert np.array_equal(mn[:3,:3],ms[:3,:3])
            shift=ms[:3,3]-mn[:3,3];norm=float(np.linalg.norm(shift))
            expected=0 if frame in ['tool0','Grasp_base'] else abs(hybrid[6 if frame=='Link7' else 7]-nominal[6 if frame=='Link7' else 7])
            assert abs(norm-expected)<2e-16
            shifts[frame]={'world_delta_m':shift.tolist(),'norm_um':1e6*norm}
        pairs.append(dict(role=role,trajectory_index=i,nominal_sha256=n['q8_sha256_f64le'],source_finger_sha256=s['q8_sha256_f64le'],camera_elementwise_equal=True,projection_equal=True,frame_translation_delta=shifts,archived_projection_abs_diff=abs(n['in_frame_fraction']-float(archived[key]['offline_matrix_frustum_fraction']))))
        target=ROOT/('pose_'+role);putj(target/'geometry_N.json',n);putj(target/'geometry_S.json',s);allrows.extend((n,s))
    flat=[]
    for x in allrows:
        flat.append(dict(state=x['state'],condition=x['condition'],row=x['trajectory_index'],q8_f64le_sha256=x['q8_sha256_f64le'],q8=json.dumps(x['q8']),
            tool0_xyz_m=json.dumps(np.array(x['mjcf_world_transforms']['tool0'])[:3,3].tolist()),Link7_xyz_m=json.dumps(np.array(x['mjcf_world_transforms']['Link7'])[:3,3].tolist()),Link8_xyz_m=json.dumps(np.array(x['mjcf_world_transforms']['Link8'])[:3,3].tolist()),
            optical_center_m=json.dumps(x['camera_origin_world_m']),optical_rotation_to_world=json.dumps(x['camera_optical_rotation_to_world']),view_unit_target_to_camera_in_target=json.dumps(x['view_direction_carton_to_camera_in_carton']),full_area_px2=x['full_projected_area_px2'],in_frame_area_px2=x['in_frame_projected_area_px2'],frustum_fraction=x['in_frame_fraction'],work_distance_m=x['target_center_distance_m']))
    with (output/'geometry_rows.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(flat[0]));w.writeheader();w.writerows(flat)
    all_limits=[]
    for obsrow in allrows:
        for slot in obsrow['joint_limits']:
            item={'state':obsrow['state'],'condition':obsrow['condition'],'q8_sha256':obsrow['q8_sha256_f64le']}
            item.update(slot);all_limits.append(item)
    assert len(all_limits)==56 and all(z['within_mechanical_bounds'] for z in all_limits)
    with (output/'geometry_joint_limits.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(all_limits[0]));w.writeheader();w.writerows(all_limits)
    putj(output/'geometry_audit.json',dict(status='PASS_STATIC_MATRIX_READBACK',p2_receipt_sha256=sha(receipt),rows=len(flat),joint_positions_checked=len(all_limits),all_q8_within_mechanical_bounds=True,model_joint_ranges_verified_both_models=True,query_rows_outside_servo_input_if_misused=sum(not z['within_servo_domain_if_used_as_command'] for z in all_limits),parents=INPUTS,stage_pairs=pairs,q8_sha256_convention='SHA-256 over 8 contiguous IEEE-754 binary64 little-endian values',source_target='ROBUST04A restore_receipt.carton_free_qpos verified against sealed observed_start.carton_free_qpos',matrix_units='m; joint revolute rad, slider m',new_physics=0,new_mjdata=0,new_forward=0,new_fcl=0,new_rgbd=0,new_render=0,hardware=0))
    text=['# 几何与投影','',
          '从已恢复的源八轴和方案 B 的三个冻结构型，分别用原 MJCF 与原 MoveIt 碰撞 URDF 做静态矩阵复算。源使用实测八轴；N 使用整行冻结参考，S 保留该行六个转轴并代入源实测双指。各行都记录八个小端 binary64 数值的 SHA-256。','',
          '|姿态|方法 B 行|模型投影完整面积 px²|入画面积 px²|入画比例|光心至目标中心 mm|',
          '|---|---:|---:|---:|---:|---:|']
    for r in flat:
        if r['state']!='SOURCE' and r['condition']!='N':continue
        text.append('|%s|%s|%.3f|%.3f|%.5f%%|%.3f|'%(r['state'],r['row'] if r['row'] is not None else '源实测',r['full_area_px2'],r['in_frame_area_px2'],100*r['frustum_fraction'],1000*r['work_distance_m']))
    text+=['','A、W、B 各自的 N/S 在相机位姿和投影上逐值一致。切换双指坐标时，固定安装在 Link6 的相机、手掌及 tool0 位置未变，左、右指体原点各平移约 0.453753、0.444224 µm，方向随臂构型旋转。Link7/Link8 对应指体坐标原点；工作垫几何定义不在本次测量范围。冻结 URDF 和 MJCF 的连杆原点描述精度不同，各行保留独立模型的两套矩阵以及位置差。','',
        '视向取目标中心指向光心的单位向量，在目标坐标系表达；另存相机光轴在目标系的方向。工作距离为光心至目标中心的欧氏距离，目标光轴深度单列。图像尺寸为 653×489，按原像素边界 −0.5 至宽/高减 0.5 裁切。完整投影由原外观侧面代理和顶部印刷面的 12 个顶点构成，结果表示理想视场几何覆盖。遮挡、RGB-D 曝光、预测锚点和动态反馈需要其他证据。','',
        '7 个静态状态共 56 个关节坐标均在两份模型一致的机械位置范围内。源及三组 S 的右指实测位置作为关节坐标合法，若用作位置伺服输入则超出上界 0.444224 µm。三组 N 的两指参考均在命令范围内。逐关节位置范围、单位、两侧余量和命令域单独保存在[限位表](../state_readback/geometry_joint_limits.csv)。本轮几何模块的控制写入为零。','', '源模型、眼在手安装、镜头内参、近远剪切、轨迹及原投影函数按父清单核对 SHA-256；源码只读取 XML、JSON、NPZ 和 CSV。每行保存完整/裁切多边形、矩阵和物理量单位。数值见[七行读回](../state_readback/geometry_rows.csv)与[几何复算回执](../state_readback/geometry_audit.json)。']
    (ROOT/'reports/几何与投影.md').write_text('\n'.join(text)+'\n')
if __name__=='__main__':main()
