"""06J isolated static source audit. Reads bounded named files; no simulator or XML API imports."""
import argparse
import csv
import hashlib
import itertools
import json
import math
import re
import struct
from collections import Counter
from functools import lru_cache
from html.parser import HTMLParser
from pathlib import Path

P='SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
A='SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
B='SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
F='SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
H='SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
R='SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
O='SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
C='SIM-VT-COLLISION-ALIGN-01_20261120T033747Z_3443d1'
U='SIM-REUSE-01_20261119T012026Z_3b8ebc'
CART='SIM-VT-CARTON-BIND-01_20261119T083830Z_b870d6'
MJ='models/stop_bench/'
W='source_snapshot/.worktrees/protocol-v3-upgrade/'
def sha(b): return hashlib.sha256(b).hexdigest()
def edit(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists():
        if path.read_bytes()!=data: raise ValueError('Previous output differs: '+str(path))
    else: path.write_bytes(data)
def jwrite(path,obj):
    edit(path,(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode())
def csv_write(path,rows):
    import io
    out=io.StringIO(newline='')
    cols=list(rows[0])
    writer=csv.DictWriter(out,fieldnames=cols)
    writer.writeheader();writer.writerows(rows)
    edit(path,out.getvalue().encode('utf-8-sig'))
def readcsv(b):return list(csv.DictReader(b.decode('utf-8-sig').splitlines()))
def require(val,msg):
    if not val: raise ValueError(msg)

class Tags(HTMLParser):
    """Lexical extraction from frozen markup. No model creation, includes, or external resources."""
    def __init__(self,raw):
        super().__init__(convert_charrefs=False);self.stack=[];self.records=[]
        self.feed(raw.decode());self.close()
        require(not self.stack,'unbalanced file')
    def handle_starttag(self,tag,attr):
        attr=dict(attr)
        self.records.append(dict(tag=tag,at=attr,parents=list(self.stack),line=self.getpos()[0]))
        self.stack.append((tag,attr.get('name','')))
    def handle_endtag(self,tag):
        require(self.stack.pop()[0]==tag,'unexpected closing tag '+tag)
    def find(self,tag,scope=None):
        return [r for r in self.records if r['tag']==tag and (scope is None or scope in r['parents'])]
    def named(self,tag,name):
        return next(r for r in self.find(tag) if r['at'].get('name')==name)
def nums(s):return [float(x) for x in s.split()]
def rquat(w,x,y,z):
    mag=math.sqrt(sum(v*v for v in [w,x,y,z]));w,x,y,z=[v/mag for v in [w,x,y,z]]
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
def product(a,b):return [[sum(x*y for x,y in zip(row,col)) for col in zip(*b)] for row in a]
def main(version_dir,out):
    dest=out/'model_sources'
    evidence=[]
    @lru_cache(None)
    def pins(folder):
        return {Path(name).as_posix():key for key,name in (line.split('  ',1) for line in (folder/'SHA256SUMS').read_text().splitlines() if '  ' in line)}
    def take(path,role,pack=None,expected=None,origin=None):
        path=Path(path);raw=path.read_bytes();digest=sha(raw);version=origin
        if version_dir in path.parents:
            rel=path.relative_to(version_dir);version=rel.parts[0]
            pin=pins(version_dir/version)[Path(*rel.parts[1:]).as_posix()]
            require(digest==pin,'manifest mismatch '+str(path))
        else:
            require(bool(expected),'external path without explicit reference hash')
        if expected:require(digest==expected,'reference mismatch '+str(path))
        if pack:edit(dest/pack,raw)
        evidence.append(dict(role=role,version=version,path=str(path),sha256=digest,bytes=len(raw),packaged_as='model_sources/'+pack if pack else ''))
        return raw
    def get(version,path,role,pack=None):return take(version_dir/version/path,role,pack)
    contract=json.loads(get(P,MJ+'scene_contract.json','bench scene authority','qualified_inputs/scene_contract.json'))
    bench_raw=get(P,MJ+'model.xml','bench MJCF source','qualified_inputs/model.xml')
    require(sha(bench_raw)==contract['model_sha256'],'bench contract model')
    bench=Tags(bench_raw)
    source=take(contract['source_model'],'carton scene ancestor','reference/carton_ancestor.xml',contract['source_sha256'])
    ancestor=Tags(source)
    lineage=json.loads(get(P,'geometry/source_hashes.json','PREP lineage','reference/prep_source_hashes.json'))
    registry={s['path']:s['sha256'] for s in lineage}
    urdf=get(R,'models/research/observed_state_measured_camera_collision.urdf','observed-state FCL URDF','reference/observed_state_measured_camera_collision.urdf')
    srdf=get(R,'models/research/alicia_original.srdf','robot exclusion source','reference/alicia_original.srdf')
    require(sha(srdf)==contract['source_srdf_sha256'],'srdf source')
    for rel,blob in [('models/research/alicia_original.srdf',srdf),('models/research/observed_state_measured_camera_collision.urdf',urdf)]:
        require(registry[str(version_dir/R/rel)]==sha(blob),'PREP lineage')
    get(P,'geometry/verify_range.py','historic FCL roster implementation','reference/verify_range.py.txt')
    get(P,'geometry/build_bench.py','ancestor scene selection source','reference/build_bench.py.txt')
    get(P,'geometry/compiled_identity.json','historical compiled semantic evidence','reference/historical_compiled_identity.json')
    get(P,'configs/planning_limit_provenance.json','planning derivative limits','reference/planning_limit_provenance.json')
    limits=readcsv(get(P,'geometry/joint_limits.csv','frozen joint reconciliation','reference/prep_joint_limits.csv'))
    pair_bytes=get(P,'geometry/pair_roster.csv','bench pair semantics','reference/pair_roster.csv');pairs=readcsv(pair_bytes)
    identity=json.loads(get(A,'audit/frozen_identity.json','06A frozen binding','reference/06A_frozen_identity.json'))
    range_ref=json.loads(get(P,'geometry/range_receipt.json','historical geometric summary','reference/prep_range.json'))
    shapes=get(F,'native_launcher_06f/shapes.bin','old native triangle/box stream (parent reference only)')
    require(sha(shapes)==range_ref['compiled_geometry_stream_sha256'],'shape stream')
    freeze=json.loads(get(H,'inputs/freeze.json','last signed state and planned pair roster','reference/06H_freeze.json'))
    require(identity['approved_pair_roster_hash']==sha(pair_bytes),'FCL roster')
    mesh=[]
    for m in bench.find('mesh',('asset','')):
        name=m['at']['file']
        raw=get(P,MJ+'assets/'+name,'bench geometry','qualified_inputs/assets/'+name)
        orig=get(R,'models/frozen_scene/assets/'+name,'parent geometry')
        mirror=get(A,'audit/frozen_parent/'+MJ+'assets/'+name,'06A immutable input copy')
        require(raw==orig==mirror and sha(raw)==contract['asset_sha256'][name]==identity['mesh_hash'][name],'mesh '+name)
        tris=struct.unpack_from('<I',raw,80)[0]
        require(len(raw)==84+50*tris,'STL framing '+name)
        mesh.append(dict(mesh=m['at']['name'],file=name,bytes=len(raw),triangles=tris,sha256=sha(raw),same_as_PREP_06A_and_ancestor=True))
    require(len(mesh)==10 and len(contract['asset_sha256'])==10,'mesh count')
    csv_write(dest/'mesh_inventory.csv',mesh)
    deriv=json.loads(get(C,'audit/research_triangle_urdf_build.json','URDF revision link','reference/urdf_derivation.json'))
    camreg=json.loads(get(O,'audit/camera_reuse.json','hand-eye source registration','reference/camera_registration.json'))
    mount=camreg['measured_mount']
    cal=mount['calibration']
    handeye=take(cal['path'],'recorded hand-eye calibration','reference/handeye.yaml',cal['sha256'],'20260929 calibration/OBSPOSE-02 pin')
    paired=take(deriv['original_production_urdf']['path'],'paired command URDF','reference/paired_command.urdf',deriv['original_production_urdf']['sha256'])
    require(sha(paired)==mount['paired_urdf']['sha256'] and sha(urdf)==deriv['generated_urdf']['sha256'],'command/observed model binding')
    measured=get(U,W+'simulation_validation/measured_camera.py','camera coordinate conversion code','reference/measured_camera.py.txt').decode()
    conv=[[0,0,-1],[-1,0,0],[0,1,0]]
    require('[[0,0,-1],[-1,0,0],[0,1,0]]' in measured and 'measured=palm_tool@handeye@conversion' in measured,'camera convention')
    calnums={k:float(v) for k,v in re.findall(r'^  (qw|qx|qy|qz|x|y|z): ([\-0-9.eE+]+)$',handeye.decode(),re.M)}
    command=Tags(paired); observed=Tags(urdf)
    origins=[command.find('origin',('joint',n))[0]['at'] for n in ('Joint6_to_gripper_base','Grasp2tool')]
    require(all(nums(o['rpy'])==[0.,0.,0.] for o in origins),'fixed grasp transform')
    p0=[sum(t) for t in zip(*[nums(o['xyz']) for o in origins])]
    p_expected=[p0[i]+calnums[c] for i,c in enumerate('xyz')]
    r_expected=product(rquat(*[calnums['q'+c] for c in 'wxyz']),conv)
    cam=bench.named('camera','unknown_rgbd')
    require(cam['at']==ancestor.named('camera','unknown_rgbd')['at'] and cam['parents'][-1]==('body','Link6'),'registered mount')
    r_xml=rquat(*nums(cam['at']['quat']))
    position_delta=max(abs(x-y) for x,y in zip(p_expected,nums(cam['at']['pos'])))
    rot_delta=max(abs(x-y) for xe,ye in zip(r_expected,r_xml) for x,y in zip(xe,ye))
    require(position_delta<1e-12 and rot_delta<1e-12,'independent transform check')
    require(command.find('mimic',('joint','left_finger'))[0]['at']['multiplier']=='-1' and not observed.find('mimic',('joint','left_finger')),'observed vs command')
    require(len(bench.find('position',('actuator','')))==8,'actuator count')
    by_name={r['joint']:r for r in limits}
    axes=[]
    for jnt in (r for r in bench.find('joint') if r['parents'][-1][0]=='body'):
        a=jnt['at'];n=a['name'];u=observed.find('limit',('joint',n))[0]['at'];servo=bench.named('position',n+'_act')['at']
        assert a==ancestor.named('joint',n)['at'] and servo==ancestor.named('position',n+'_act')['at']
        assert nums(a['range'])==[float(u['lower']),float(u['upper'])]==[float(by_name[n]['mj_lo']),float(by_name[n]['mj_hi'])]
        assert nums(servo['ctrlrange'])==[float(by_name[n]['ctrl_lo']),float(by_name[n]['ctrl_hi'])]
        axes.append(dict(joint=n,parent_body=jnt['parents'][-1][1],axis=a['axis'],type=a.get('type','hinge'),unit='m' if a.get('type')=='slide' else 'rad',model_range=a['range'],servo_ctrl_range=servo['ctrlrange'],joint_axis_force_range=a['actuatorfrcrange'],position_servo_force_range=servo['forcerange'],kp=servo['kp'],kv=servo['kv'],URDF_effort=u['effort'],URDF_velocity=u['velocity'],URDF_acceleration='not specified',source_line=jnt['line']))
    assert len(axes)==8
    csv_write(dest/'joint_actuator_semantics.csv',axes)
    source_default=get(B,'native_discrete_model/upstream_3.2.3/src/engine/engine_io.c','3.2.3 frozen default option definition','reference/engine_io.c.txt').decode()
    defaults={'timestep':'0.002','gravity[2]':'-9.81','solver':'mjSOL_NEWTON','iterations':'100','cone':'mjCONE_PYRAMIDAL'}
    for k,v in defaults.items():require(re.search(r'opt->'+re.escape(k)+r'\s*=\s*'+re.escape(v)+r';',source_default),'default '+k)
    eq=bench.find('joint',('equality',''))[0]['at'];ex=bench.find('exclude',('contact',''))
    require(eq['polycoef']=='0 -1 0 0 0' and eq['solref']=='0.004 1' and len(ex)==1,'equality/exclusion')
    geoms=bench.find('geom',('worldbody',''));active=[r for r in geoms if r['at'].get('contype','1')!='0' or r['at'].get('conaffinity','1')!='0']
    labels=[r['at'].get('mesh',r['at'].get('name')) for r in active]
    assert len(active)==len(set(labels))==17
    disabled={frozenset([r['at']['link1'],r['at']['link2']]) for r in Tags(srdf).find('disable_collisions')}
    expected=[]
    for i,j in itertools.combinations(range(17),2):
        x,y=labels[i],labels[j];pair=frozenset([x,y])
        if active[i]['at'].get('type')!='mesh' and active[j]['at'].get('type')!='mesh':
            kind='stationary_environment_pair'
        elif pair==frozenset(['base_link','fixed_base_mount_geom']):kind='fixed_base_to_its_mount'
        elif pair in disabled:kind='archived_SRDF_disable_collisions'
        else:kind='must_check'
        expected.append((i,j,x,y,kind))
    assert expected==[(int(q['i']),int(q['j']),q['a'],q['b'],q['relation']) for q in pairs]
    req=[(i,j,a,b) for i,j,a,b,k in expected if k=='must_check']
    assert req==[(x['i'],x['j'],x['a'],x['b']) for x in freeze['pairs']]
    kinds=dict(Counter(r['relation'] for r in pairs))
    jwrite(dest/'camera_chain.json',dict(roles=['Link6 to tool0 (paired URDF fixed joints)','tool0 to camera_link (recorded calibration)','camera_link to GL camera (frozen convention)'],calibration_frames=['tool0','camera_link'],source_transform=calnums,link6_tool0_translation_m=p0,conversion_rotation=conv,composed_translation_m=p_expected,composed_rotation=r_expected,mjcf_record=cam['at'],max_abs_translation_difference_m=position_delta,max_abs_rotation_matrix_difference=rot_delta,scope='static file arithmetic; no camera connection or fresh physical calibration',comparator_tolerance=1e-12))
    ancestor_cart=ancestor.named('geom','target_obb')['at'];anc_table=ancestor.named('geom','carton_work_support_geom')['at']
    require(not any(r['at'].get('name') in ('detected_support','diagnostic_target') for r in bench.find('body')),'unexpected target/support')
    bind=json.loads(get(CART,'configs/research_scene.json','original task carton registration','reference/carton_registration.json'))
    instance=bind['frozen_physics'];carton_physics=json.loads(take(instance['path'],'upstream carton physics reference','reference/carton_physics.json',instance['sha256']))
    assert nums(ancestor_cart['size'])==[.0392,.012855,.00625]
    retained={'body_and_inertial_records':[r for r in bench.records if r['tag'] in ('body','inertial')],'geoms':geoms,'native_active_geometry_labels':labels,'pair_policy_counts':kinds,'pair_roster_source_sha256':sha(pair_bytes),'mujoco_explicit_exclusions':ex,'srdf_disable_rows':len(disabled),'equality':eq,'model_option_tag':bench.find('option')[0]['at'],'engine_defaults_from_3_2_3':defaults,'fixed_mount':bench.named('geom','fixed_base_mount_geom')['at'],'boundaries':[r['at'] for r in active if r['at'].get('name','').startswith('boundary_')],'excluded_carton_task_workspace':{'ancestor_target':ancestor_cart,'ancestor_worktop':anc_table,'ancestor_target_body':ancestor.named('body','diagnostic_target')['at'],'ancestor_worktop_body':ancestor.named('body','detected_support')['at'],'ancestor_carton_physics_source':instance,'carton_or_worktop_in_selected_bench':False},'older_shapes_binary_sha256':sha(shapes),'new_shapes_confirmation':None,'new_compiled_semantics':None}
    jwrite(dest/'static_structure.json',retained)
    csv_write(dest/'source_files.csv',evidence)
    prescription={'namespace':'SIM-VT-ROBUST-06J/bench-requalification-source/v1','bench_inputs':{'model.xml':sha(bench_raw),**{'assets/'+m['file']:m['sha256'] for m in mesh}},'scene_contract_sha256':sha((version_dir/P/MJ/'scene_contract.json').read_bytes()),'fcl_policy_sha256':sha(pair_bytes),'observed_urdf_sha256':sha(urdf),'srdf_sha256':sha(srdf),'handeye_sha256':cal['sha256'],'basis':'exact static source bytes only'}
    prescription['source_recipe_sha256']=sha(json.dumps(prescription,sort_keys=True,separators=(',',':'),ensure_ascii=True).encode())
    prescription.update(source_recipe_hash_rule='hash sorted compact ASCII JSON of fields preceding source_recipe_sha256; exclude this rule and all subsequent status fields',new_mjb_sha256=None,new_runtime_model_identity=None,new_mjb_size_bytes=None,build_instance_id=None,new_run_state='NOT_BUILT',future_release_binding=['recipe and model build-input digests','approved compiler/library/toolchain/CPU/FP hashes and invocation','external compiler-accounting ledger and disposition','persisted output MJB length and SHA256, copied-byte recheck','structural readback and state, native FCL, proof/certificate identities','new release manifest, authorization domain, reviewer and witness'])
    require(prescription['scene_contract_sha256']==identity['scene_hash'],'scene identity')
    jwrite(dest/'new_model_identity_design.json',prescription)
    idx={s['role']:s['sha256'] for s in evidence}
    rows=[]
    def change(field,role,status,old,new,gate):
        rows.append(dict(item=field,source_role=role,source_sha256=idx[role],classification=status,archived_evidence=old,new_model_state=new,required_acceptance=gate))
    change('MJCF源码','bench MJCF source','REUSABLE','原始台架模型字节','按源字节固定','新构建须只引用所列XML、原10个STL和资格化库')
    change('10项STL','bench scene authority','REUSABLE','mesh_inventory.csv逐件列出并核验','保留几何输入','构建后核对网格缩放、面和顶点、顺序、坐标变换、凸包和FCL三角表示')
    change('场景契约/外部边界','bench scene authority','REBOUND_REQUIRED','安装板与6个边界盒','沿用文本并待核已编译位姿和尺寸','核验17个碰撞几何和固定拓扑')
    change('有限工作台/carton','carton scene ancestor','REUSABLE','母场景含目标、承托台及外观','台架显式排除两物体','出现在新台架即拒绝。不得将方法B路径附加到单轴台架')
    change('URDF/实际双指导入','observed-state FCL URDF','REBOUND_REQUIRED','研究URDF绑定实测碰撞网格，去除左指mimic','实际双指均需独立表达','保持生产URDF身份及两个实际指位，重核静态FCL')
    change('双指动力学联动','bench MJCF source','REBOUND_REQUIRED','MJCF equality及8路位置伺服','编译后重新核定','比对eq_obj/eq_data、solref、限位、求解关系')
    change('手眼和相机安装','recorded hand-eye calibration','REBOUND_REQUIRED','原手眼YAML与已配对URDF；camera_chain.json','源姿态复算通过，编译值待验','重查Link6相机附着、光心和掌部实际碰撞网格')
    change('SRDF及台架配对','bench pair semantics','REBOUND_REQUIRED','136行配对语义已核对','85个应检对的最终编译映射待验','对齐索引与图元，不新增豁免')
    change('位置伺服和关节限位','bench MJCF source','REBOUND_REQUIRED','6转动2滑轨、8路伺服','逐关节源字段已核对','复核qpos/dof/actuator映射、kp/kv及力限制和单位')
    change('积分器/默认参数','3.2.3 frozen default option definition','REBOUND_REQUIRED','implicitfast、2ms、Newton；默认重力-9.81','静态来源已绑定，运行值待验','核对库哈希、求解器默认参数、浮点及数值环境')
    change('编译三角流与局部几何','old native triangle/box stream (parent reference only)','RECOMPUTE_REQUIRED','旧shapes.bin仅作对照','新流未生成','提取新流并核拓扑与字节，重作85对局部几何覆盖')
    change('旧MJB身份','06A frozen binding','INVALID_UNDER_NEW_IDENTITY','06A源码身份与历史内存MJB摘要分列','新MJB哈希为空','只对经另行授权而持久化的新文件独立计算散列')
    change('候选worker和发布身份','last signed state and planned pair roster','REBOUND_REQUIRED','旧状态和证书由旧候选绑定','未签发新发布或授权','静态预检后独立重审发布身份、计数、信任与期限')
    csv_write(out/'model_identity_change_matrix.csv',rows)
    summary=dict(status='STATIC_RECIPE_VERIFIED',source_files_checked=len(evidence),model_source_sha256=sha(bench_raw),source_recipe_sha256=prescription['source_recipe_sha256'],stl_files=len(mesh),active_geometry=len(active),pair_count=len(expected),pair_classes=kinds,joints=len(axes),servos=len(bench.find('position',('actuator',''))),camera_translation_error_m=position_delta,camera_rotation_error=rot_delta,scene_has_carton=False,scene_has_carton_worktop=False,new_mjb_sha256=None,physics_engine_loaded=False)
    jwrite(dest/'static_audit_receipt.json',summary);print(json.dumps(summary))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--versions',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();main(args.versions.resolve(),args.output.resolve())
