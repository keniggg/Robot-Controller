"""Seal approved paired deployment, rollback references and a verified Word log update."""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import json,hashlib,shutil,os,zipfile,html,xml.etree.ElementTree as E
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent;M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');O=M/'handeye_pair_deployment_20261124_a01';B=M/'handeye_pair_deployment_20261124_a01_before';A=M/'handeye_pair_deployment_20261124_a01_after'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
pointer=read(O/'ONLINE_READBACK.json');assert sha(pointer['path'])==pointer['sha256'];v=read(pointer['path']);assert v['status']=='online_pair_static_readback_passed';bundle=read(P/'BUNDLE.json');D=Path(bundle['pair_dir']);S=Path(bundle['simulation_dir']);files=read(O/'persistent_files.json')
for p,h in bundle['files'].items():assert sha(p)==h,p
for p,d in files.items():assert sha(p)==d['after_sha256'] and sha(d['backup'])==d['before_sha256']
shutil.copy2(P/'board_reference_comparison.json',O/'static_readback_a02/board_reference_comparison.json');measure=read(P/'board_reference_comparison.json')
copied={}
for src in [P,D,S]:
 for f in src.rglob('*'):
  if not f.is_file() or '__pycache__' in f.parts or f.suffix=='.pyc':continue
  dest=O/'deployed_sources'/src.name/f.relative_to(src);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(f,dest);assert sha(f)==sha(dest);copied[str(f)]={'copy':str(dest.relative_to(O)),'sha256':sha(f)}
save(O/'SOURCE_INDEX.json',copied);date=datetime.now(timezone(timedelta(hours=-8))).isoformat();before=read(B/'inventory.json');after=read(A/'inventory.json')
text=f'''# 新手眼与配套运动学修正已加载

时间：{date}（美国洛杉矶 UTC-08:00）。用户授权：“批准，并且使用新手眼＋配套运动学修正”。

## 实际结果

已在 Gen36 当前 ROS 栈成对加载新 URDF 和手眼文件，并保存到当前正式工作树的版本目录，最新启动入口也指向此版本。未改控制器/固件零位、SDK编码、速度、碰撞门限、温度策略或抓取算法。

|文件|绝对路径|SHA256|
|---|---|---|
|URDF|{D/'current_assembly_effective78.urdf'}|{bundle['identity']['model_sha256']}|
|手眼|{D/'current_assembly_effective78_eye_on_hand.yaml'}|{bundle['identity']['handeye_sha256']}|

配套身份：{bundle['pair_sha256']}。本地 MuJoCo 服务为 http://127.0.0.1:8003，新 XML SHA256={bundle['simulation_model_sha256']}；原8002服务与旧模型文件保留供回退。WSL CUDA预测地址保持原值，未重启Windows/WSL监听器。

最新完整启动入口：{W/'.runtime/start_full_latest_gen36_20261016.sh'}。其模型选择来自 {W/'.runtime/full_startup_candidate/candidate_pair_and_simulation.launch'}。该入口启动新配套仿真用户服务，再沿原Gen36流程启动；不新增冷启动扫描。

## 实际加载证据

ROS `/robot_description` 哈希与新URDF一致；`tool0 <- camera_link` 等于新手眼矩阵。实测关节下的 RSP TF、独立Python FK和MoveIt `/compute_fk` 一致，最大矩阵元素差分别 {v['tf_fk_max_abs_error']:.3g}、{v['moveit_fk_max_abs_error']:.3g}，手眼读回差 {v['handeye_matrix_max_abs_error']:.3g}。这是加载一致性，不是物理TCP定位精度。

模型切换后选择代次为2，保持 unknown / observe_return：初始视角足够时仍沿原共用抓取执行器，原算法需要补视时才进入补视。旧计划/冻结测量没有移入新代次。

驱动、硬件接口、相机、GUI PID保持：{json.dumps(v['retained_pids'],ensure_ascii=False)}。驱动周期与实际SDK控制参考逐项一致，两个轨迹控制器保持running，使能确认仍为CONFIRMED。未发起 `/grasp/start`、运动、夹爪、抬升或失能命令。

从新代次取得64条满足原质量和静止规则的相机观测，保存8组原始RGB-D与实际关节、SDK参考。当前同一静止视角的板中心相对新标定训练参考最大差 {measure['max_centre_mm']:.3f} mm；这不是独立外部测量，不代替新参数下的大跨度运动、TCP或完整抓取验收。

离线：187姿态URDF等价核对与187姿态MJCF差分核对通过，原MuJoCo夹爪契约通过，验证期间mj_step=0。MJCF旧有绝对TCP/坐标域局限保留，未冒充URDF与MJCF绝对几何完全等价；质量、惯性、摩擦、控制增益和期限未改变。

## 留存过程记录

首次切换在旧感知进程正常退出超过5秒观察界限时停止，当时未写任何新参数；FAILURE.json及退出码1保留。之后独立确认旧感知已退出，按CONTINUATION_CONSUMED.json继续同一次授权，没有重复下发退出或动作。首次静止审计因纳秒字符串与整数比较TypeError而在采集前结束，原错误保留在static_readback/ATTEMPT_NOT_COMPLETED.json；修正审计解析后另存a02，未改变运行参数或纳秒原值。

## 证据

- static_readback_a02/runtime_verification.json、evidence.bag、board_observations.json：当前加载和原始观测。
- parameters.before.json、control_reference.before.json、planning_scene.before_full.rosmsg：切换前参数、参考和完整场景。
- persistent_files.json、persistent_backups/：两份启动指向的原字节、权限、修改前后哈希。
- events.json、events.continued.json、SWITCH_PLAN.json、ONLINE_READBACK.json：切换顺序与核验。
- SOURCE_INDEX.json：部署源码与配置副本及SHA256。

目前为新参数已启用、静止读回通过；抓取任务等待目标，新参数下抓取和抬升尚未验证。旧成功记录仍按用户要求仅作历史参考。
'''
(O/'REPORT.md').write_text(text)
rollback='''# 配套回退说明（本轮未执行）

只能在任务空闲、无在途轨迹时按同样的模型消费者刷新流程成对回退，不单独换一个文件。

1. 读取 persistent_files.json，逐一核对当前启动文件等于 after_sha256，备份等于 before_sha256；若后续又有改动，停下审查，不覆盖或删除。
2. 先关闭新任务/规划入口，仅刷新模型消费者；不重启驱动、硬件接口或控制器，不发送失能、PREPARE或运动命令。
3. 按原字节及mode恢复两份persistent_backups文件，恢复parameters.before.json中的robot_description、handeye、仿真URL8002与两处审计路径。旧模型和旧手眼文件一直未修改；旧8002服务保留，须核对实际身份。
4. 刷新RSP、唯一手眼静态TF发布者、MoveGroup、gateway、感知和任务缓存，建立新的选择代次和输入截点，不复用旧计划。不要启动包含driver的完整bringup来刷新模型。
5. 对照control_reference.before.json确认驱动PID、epoch和SDK参考未变，以实际TF和/compute_fk核对旧模型及手眼身份。全部核对后才恢复任务接收。

新用户服务名称：alicia-current-assembly-model-consumers-20261124.service 与 alicia-current-assembly-simulation-20261124.service。它们不包含机械臂驱动。只有相应消费者已完成替换、且确认没有继续使用其模型时才收尾；不得停止包含驱动/HW的原ROS core unit。
'''
(O/'ROLLBACK.md').write_text(rollback)
doc=M.parent/'文档/实验运行日志.docx';oldhash=sha(doc);backup=O/'实验运行日志.before_deployment_receipt.docx';shutil.copy2(doc,backup);assert sha(backup)==oldhash;assert not (doc.parent/('~$'+doc.name)).exists()
with zipfile.ZipFile(doc) as z:assert z.testzip() is None;entries=[(i,z.read(i.filename)) for i in z.infolist()];comment=z.comment
xml=next(data for info,data in entries if info.filename=='word/document.xml').decode('utf-8');E.fromstring(xml);assert 'xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"' in xml
paragraphs=['新手眼＋配套运动学修正在线启用 '+date,'用户已批准成对使用。新模型SHA256：'+bundle['identity']['model_sha256']+'；新手眼SHA256：'+bundle['identity']['handeye_sha256'],'Gen36当前参数、TF、MoveIt FK及本地8003仿真身份已逐项读回一致；最新Gen36启动指向也已更新。','原驱动27323、硬件接口27324、相机27344、GUI27377未重启，SDK参考和驱动周期未变，控制器保持running。本轮没有抓取或动作、没有失能命令，也未改固件或控制器零位。','新代次2保持unknown/observe_return，已保存8组切换后的原始RGB-D和实际反馈。当前静止板中心相对训练参考最大差%.3f mm；不等同于绝对TCP精度或新参数抓取通过。'%measure['max_centre_mm'],'新参数已启用、静止读回通过，当前等待目标。旧成功记录仅作历史参考；完整抓取和抬升待实际验证。','部署回执：'+str(O/'REPORT.md')+'；回退说明：'+str(O/'ROLLBACK.md')]
extra=''.join('<w:p><w:r><w:t xml:space="preserve">'+html.escape(t)+'</w:t></w:r></w:p>' for t in paragraphs);pos=xml.rfind('<w:sectPr');pos=pos if pos>=0 else xml.rfind('</w:body>');assert pos>0;new=(xml[:pos]+extra+xml[pos:]).encode();E.fromstring(new);tmp=O/'实验运行日志.after_deployment_receipt.docx'
with zipfile.ZipFile(tmp,'x') as z:
 z.comment=comment
 for info,data in entries:z.writestr(info,new if info.filename=='word/document.xml' else data)
with zipfile.ZipFile(tmp) as z:
 assert z.testzip() is None
 for info,data in entries:
  if info.filename!='word/document.xml':assert z.read(info.filename)==data
 assert str(O/'REPORT.md') in ''.join(E.fromstring(z.read('word/document.xml')).itertext())
assert sha(doc)==oldhash;os.chmod(tmp,doc.stat().st_mode&0o777);newhash=sha(tmp);os.replace(tmp,doc);assert sha(doc)==newhash
save(O/'WORD_UPDATE.json',dict(path=str(doc),before_sha256=oldhash,after_sha256=newhash,backup=str(backup),unrelated_members_unchanged=True,paragraphs_added=len(paragraphs)))
save(O/'DEPLOYMENT_COMPLETED.json',dict(status='applied_static_verified_grasp_unverified',time=date,model_sha256=bundle['identity']['model_sha256'],handeye_sha256=bundle['identity']['handeye_sha256'],pair_sha256=bundle['pair_sha256'],runtime_verification=pointer,report_sha256=sha(O/'REPORT.md'),rollback_sha256=sha(O/'ROLLBACK.md'),physical_motion_requested=False))
print('COMPLETED',O/'REPORT.md');print('Word updated and verified; new pair online, no grasp run')
