"""Repeat file/field checks in a temporary SSD directory and generate the P0 audit report."""
import csv,hashlib,json,subprocess,sys,tempfile
from pathlib import Path
D=Path(__file__).resolve().parents[1];out=D/'scene_identity';read=lambda p:json.loads(p.read_bytes())
def main():
    s=read(out/'receipt.json');detail=read(out/'identity_fields.json');fixed=detail['actual_single_settle_fixture_scene_and_scope'];old=detail['original_A_source1562_r1583'];assert s['passed'] and all(s['checks'].values()) and not fixed['carries_current_motion_authority']
    dig={}
    with tempfile.TemporaryDirectory(dir=out,prefix='readback-') as tmp:
        target=Path(tmp);subprocess.run([sys.executable,'-B',str(D/'source_snapshot/scene_identity_audit.py'),'--output',str(target)],capture_output=True,check=True)
        for n in ['file_sha256.csv','identity_fields.json','receipt.json']:
            data=(out/n).read_bytes();assert (target/n).read_bytes()==data
            dig[n]=hashlib.sha256(data).hexdigest()
    with (out/'independent_readback.json').open('x') as f:json.dump(dict(all_three_outputs_byte_identical=True,sha256=dig,sim_queries=0,planner_queries=0),f,ensure_ascii=False,indent=2);f.write('\n')
    entries=[('原静态 A XML（同时核验 ZIP 内 scene/model.xml）',old['static_xml_sha256']),('source1562 来源清单',old['source1562_manifest_sha256']),('r1583 原 A 母模型',old['r1583_xml_sha256']),('E02-B carton 派生模型',detail['carton_source_chain']['carton_parent']),('当前有限工作台 MJCF',s['active_mjcf_sha256']),('MoveIt 碰撞 URDF',s['active_urdf_sha256']),('原 SRDF',s['active_srdf_sha256']),('原掌体 STL',detail['two_palm_assets']['original_sha256']),('带测量安装相机的掌体 STL',detail['two_palm_assets']['registered_sha256']),('Link7 指体 STL',detail['active_mesh_Link7']['mesh_sha256']),('Link8 指体 STL',detail['active_mesh_Link8']['mesh_sha256']),('测量手眼 YAML',detail['measured_wrist_camera']['calibration_sha256']),('OBSPOSE-03 沉降状态来源',s['settled_scene_source_sha256'])]
    lines=['# 场景与模型身份核查','','**P0 通过。** 已完成 %d 项核验、%d 次文件哈希对照，涉及 %d 个不同文件。父版本清单、声明的上游哈希、当前文件及结构字段均已读回；以独立临时目录重算后，三份主要输出逐字节相同。本项只确认模型与冻结证据的身份。'%(len(s['checks']),s['file_comparisons'],s['unique_files']),'','| 冻结来源 | SHA-256 |','| --- | --- |']+[('| %s | `%s` |'%(k,h))for k,h in entries]
    lines+=['','两个掌体 STL 在当前资产目录共存。MuJoCo 的 Grasp_base 网格与 MoveIt 的 Grasp_base 碰撞几何均解析到测量安装版；原文件保留作来源。两份 STL 都有 17,564 个三角面，3,804 个面的顶点发生变化，其他 13,760 个完整面记录逐字节相同。Link7、Link8 各有一个对应的碰撞网格，原图像纹理与侧面外观代理均可追溯。冻结纸盒物理碰撞几何 target_obb 的尺寸为 78.4 × 25.71 × 12.5 mm，模型质量 5.249125 g，目标有独立自由关节。','',
    '相机固定在 Link6。其姿态已与原手眼 YAML 的 tool0→camera_link 以及经过登记的掌体→相机 GL 矩阵核对。原图尺寸为 653 × 489，按冻结投影源码从原始焦距与主点参数还原的 fx、fy、cx、cy 分别为 395.768291、395.602756、324.996124、250.833984 px。此处没有新增相机标定。','',
    '## 两次固定安装契约','', '| 工况 | 契约 SHA-256 | 对应初始化场景 SHA-256 |','| --- | --- |',
    '| FIXTURE-02 原场景 | `%s` | `%s` |'%(fixed['original_contract_sha256'],fixed['original_scene_sha256']),
    '| OBSPOSE-03 实际沉降 | `%s` | `%s` |'%(fixed['settling_contract_sha256'],fixed['settling_scene_sha256']),'',
    'OBSPOSE-03 的 `fixed_fixture_binding.json` 与当次 `physically_settled_initial_state.json` 均指向第二份契约。契约的 previous_fixture 指向第一份契约。两份初始化场景的差异限于物理源组及初始参考 J1 增加 2.000000°。两份文件的 carton、固定基座安装件和独立有限工作台的形状、名义位姿、尺寸均逐项相同，模型文件哈希也相同。不同哈希同时保留。两份初始化场景中目标中心 z 都为 6.250000 mm，实际第 128 步的沉降状态为 5.885771 mm。后者来自独立沉降记录，父版 FCL 和端点研究的世界目标变换均与该记录一致。','',
    '原 SRDF 明确列出 29 对机器人碰撞排除。原生矩阵前后逐对比较，唯一新增的是固定基座 base_link 与安装件 observed_support，总数为 30。有限工作台 carton_work_support 对运动连杆和夹指保持碰撞检查。原 MJCF 还保留 world–Link1 的相邻装配排除。','',
    'OBSPOSE-03 契约在 2026-11-22 09:32:53 UTC 签发，仅授权当次受守卫的固定参考沉降，09:42:53 UTC 到期。第一份契约的截止时间为 2026-11-20 00:00 UTC。它们支持历史场景追溯，当前运动许可须独立判定。','',
    '逐文件绝对路径、符号链接解析结果、大小、哈希依据和复算哈希见 `scene_identity/file_sha256.csv`。精确位姿、几何及两份契约的逐字段差异见 `identity_fields.json`。使用 `python3 -B source_snapshot/scene_identity_audit.py --output <空目录>` 可重新生成相同核查表和回执。P0 全程没有物理步、规划调用、渲染、推理或硬件连接。']
    (D/'reports/场景与模型身份核查.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':main()
