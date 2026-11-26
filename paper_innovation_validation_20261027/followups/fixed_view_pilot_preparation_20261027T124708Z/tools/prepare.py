"""One-shot, local-only preparation; never execute archived entrypoints."""
from pathlib import Path
import hashlib, json, os, shutil, sys, datetime
sys.excepthook=sys.__excepthook__
F=Path(__file__).resolve().parents[1]
ROOT=F.parents[1]
OLD=F.parent/'relocation_offline_readiness_20261027T112337Z'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):
    p.parent.mkdir(parents=True,exist_ok=True)
    p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def inventory():
    out={}
    for p in sorted(ROOT.rglob('*')):
        if F in p.parents or not p.is_file():continue
        if p.is_symlink():raise ValueError('unexpected historical alias '+str(p))
        s=p.stat();out[str(p)]=dict(sha256=sha(p),bytes=s.st_size,identity=[s.st_dev,s.st_ino,s.st_mtime_ns,s.st_ctime_ns])
    return out
def main():
    for name in ('sources','checks','logs','runs','diffs','src','tests','config','failures'):(F/name).mkdir(exist_ok=True)
    if (F/'checks/history_before.json').exists():raise RuntimeError('do not overwrite preparation')
    expected='74e03db83c31c44501571aff657a109ec9dbcf4aac5815ac3a1dc1413e44eeb6'
    assert sha(OLD/'SHA256SUMS')==expected
    rows=[]
    for line in (OLD/'SHA256SUMS').read_text().splitlines():
        h,n=line.split('  ',1);p=OLD/n
        assert not Path(n).is_absolute() and '..' not in Path(n).parts
        assert p.is_file() and sha(p)==h,n
        rows.append(n)
    save(F/'checks/previous_seal_verified.json',dict(manifest_sha256=expected,verified_files=len(rows),old_seal=json.loads((OLD/'SEALED.json').read_text())))
    save(F/'checks/history_before.json',inventory())
    production=json.loads((OLD/'checks/production_before.json').read_text())
    save(F/'checks/production_before.json',[dict(path=r['path'],sha256=sha(Path(r['path'])),historical_sha256=r['sha256']) for r in production])
    save(F/'checks/root_agents_before.json',dict(path=str(ROOT.parent/'AGENTS.md'),sha256=sha(ROOT.parent/'AGENTS.md')))
    save(F/'checks/environment.json',dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),affinity=sorted(os.sched_getaffinity(0)),load=os.getloadavg(),memory=Path('/proc/meminfo').read_text(),io_pressure=Path('/proc/pressure/io').read_text(),disk=shutil.disk_usage(F)._asdict(),cpu_cgroup=Path('/proc/self/cgroup').read_text()))
    mappings=[]
    def copy(src,dest,role):
        dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(src.read_bytes())
        mappings.append(dict(original=str(src),copy=str(dest),sha256=sha(src),role=role))
    for n in ('README.md','REMAINING.md','TF_AND_CONTEXT_GAPS.md','NEXT_ISOLATED_RESEARCH_PLAN.md','AGENTS.md'):
        copy(OLD/n,F/'sources'/'previous'/n,'read_only_requirement_reference')
    for n in ('frames.py','evidence.py','fixtures.py','passive_phases.py','recorder.py','passive_sink.py','frozen_helpers.py'):
        copy(OLD/'src/passive'/n,F/'src'/n,'unchanged_reusable_software')
    for n in ('legacy_capture.py','upstream_depth.py','geometry_helpers.py'):
        copy(OLD/'src/passive/vendor'/n,F/'src/vendor'/n,'unchanged_frozen_helper')
    for n in ('offline_guard.py','syscall_audit.py'):
        copy(OLD/'tools'/n,F/'tools'/n,'unchanged_offline_guard_or_trace_analyzer')
    copy(OLD/'src/passive/context.json',F/'sources/context.original.json','historical_source_provenance')
    copy(OLD/'src/passive/passive_runtime.py',F/'sources/passive_runtime.reference.py','reference_only_never_imported')
    for n in ('passive_owner.py','realsense_manager.py','regional_stationary_depth.py','stationary_depth.py','upstream_capture.py','depth_preset.py'):
        p=OLD/'src/passive/candidate_ws/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision'/n
        copy(p,F/'sources/callpoints'/n,'reference_only_never_imported')
    copy(OLD/'src/passive/candidate_ws/src/alicia_flexible_grasp_supervisor/scripts/camera_node.py',F/'sources/callpoints/camera_node.py','reference_only_never_imported')
    save(F/'sources/path_mapping.json',dict(schema='fixed_view_preparation_mapping_v1',old_followup=str(OLD),new_followup=str(F),entries=mappings))
    save(F/'src/reuse_mapping.json',dict(entries=[r for r in mappings if '/src/' in r['copy']]))
    (F/'AGENTS.md').write_text('本目录仅用于单视角短记录的独立论文研究准备与离线验收。所有新增写入仅在本目录。正式抓取程序不得读取/使用交接指令、新实验记录、补充资料及论文研究目录；继续原有补充视角流程。旧资料、生产代码/配置/门限/锁只读。不连接或启动ROS/相机/机械臂，不查询设备，不采集/部署/运动/制动/训练/安装/下载。默认真实入口关闭，30+150 pending；模拟必须标记且禁止外部访问。旧200项验收不得重跑。sources/callpoints和reference是阅读证据，禁止导入执行。\n')
    for n in ('CATKIN_IGNORE','COLCON_IGNORE'):(F/n).write_text('Independent paper research preparation; never production.\n')
    print(json.dumps(dict(followup=str(F),historical_files=len(json.loads((F/'checks/history_before.json').read_text())),reused_files=len(mappings)),ensure_ascii=False))
if __name__=='__main__':main()
