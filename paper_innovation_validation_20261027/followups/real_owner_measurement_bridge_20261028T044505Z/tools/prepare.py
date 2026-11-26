from pathlib import Path
import sys,hashlib,json,os,shutil,datetime
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
F=Path(__file__).resolve().parents[1]
OLD=F.parent/'fixed_view_pilot_preparation_20261027T124708Z'
ROOT=F.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def main():
    for d in ('src','tools','tests','config','sources','checks','logs','runs','diffs','failures'):(F/d).mkdir(exist_ok=True)
    assert not (F/'checks/history_before.json').exists()
    assert sha(OLD/'SHA256SUMS')=='c63b0cbb27844d74f09c6993a86881cdb1d0f897729d85620c6a80f6051957d0'
    count=0
    for line in (OLD/'SHA256SUMS').read_text().splitlines():
        h,n=line.split('  ',1);assert not Path(n).is_absolute() and '..' not in Path(n).parts
        assert sha(OLD/n)==h,n;count+=1
    save(F/'checks/previous_seal.json',dict(path=str(OLD),manifest_sha256=sha(OLD/'SHA256SUMS'),verified_entries=count))
    history={}
    for p in sorted(ROOT.rglob('*')):
        if F in p.parents or not p.is_file():continue
        assert not p.is_symlink()
        s=p.stat();history[str(p)]=dict(sha256=sha(p),bytes=s.st_size,identity=[s.st_dev,s.st_ino,s.st_mtime_ns,s.st_ctime_ns])
    save(F/'checks/history_before.json',history)
    prod=json.loads((OLD/'checks/production_before.json').read_text())
    save(F/'checks/production_before.json',[dict(path=r['path'],sha256=sha(Path(r['path'])),historical_sha256=r['sha256']) for r in prod])
    save(F/'checks/root_agents_before.json',dict(path=str(ROOT.parent/'AGENTS.md'),sha256=sha(ROOT.parent/'AGENTS.md')))
    maps=[]
    def copy(p,q,role):
        q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes());maps.append(dict(original=str(p),copy=str(q),sha256=sha(p),role=role))
    for name in ('README.md','FUTURE_ATTACHMENT_PLAN.md','CALLPOINTS_AND_DATA_CONTRACT.md','TF_CONTEXT_RULES.md','REMAINING.md','AGENTS.md'):
        copy(OLD/name,F/'sources/previous'/name,'requested_read_only_reference')
    for name in ('frames.py','evidence.py','fixtures.py','passive_phases.py','frozen_helpers.py','context_checks.py','context_adapter.py','wire_content.py','recorded_window.py','measurements.py'):
        copy(OLD/'src'/name,F/'src'/name,'reuse_pure_code')
    for name in ('legacy_capture.py','geometry_helpers.py','upstream_depth.py'):
        copy(OLD/'src/vendor'/name,F/'src/vendor'/name,'reuse_frozen_helper')
    for name in ('offline_guard.py','syscall_audit.py'):
        copy(OLD/'tools'/name,F/'tools'/name,'reuse_offline_tool')
    copy(OLD/'sources/context.original.json',F/'sources/context.original.json','historical_provenance')
    for p in sorted((OLD/'sources/callpoints').iterdir()):copy(p,F/'sources/callpoints'/p.name,'reference_only')
    copy(OLD/'sources/callpoints/upstream_capture.py',F/'src/owner_descriptor.py','pure_descriptor_no_device_construction')
    copy(OLD/'tests/fixtures_context.py',F/'tests/fixtures_context.py','synthetic_context_fixture')
    copy(OLD/'tools/worker.py',F/'tools/worker.py','test_worker_to_adapt')
    copy(OLD/'tools/run_targeted.py',F/'tools/run_targeted.py','targeted_runner_to_adapt')
    save(F/'sources/path_mapping.json',dict(old_followup=str(OLD),new_followup=str(F),entries=maps))
    save(F/'src/reuse_mapping.json',dict(entries=[r for r in maps if '/src/' in r['copy']]))
    copy(OLD/'src/research_paths.py',F/'src/research_paths.py','relative_mapping_reused')
    save(F/'checks/environment.json',dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),affinity=sorted(os.sched_getaffinity(0)),load=os.getloadavg(),memory=Path('/proc/meminfo').read_text(),io=Path('/proc/pressure/io').read_text(),disk=shutil.disk_usage(F)._asdict()))
    (F/'AGENTS.md').write_text('本轮实现独立研究host、可接收真实owner事件的分支、有界writer及watchdog；只执行离线验证，禁止ROS/设备连接、采集、部署、推理、Stage2、抓取评价、训练、安装、下载。全部新写入仅本followup。旧封口、生产源码/参数/锁只读，不跑旧200项。真实默认关闭，60/8/0+60与30+150均pending，不生成真实confirmed票据。测试必须标注synthetic_fixture且外部访问被禁止。正式抓取不得使用论文研究、交接指令、新实验记录、补充资料。sources/callpoints仅阅读，禁止导入服务入口。\n')
    for n in ('CATKIN_IGNORE','COLCON_IGNORE'):(F/n).write_text('independent paper research only\n')
    print(json.dumps(dict(followup=str(F),previous_files=len(history),verified_previous_manifest_entries=count)))
if __name__=='__main__':main()
