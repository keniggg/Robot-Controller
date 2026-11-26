"""Generate reviewable evidence, source diffs and preservation receipts in F."""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
F=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(F/'tools'),str(F/'src')]
import offline_guard
offline_guard.install(F)
import ast,datetime,difflib,hashlib,json,os
from measurements import summarize
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def main():
    old=F.parent/'relocation_offline_readiness_20261027T112337Z'
    history=json.loads((F/'checks/history_before.json').read_text());changed=[];identity_changed=[]
    for path,row in history.items():
        p=Path(path)
        if not p.is_file() or sha(p)!=row['sha256']:changed.append(path);continue
        s=p.stat()
        if [s.st_dev,s.st_ino,s.st_mtime_ns,s.st_ctime_ns]!=row['identity']:identity_changed.append(path)
    current_old={str(p) for p in F.parents[1].rglob('*') if F not in p.parents and p.is_file()}
    new_in_old=sorted(current_old-set(history));missing=sorted(set(history)-current_old)
    prod=json.loads((F/'checks/production_before.json').read_text())
    for row in prod:
        row['after_sha256']=sha(Path(row['path']));row['unchanged']=row['after_sha256']==row['sha256']
    root=json.loads((F/'checks/root_agents_before.json').read_text());root['after_sha256']=sha(Path(root['path']));root['unchanged']=root['sha256']==root['after_sha256']
    preserve=dict(old_file_count=len(history),changed=changed,identity_changed=identity_changed,new_files_in_old_scope=new_in_old,missing=missing,production=prod,root_agents=root,all_unchanged=not(changed or identity_changed or new_in_old or missing) and all(x['unchanged'] for x in prod) and root['unchanged'],scope='all 2424 prior research files; finite 35 production files and root AGENTS; no claim about live process versions or whole-system runtime graph')
    save(F/'checks/preservation.json',preserve)
    if not preserve['all_unchanged']:raise ValueError('historical preservation failed')
    rounds=[];commands=[];io=dict(reads={},writes={},mutations={},network=[],outside=[],unresolved=[],pending=[],python_blocks=[])
    for name in ('targeted_r1','ingress_r2','targeted_final','recorded_window_targeted'):
        result=json.loads((F/'runs'/name/'result.json').read_text())
        rounds.append({k:v for k,v in result.items() if k not in ('commands','ids')})
        for command in result['commands']:
            commands.append(dict(round=name,**{k:v for k,v in command.items() if k!='audit'}))
            a=command['audit']
            for target,source in [('reads','read_open_paths'),('writes','write_paths'),('mutations','mutation_paths')]:
                for path,n in a[source].items():io[target][path]=io[target].get(path,0)+n
            for target,source in [('network','actual_network_syscalls'),('outside','outside_persistent_writes'),('unresolved','unresolved_relevant_lines')]:io[target].extend(a[source])
            io['pending'].extend(a['pending_unfinished_lines'].items())
        for p in (F/'runs'/name).glob('test_*/python_io.json'):
            a=json.loads(p.read_text());io['python_blocks'].extend(dict(worker=str(p.parent),reason=x) for x in a['blocked'])
    final_results=[json.loads((F/'runs'/n/'result.json').read_text()) for n in ('targeted_final','recorded_window_targeted')]
    ids=[i for r in final_results for i in r['ids']]
    assert len(ids)==len(set(ids))==102 and all(r['success'] for r in final_results)
    source_check=[]
    for name in ('targeted_final','recorded_window_targeted'):
        for p in (F/'runs'/name).glob('test_*/result.json'):
            r=json.loads(p.read_text())
            for rel,h in r['source_sha256'].items():
                actual=sha(F/rel)
                if actual!=h:raise ValueError('tested code changed '+rel)
            source_check.append(dict(result=str(p),all_recorded_sources_still_match=True))
    save(F/'checks/source_test_binding.json',source_check)
    save(F/'checks/targeted_results.json',dict(final_unique_tests=102,final_probes=5,previous_200_rerun=False,all_final_passed=True,rounds=rounds,ids=ids))
    save(F/'checks/io_summary.json',dict(**io,scope='all actual traced targeted worker and CLI processes; successful persistent mutations plus every attempted kernel network call; Python blocked operations were refused before syscalls'))
    assert not(io['network'] or io['outside'] or io['unresolved'] or io['pending'])
    (F/'logs/commands.jsonl').write_text(''.join(json.dumps(x,ensure_ascii=False)+'\n' for x in commands))
    (F/'ALL_ACTUAL_RUN_WRITE_PATHS.absolute.txt').write_text('\n'.join(sorted({p for k in ('writes','mutations') for p in io[k] if p.startswith(str(F))}))+'\n')
    mappings=json.loads((F/'sources/path_mapping.json').read_text())['entries']
    mapping_by_copy={r['copy']:r for r in mappings};source_matrix=[];patch=[]
    sources=sorted([F/'pilot.py']+[p for d in ('src','tests','tools','config') for p in (F/d).rglob('*') if p.is_file() and p.suffix in ('.py','.json')])
    for p in sources:
        rel=p.relative_to(F);original=None
        if str(p) in mapping_by_copy:original=Path(mapping_by_copy[str(p)]['original'])
        elif rel.parts[0]=='src' and (old/'src/passive'/Path(*rel.parts[1:])).is_file():original=old/'src/passive'/Path(*rel.parts[1:])
        elif rel.parts[0]=='tools' and (old/rel).is_file():original=old/rel
        before=original.read_text() if original else '';after=p.read_text()
        source_matrix.append(dict(new_path=str(p),new_sha256=sha(p),original_path=str(original) if original else None,original_sha256=sha(original) if original else None,unchanged=before==after if original else False))
        if before!=after:patch.extend(difflib.unified_diff(before.splitlines(keepends=True),after.splitlines(keepends=True),fromfile=str(original) if original else '/dev/null',tofile=str(p)))
        if p.suffix=='.py':ast.parse(after)
    (F/'diffs/source_changes.patch').write_text(''.join(patch));save(F/'diffs/source_sha_matrix.json',source_matrix)
    reuse=[r for r in source_matrix if r['original_path'] and r['unchanged']]
    save(F/'checks/reused_sources_unchanged.json',reuse)
    run=F/'runs/targeted_final/test_pilot_ingress'
    measures=[]
    for case in ('test_two_reads_six_planes_and_layered_counts','test_failure_after_history_entry_not_unfiltered','test_publication_drop_not_source_drop'):
        path=run/case/'session';events=[json.loads(s) for s in (path/'source_tape/events.jsonl').read_text().splitlines()];res=json.loads((path/'result.json').read_text())
        measured=summarize(events,res,'synthetic_fixture');measured['input_source']=str(path);measures.append(measured)
    save(F/'checks/synthetic_timing_examples.json',measures)
    (F/'PATH_MAP.md').write_text('# 路径映射\n\n所有新运行输出只在本followup的runs；实际模块路径见各worker result.json，临时/缓存见环境及python_io。旧来源只读不回退，不建立软链接。\n\n完整源映射和旧SHA：[path_mapping.json](sources/path_mapping.json)、[额外阅读来源](sources/extra_reference_mapping.json)；实际旧/新源码SHA及diff：[矩阵](diffs/source_sha_matrix.json)、[差异](diffs/source_changes.patch)。\n\n|源职责|旧绝对根|新绝对根|\n|---|---|---|\n|纯frames/证据/阶段/writer与vendor|'+str(old/'src/passive')+'|'+str(F/'src')+'|\n|offline_guard/syscall_audit|'+str(old/'tools')+'|'+str(F/'tools')+'|\n|调用点历史，仅阅读|'+str(old/'src/passive/candidate_ws')+'|'+str(F/'sources/callpoints')+'|\n|新运行/日志/临时/缓存|无旧输出回退|'+str(F/'runs')+'|\n\ncheck-only默认只读本config文件并打印stdout；--output只有当前runs内新的无别名路径可写。sealed后继续检查使用默认stdout，不在此处追加结果。旧源码/README的命令不可执行。未来新研究副本需要重新显式映射，不能改本封口资料。\n')
    r=final_results[0];extra=final_results[1]
    text='# 本轮运行与离线验收\n\n本轮没有启动/连接ROS、相机、机械臂，没有查询参数/采集/部署/运动/制动。模型、完整网络推理、Stage2、抓取评价均0。所有开启输入为synthetic_fixture，external_access_allowed=false。\n\n|轮次|范围|结果|\n|---|---|---|\n'
    for x in rounds:text+='|'+x['round']+'|'+str(x['tests'])+' tests / '+str(x['probes'])+' probes|'+('通过' if x['success'] else '失败保留')+'；'+str(x['workers'])+' worker，'+format(x['elapsed_sec'],'.3f')+'秒|\n'
    text+='\n首轮86用例中1项失败：先达N后发生publication drop，新入口停止原因优先级使技术结果错误地保留成功。原始事件未丢失；failures/targeted_r1保留旧代码、结果与原因。新入口修正cutoff与终结故障原因分开，旧PassiveSink没有改。受影响15项先重验通过；后续对两种关节消息独立内容契约及native-to-pair一致性完善后，最终96项全过；再以新增纯文件函数验证完整源轨迹覆盖6项。最终102个唯一用例，非重复相加，5个CLI探针。\n\n最终并发根据12有效CPU、内存、cgroup和I/O实际压力选择2 worker，保留控制资源；额外单文件1 worker。详见resource_budget.json。不存在套用4并行或把配置核数当利用率。测得耗时是离线测试进程墙钟，不是实际相机性能。\n\n5探针包括三个cwd的check-only（正确返回3 blocked）、输出越界（78且无文件）、不存在真实record开关（2且无外部访问）。全部round的strace核验网络内核调用0、越界持久写0，无未解析相关系统调用；主动socket/rospy/subprocess负例被Python守卫提前拒绝。旧200项未重跑。\n\n源码/运行读取路径、子进程argv/cwd、模块来源、tmp/cache、stdout/stderr、syscall原始日志和Python审计均在对应runs子目录。test_pilot_ingress下的npy为微型合成数据，非新照片；真实owner和真实设备尚未验证。独立上下文正例不替代真实完整source_tape联合验收。\n'
    (F/'runs/README.md').write_text(text)
    receipt=dict(status='preparation_and_targeted_offline_complete',utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),followup=str(F),final_unique_tests=102,final_cli_probes=5,previous_200_rerun=False,previous_research_files_unchanged=len(history),finite_production_files_unchanged=len(prod),root_agents_modified=False,reused_source_files_byte_identical=len(reuse),real_enabled=False,real_devices_verified=False,real_owner_known=False,capture_authorized=False,confirmation='pending',thirty_plus_150_status='pending',actual_ros_device_connections=0,actual_device_parameter_queries=0,actual_captures=0,model_calls=0,stage2_calls=0,grasp_evaluation_calls=0,actual_kernel_network_calls_in_all_traced_validation=0,geometric_or_innovation_effect_verified=False,remaining=str(F/'REMAINING.md'),all_new_files=str(F/'ALL_NEW_FILES.absolute.txt'))
    save(F/'FINAL_RECEIPT.json',receipt)
    save(F/'checks/report_generation_io.json',offline_guard.audit_state())
    print(json.dumps(receipt,ensure_ascii=False))
if __name__=='__main__':main()
