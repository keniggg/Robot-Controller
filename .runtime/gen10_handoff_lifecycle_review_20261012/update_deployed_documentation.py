"""Only documentation and progress; requires sealed, matching real deployment receipts."""
from pathlib import Path
import argparse,hashlib,json,os,time
W=Path(__file__).resolve().parents[2]
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
S=E/'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
DOC=W/'docs/operations/2026-10-11-frozen-grasp-acceptance.md'
ap=argparse.ArgumentParser()
for k in ('release','deployment','test','idle'):ap.add_argument('--'+k,type=Path,required=True)
ap.add_argument('--release-sha',required=True)
ap.add_argument('--extra-install',type=Path,required=True)
a=ap.parse_args()
sha=lambda b:hashlib.sha256(b).hexdigest()
assert Path('/media/zhuyupei/SanStand').is_mount()
evidence={p:p.read_bytes() for p in (a.release,a.deployment,a.test,a.idle,a.extra_install)}
release,deploy,test,idle,extra=(json.loads(evidence[p]) for p in (a.release,a.deployment,a.test,a.idle,a.extra_install))
assert sha(evidence[a.release])==a.release_sha
assert release['passed'] and test['passed'] and test['source_unchanged'] and test['production_worktree_tested']
summary=release['test_summary'];assert all(summary[k]==0 for k in ('failures','errors','skipped'))
assert release['source_sha256']==deploy['source_sha256']==test['source_sha256']
source=release['source_sha256']
for rel,h in source.items():assert sha((W/rel).read_bytes())==h,rel
assert deploy['whole_patch_deployed'] and deploy['compute_reloaded'] and deploy['deployment_passed']
assert deploy['preserved_before']==deploy['preserved_after'] and len(deploy['preserved_after'])==8
assert deploy['source_manifest_sha256']==a.release_sha and idle['passed']
assert idle['source_count']==len(source) and idle['deployment_processes_unchanged']
reload_path=Path(deploy['reload_evidence']);reload_bytes=reload_path.read_bytes()
assert sha(reload_bytes)==deploy['reload_sha256']
evidence[reload_path]=reload_bytes
control=S/'continuous_authorization_20261012/control.json';cb=control.read_bytes();assert json.loads(cb)['state']=='active'
paths=[DOC,S/'current_progress.json',W/'.runtime/latest_full_ros_start.json',E/'文档'/DOC.name,S/DOC.name]
for p in paths:
 if str(p).startswith(str(W)+'/'):assert str(p.relative_to(W)) not in source
before={p:p.read_bytes() for p in paths}
current=json.loads(before[paths[1]])
assert current['current_generation']>=10 and not current.get('physical_grasp_verified',False)
out=S/'verification/gen10_handoff_deployed_documentation_update';assert not out.exists()
section='''

### 第10轮后：实际组合复跑及三个计算节点部署完成

首次实际114文件组合共3085项，3082通过、3失败，未作为发布验收。三项均为 `test_initial_preflight_task::test_motion_lease_handoff_failure_never_retries_or_submits` 的模块重载身份问题：测试修改旧class，真实ModeAware MRO已使用新class，故原本应由fixture模拟的measurement begin反而执行真实方法，并因fixture没有session而失败。修正范围仅为测试选取实际MRO中对应class，不改变在线生产逻辑、lease门禁或“失败不重试、不提交动作”断言。首次失败日志、测试专用追加安装及修正后完整实际复跑均保留，历史GEN10／GEN9失败、1710通过／1失败亦未改写。

修正后的实际工作树完整组合 **{tests}项通过、0失败、0错误、0跳过**，{sources}份来源前后SHA256一致；测试结果 `{test}` SHA256 `{test_sha}`。统一发布 `{release}` SHA256 `{release_sha}` 绑定实际来源、两次安装、独立评审及本次回归。

仅感知、remote及任务三个计算节点已重载，八个硬件相关进程身份保持。统一运行部署 `{deploy}` SHA256 `{deploy_sha}` 记录whole_patch_deployed=true、compute_reloaded=true；重载后的空闲及来源核验为 `{idle}`。本次补视异步交接修复已部署，原新鲜度、station身份期限、phase/session截止、测量双ACK、碰撞与控制门禁不变。离线与部署检查通过不等于实物抓取成功，GEN10实录仍为failure，持续授权仍active；下一轮由主代理核验当时现场和原准入条件后管理。
'''.format(tests=summary['tests'],sources=len(source),test=str(a.test.relative_to(S)),test_sha=sha(evidence[a.test]),release=str(a.release.relative_to(S)),release_sha=a.release_sha,deploy=str(a.deployment.relative_to(S)),deploy_sha=sha(evidence[a.deployment]),idle=str(a.idle.relative_to(S)))
assert '### 第10轮后：实际组合复跑及三个计算节点部署完成' not in before[DOC].decode()
doc=before[DOC].decode().replace('新联系列冻结','新接触计划冻结').encode()+section.encode()
patch=dict(updated_ns=time.time_ns(),current_deployment=str(a.deployment),latest_deployment=str(a.deployment),
 current_deployment_sha256=sha(evidence[a.deployment]),current_compute_deployment=deploy['reload_evidence'],
 current_operational_release=str(a.release),validation_manifest=str(a.release),validation_manifest_sha256=a.release_sha,
 source_sha256=source,operational_source_sha256=source,current_source_count=len(source),source_count=len(source),
 current_test_result=str(a.test),current_test_result_sha256=sha(evidence[a.test]),tests_passed=summary['tests'],
 regression_pass_count=summary['tests'],regression_fail_count=0,regression_error_count=0,regression_skip_count=0,
 whole_patch_deployed=True,compute_reloaded=True,deployed_compute_processes=deploy['after'],preserved_hardware_processes=deploy['preserved_after'],
 gen10_handoff_installed=True,gen10_handoff_deployed=True,gen10_handoff_actual_result=str(a.test),gen10_handoff_fixture_install=str(a.extra_install),
 actual_combined_regression_running=False,pending_compute_reload=False,pending_source_sha256={},pending_source_count=0,pending_test_scope_count=0,
 deployment_idle_after=str(a.idle),documentation_update_receipt=str(out/'receipt.json'))
# Do not overwrite trial lifecycle fields if the root has already started GEN11.
if current['current_generation']==10 and not current.get('automatic_grasp_running',False):
 patch.update(active_work='gen10_handoff_deployed_preparing_gen11',next_generation_expected=11,
 resume_note='GEN10 remains sealed failure. Handoff lifecycle repair deployed after the full actual passing regression; three compute nodes reloaded, eight hardware processes retained. Continuous authorization remains active; no physical grasp success claimed.')
updates={DOC:doc,paths[3]:doc,paths[4]:doc}
for p in paths[1:3]:
 d=json.loads(before[p]);d.update(patch);updates[p]=(json.dumps(d,ensure_ascii=False,indent=2)+'\n').encode()
for p,b in before.items():assert p.read_bytes()==b,p
assert control.read_bytes()==cb
for p,b in evidence.items():assert p.read_bytes()==b,p
out.mkdir();(out/'before').mkdir();backups=[]
for i,(p,b) in enumerate(before.items()):
 q=out/'before'/('%02d_'%i+p.name);q.write_bytes(b);backups.append(dict(path=str(p),backup=str(q),sha256=sha(b)))
for p,b in updates.items():
 q=p.with_name(p.name+'.gen10-handoff-doc-tmp');q.write_bytes(b);os.replace(q,p);assert p.read_bytes()==b
receipt=dict(passed=True,scope='documentation_and_progress_only',document_sha256=sha(doc),
 updated_sha256={str(p):sha(b) for p,b in updates.items()},before=backups,
 evidence_sha256={str(p):sha(b) for p,b in evidence.items()},release_source_files_written=[],
 source_count=len(source),test_summary=summary,new_patch_deployed=True,continuous_authorization_state='active',
 current_generation_preserved=current['current_generation'],historical_failures_preserved=True,
 physical_grasp_success_claimed=False,ros_commands_sent=False,temperature_queried=False)
(out/'receipt.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'passed':True,'document_sha256':sha(doc),'receipt':str(out/'receipt.json')},ensure_ascii=False))
