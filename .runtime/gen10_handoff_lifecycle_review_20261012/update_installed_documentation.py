from pathlib import Path
import hashlib,json,os,time
W=Path(__file__).resolve().parents[2]
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
S=E/'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
DOC=W/'docs/operations/2026-10-11-frozen-grasp-acceptance.md'
sha=lambda b:hashlib.sha256(b).hexdigest()
assert Path('/media/zhuyupei/SanStand').is_mount()
install_path=S/'verification/gen10_handoff_integrated_install/result.json'
ib=install_path.read_bytes();install=json.loads(ib)
assert install['passed'] and len(install['source_sha256'])==877 and len(install['changes'])==8 and len(install['test_scope'])==114
for rel,h in install['source_sha256'].items():assert sha((W/rel).read_bytes())==h,rel
review_path=S/'verification/gen10_handoff_lifecycle_independent_review.json'
rb=review_path.read_bytes();review=json.loads(rb)
assert review['passed'] and sha(rb)=='6c13a12c4b46c50eb4a5d55f778a3f502a0f358c85922be389563f624b6c3d7a'
control=S/'continuous_authorization_20261012/control.json';cb=control.read_bytes();assert json.loads(cb)['state']=='active'
paths=[DOC,S/'current_progress.json',W/'.runtime/latest_full_ros_start.json',E/'文档'/DOC.name,S/DOC.name]
for p in paths:
 if str(p).startswith(str(W)+'/'):assert str(p.relative_to(W)) not in install['source_sha256']
before={p:p.read_bytes() for p in paths}
current=json.loads(before[paths[1]]);assert current['current_generation']==10 and not current['automatic_grasp_running'] and current['last_result']=='failure'
section='''

### 第10轮后：补视交接异步生命周期修复已安装，实际组合回归中

封口事件已定位最先触发的硬事件为 `TARGET_GEOMETRY_INVALID`：任务发布新观察session前先清除了旧station记录，旧生产者在异步排空期间发送的完整 `TARGET_PROCESSING_PENDING` 几何于1791810680.147左右到达，因归属记录已失而落入普通无效几何撤销分支。旧pending产生时刻为1791810680.144881，remote session ACK约在1791810680.39635到达，任务随后于1791810680.499606失败；首个TARGET_LOST在失败后才出现。该轮控制epoch、使能、硬件保护及GUI模式无相应先行变化，不能将此原因写成现场目标先丢失或真实硬件保护触发。证据为 `gen10_analysis/authority_revocation_independent/closed_events.json`。

本次按发布前、清旧记录、排空、session ACK、metadata rebind、双executing ACK、运动、新采样及终态逐段复核。unknown不订阅session，remote session ACK并不代表旧生产者停止；只有原measurement prepare收到双方精确executing ACK后，才固定旧通知来源截止。任务保留有界的旧owner回执及最多两个先前交接历史，完整绑定selection、epoch、target、phase、camera与原contract／recovery chain。false object先到时必须等同源typed status配对，未配对时禁止所有提交；等待释放回调锁，并在提交锁内重查，处理“等待返回后、提交前又来消息”的竞态。新联系列冻结也通过原绑定动作入口，不能清除真实撤销。旧回执只过滤已证实的历史通知，不恢复几何、计划、station权限或续期。

原0.8秒源新鲜度、5秒station身份、phase/session截止、反馈容差、碰撞及measurement双ACK保持。普通无效rich plan、真实lost／stop／manual／epoch变化、缺失或伪造回执仍拒绝。独立真实ModeAware回调测试67项通过，旧代码12个异步排列反例全部失败；另40项连续补视历史及生产者完成路径通过。曾发现的wait到commit空窗已在最终候选复测；此前32项producer测试没有被当作整链验收。两项旧feedback fixture问题已在原工作树重现，修正为显式用完已有一次重资格机会后检查第二故障永久拒绝，并持原锁调用；remote生产代码未变，16项入口及48项原重资格测试全过。这些scope存在重叠，不相加。

最终交付 `gen10_supplement_handoff_authority_20261012/delivery_manifest.json` SHA256 `c03b53086f089974be7c3672df56dfffec7ca3ae42f5ab99c5ed66cebcfe13ae`，独立生命周期评审 `verification/gen10_handoff_lifecycle_independent_review.json` SHA256 `6c13a12c4b46c50eb4a5d55f778a3f502a0f358c85922be389563f624b6c3d7a`。实际工作树已安装8份文件并备份原文件，安装回执 `verification/gen10_handoff_integrated_install/result.json` 绑定877份来源；114个文件的实际组合回归正在 `verification/gen10_handoff_actual_integrated/` 运行，尚不能称通过。本节写入时尚未重载在线节点，本轮新修复尚未部署；在线仍是第9轮后发布。第10轮实录保持failure，持续授权active，第11轮尚未启动，仍无实物夹持成功证据。
'''
assert '### 第10轮后：补视交接异步生命周期修复已安装' not in before[DOC].decode()
doc=before[DOC]+section.encode()
out=S/'verification/gen10_handoff_installed_documentation_update'
assert not out.exists()
patch=dict(updated_ns=time.time_ns(),active_work='gen10_handoff_installed_actual_regression_running',
 gen10_handoff_installed=True,gen10_handoff_deployed=False,
 gen10_handoff_install_receipt=str(install_path),gen10_handoff_install_sha256=sha(ib),
 gen10_handoff_candidate_review=str(review_path),gen10_handoff_candidate_review_sha256=sha(rb),
 pending_source_sha256=install['source_sha256'],pending_source_count=877,
 pending_test_scope_count=114,pending_actual_test_directory=str(S/'verification/gen10_handoff_actual_integrated'),
 actual_combined_regression_running=True,pending_compute_reload=True,
 active_work_update_receipt=str(out/'receipt.json'),
 resume_note='GEN10 failed and is sealed. Handoff lifecycle patch installed with backups (8 files, 877 sources); actual 114-file combined regression is running. Online compute nodes still use prior deployed release. Continuous authorization remains active; no physical grasp success is claimed.')
updates={DOC:doc,paths[3]:doc,paths[4]:doc}
for p in paths[1:3]:
 d=json.loads(before[p]);d.update(patch);updates[p]=(json.dumps(d,ensure_ascii=False,indent=2)+'\n').encode()
for p,b in before.items():assert p.read_bytes()==b,p
assert control.read_bytes()==cb and install_path.read_bytes()==ib
out.mkdir();(out/'before').mkdir()
backups=[]
for i,(p,b) in enumerate(before.items()):
 backup=out/'before'/('%02d_'%i+p.name);backup.write_bytes(b);backups.append(dict(path=str(p),backup=str(backup),sha256=sha(b)))
for p,b in updates.items():
 tmp=p.with_name(p.name+'.gen10-handoff-doc-tmp');tmp.write_bytes(b);os.replace(tmp,p);assert p.read_bytes()==b
receipt=dict(passed=True,scope='documentation_and_progress_only',document_sha256=sha(doc),
 updated_sha256={str(p):sha(b) for p,b in updates.items()},before=backups,
 install_sha256=sha(ib),independent_review_sha256=sha(rb),release_source_files_written=[],
 actual_regression_running=True,new_patch_deployed=False,continuous_authorization_state='active',
 historical_failures_preserved=True,physical_grasp_success_claimed=False,ros_commands_sent=False,temperature_queried=False)
(out/'receipt.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'passed':True,'document_sha256':sha(doc),'receipt':str(out/'receipt.json')},ensure_ascii=False))
