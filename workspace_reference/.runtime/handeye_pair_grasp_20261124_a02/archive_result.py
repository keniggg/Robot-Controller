"""Archive the completed, single authorized attempt; never contact ROS/devices."""
from pathlib import Path
import collections
import datetime
import hashlib
import html
import json
import os
import re
import subprocess
import zipfile
import xml.etree.ElementTree as ET

ROOT = Path('/home/zhuyupei/alicia_wa_full')
SSD = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
RID = '20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4'
REC = SSD / 'grasp_records' / RID
DEP = SSD / 'maintenance/handeye_pair_deployment_20261124_a01'
OUT = SSD / 'maintenance' / ('handeye_pair_grasp_' + RID)
LOCAL = ROOT / '.runtime/handeye_pair_grasp_20261124_a02'
sha = lambda b: hashlib.sha256(b).hexdigest()
load = lambda p: json.loads(p.read_text())
attempt = load(REC / 'current_pair_attempt.json')
manifest = load(REC / 'manifest.json')
assert manifest['state'] == 'complete' and manifest['recorder_closed']
assert attempt['runner_returncode'] == 3 and attempt['manual_return']['passed']
assert attempt['selection']['generation'] == 4
assert 'GRASP_START_CALL' not in (REC / 'runner.log').read_text()
mount = subprocess.run(['findmnt', '-no', 'UUID,FSTYPE', '-T', str(SSD)],
                       text=True, capture_output=True, check=True).stdout.split()
assert mount == ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'ext4'], mount
audit_path = DEP / 'planning_audits/grasp6d_gate_audit_latest.json'
audit_raw = audit_path.read_bytes()
audit = json.loads(audit_raw)
assert audit['request_id'] == 208
assert sha(audit_raw) == '83f9e105a3ea4810ab2170a87a0f6bb9a37097c3cd4cdf80b17899a4e99e8ca4'
assert audit['observe_return']['target_track_id'] == 'g5-t8'
OUT.mkdir(exist_ok=False)
index = []
def save(name, data, source=None):
    p = OUT / name
    p.write_bytes(data)
    assert p.read_bytes() == data
    index.append({'path': str(p), 'sha256': sha(data), 'source': source})
def save_json(name, data):
    save(name, (json.dumps(data, ensure_ascii=False, indent=2) + '\n').encode())
for name in ['runner.log', 'current_pair_attempt.json', 'command_result.json',
             'recorder_outcome.json', 'result_summary.json', 'manifest.json']:
    f = REC / name
    save(name, f.read_bytes(), str(f))
save('observation_request_208_audit.json', audit_raw, str(audit_path))
first = REC / 'keyframes_audits/e3f034087f45bf6326270701da6e8a84201f32b33e42815b06f70d9e361161b3.json'
first_raw = first.read_bytes()
assert sha(first_raw) == first.stem
save('initial_contact_request_20_audit.json', first_raw, str(first))
first_audit = json.loads(first_raw)
save('scene_readonly_after.json', (LOCAL / 'scene_readonly_after.json').read_bytes(),
     str(LOCAL / 'scene_readonly_after.json'))

logroot = DEP / 'ros/4f69ef44-e7ab-11f1-8298-ed12883e7184'
metrics = []
for name in ['remote_grasp6d_node-5.log', 'unknown_tabletop_perception-4.log',
             'grasp_mode_router-7.log', 'grasp_task_node-6.log']:
    f = logroot / name
    excerpt = []
    for lineno, line in enumerate(f.read_text().splitlines(), 1):
        match = re.search(r'2026-11-23 (\d\d:\d\d:\d\d)', line)
        if match and '22:20:39' <= match.group(1) <= '22:25:46':
            if name.startswith('remote') and 'pipeline metrics: ' in line:
                m = json.loads(line.split('pipeline metrics: ', 1)[1])
                if m.get('event') == 'request_completed':
                    metrics.append(m)
                else:
                    continue
            excerpt.append({'source_line': lineno, 'line': line})
    save_json(name + '.excerpt.json', {'source': str(f), 'records': excerpt})

cmd = ['journalctl', '--user', '-u', 'alicia-current-assembly-model-consumers-20261124.service',
       '--since', '2026-11-23 22:20:40', '--until', '2026-11-23 22:25:45',
       '--no-pager', '-o', 'json']
j = subprocess.run(cmd, capture_output=True, text=True, check=True)
journal_rows, text_rows = [], []
for line in j.stdout.splitlines():
    row = json.loads(line)
    if row.get('_PID') != '608544':
        continue
    journal_rows.append(row)
    msg = row.get('MESSAGE', '')
    if isinstance(msg, list):
        msg = bytes(msg).decode('utf8', 'replace')
    text_rows.append({'realtime_us': row.get('__REALTIME_TIMESTAMP'),
                      'monotonic_us': row.get('__MONOTONIC_TIMESTAMP'),
                      'pid': row.get('_PID'), 'message': re.sub(r'\x1b\[[0-9;]*m', '', msg)})
save_json('move_group_journal_original.json', {'command': cmd, 'returncode': j.returncode,
                                            'records': journal_rows})
save_json('move_group_journal_decoded.json', text_rows)
variants = audit['observation_failure_diagnostics']['observation_orientation_search']['variant_results']
counts = collections.Counter(v['failure_code'] for v in variants)
assert counts == {'OBSERVATION_PLANNING_TIMEOUT': 70}, counts
summary = {
    'record_id': RID, 'result': manifest['result'], 'failure_reason': manifest['failure_reason'],
    'selection': attempt['selection'], 'pair_sha256': attempt['pair_sha256'],
    'runner_returncode': attempt['runner_returncode'], 'grasp_start_call_present': False,
    'manual_return': attempt['manual_return'],
    'initial_contact_request_id': first_audit['request_id'],
    'initial_stage_counts': first_audit['pipeline_funnel']['stage_counts'],
    'trigger_code': audit['observe_return']['trigger_code'],
    'observation_motion_performed': audit['observation_motion_performed'],
    'latest_completed_observation_request': 208, 'latest_view_failure_counts': counts,
    'completed_pipeline_requests': [{k: m.get(k) for k in ['request_id', 'generation', 'status',
         'end_to_end_ms', 'primary_failure', 'drop_reason', 'audit_reference']} for m in metrics],
    'move_group_message_counts': {needle: sum(needle in r['message'] for r in text_rows)
        for needle in ['Unable to transform object', 'Unable to sample any valid states for goal tree',
                       'Timed out', 'Solution found']},
    'raw_recording_limit': load(REC / 'recorder_outcome.json'),
    'provenance_note': 'Historical request 1 in the recorder audit cache is not evidence of this generation.',
    'cause_limits': ['Timeout does not establish physical unreachability.',
                    'charuco_board transform warnings are not proven causal.',
                    'Post-attempt empty planning scene is not an in-attempt scene snapshot.',
                    'Recorder ended before planner; later evidence uses original node logs and final receipt.',
                    'No new-handeye cross-view accuracy conclusion is possible without executed observation motion.'],
}
save_json('analysis.json', summary)
report = f'''# 新手眼与配套运动学：第二次正式抓取尝试

本轮已经结束，结果为未通过；未进入实物抓取运动，未执行下降、闭合或抬升。

- 运行 ID：`{RID}`；正式策略 `unknown / observe_return`，目标选择代次 4。
- 使用已部署的新手眼与配套运动学；配对 SHA256 `{attempt['pair_sha256']}`。
- 开始：2026-11-23 22:20:39.820 PST（UTC−08:00）；收尾：22:25:46.085 PST。
- 初始请求 20：44 个本地候选全部拒绝（32 个夹爪扫掠碰撞、5 个双侧表面证据缺失、7 个学习候选姿态不合要求）。详见原始审计。
- 原算法因 `BILATERAL_SURFACE_EVIDENCE_MISSING` 进入 `observation_prefix` 补视规划；这证明进入补视分支，不代表已经补视。
- 完成的请求 21、208 均为 `UNKNOWN_OBSERVATION_SEARCH_PENDING`，墙钟端到端约 127.320 秒、131.162 秒。
- 请求 208 的 70 个视角均返回 `OBSERVATION_PLANNING_TIMEOUT`，记录的单次规划预算为 1 秒。超时为未解决状态，不能写成 70 个视角已证实不可达。
- 原任务入口等待 300 秒未取得有效方案：`NO_FRESH_MODE_PREVIEW selection_changed=False terminal=`，原始退出码 3；没有 `GRASP_START_CALL`。
- 原收尾回执证实任务不活动、轨迹动作列表为空、关节/夹爪采样跨度为零，已恢复手动；控制周期未改变，未发送关节失能。

## 进一步定位及证据边界

本轮 MoveIt 日志有目标状态采样失败及超时，还出现旧 `charuco_board` 时间戳变换报错。它们各自有原始日志留证，但不能据此认定标定板错误就是规划失败原因。结束后只读 `/get_planning_scene` 返回空的世界和附着物体列表；这不是运行中场景的替代证据。本轮没有补视运动，因此尚不能实测确认新手眼是否解决跨视角偏差。

原录制器在 22:22:44.912 UTC 对应的 **UTC 06:22:44.912（PST 22:22:44.912）** 收到 SIGINT 后关闭，587 个关键帧；其后任务仍等待原入口结果。这里只确认收到的信号，不推测来源，也不把录制器退出写成任务完成。后半段依据保留的节点日志、MoveIt journal 与最终收尾回执；未补录或重跑。

## 证据

- 原始运行目录：`{REC}`；原始文件未覆盖。
- `runner.log`、`current_pair_attempt.json`、`command_result.json`：正式入口与收尾。
- `initial_contact_request_20_audit.json`：本轮初始候选；不借用旧代次请求 1。
- `observation_request_208_audit.json`：本轮触发依据及 70 视角逐项结果。
- `remote_grasp6d_node-5.log.excerpt.json`：两轮已完成的补视搜索与原始行号。
- `move_group_journal_original.json` / `move_group_journal_decoded.json`：原 journal 字段及可读副本。
- `scene_readonly_after.json`：仅结束后只读场景。
- `analysis.json`、`evidence_index.json`：统计、限制和逐文件 SHA256。

当前阻塞：补视目标状态/路径规划未获得有效解；仍需区分几何/逆解限制、场景与变换异常、以及规划预算各自的作用。本轮未修改源码、门限、超时、场景或标定，未自动开始第二次尝试。
'''
# Keep one unambiguous timestamp statement in the report.
report = report.replace('在 22:22:44.912 UTC 对应的 **UTC 06:22:44.912（PST 22:22:44.912）**',
                        '在 2026-11-24 06:22:44.912 UTC（PST 11 月 23 日 22:22:44.912）')
save('REPORT.md', report.encode())

# Append the confirmed outcome to the existing Word log; preserve all other ZIP members.
doc = SSD / '文档/实验运行日志.docx'
assert not (doc.parent / ('~$' + doc.name)).exists(), 'Word document is open'
old = doc.read_bytes()
old_hash = sha(old)
save('experiment_log_before.docx', old, str(doc))
with zipfile.ZipFile(doc) as z:
    assert z.testzip() is None
    entries = [(i, z.read(i.filename)) for i in z.infolist()]
    old_members = {i.filename: b for i, b in entries}
xml = old_members['word/document.xml'].decode('utf8')
text = (f'2026-11-23 22:20–22:25 PST / UTC 2026-11-24 06:20–06:25：'
        f'按用户重新对准后的新指令执行一次 unknown/observe_return 抓取，运行 {RID}。'
        '使用新手眼和配套运动学。初始候选未通过，原算法进入补视规划；'
        '最新完整搜索 70 个视角均为规划超时，尚不能判为物理不可达。'
        '原入口等待 300 秒后退出码 3，未调用抓取开始，未执行补视运动、闭合或抬升，已恢复手动。'
        '关键帧录制在任务结束前关闭，后半段依据节点原日志与最终回执。'
        f'详细记录：{OUT / "REPORT.md"}。未修改参数或开始自动重试。')
paragraph = '<w:p><w:r><w:t xml:space="preserve">' + html.escape(text) + '</w:t></w:r></w:p>'
body_end = xml.rfind('</w:body>')
assert body_end >= 0
sect = xml.rfind('<w:sectPr', 0, body_end)
at = sect if sect >= 0 else body_end
new_xml = (xml[:at] + paragraph + xml[at:]).encode('utf8')
ET.fromstring(new_xml)
tmp = doc.with_name(doc.name + '.grasp_a02.tmp')
assert not tmp.exists()
with zipfile.ZipFile(tmp, 'w') as z:
    for info, data in entries:
        z.writestr(info, new_xml if info.filename == 'word/document.xml' else data)
with zipfile.ZipFile(tmp) as z:
    assert z.testzip() is None
    assert set(z.namelist()) == set(old_members)
    for name, data in old_members.items():
        assert z.read(name) == (new_xml if name == 'word/document.xml' else data)
assert sha(doc.read_bytes()) == old_hash
os.chmod(tmp, doc.stat().st_mode & 0o777)
os.replace(tmp, doc)
save_json('WORD_UPDATE.json', {'path': str(doc), 'before_sha256': old_hash,
          'after_sha256': sha(doc.read_bytes()), 'backup': str(OUT / 'experiment_log_before.docx'),
          'only_modified_zip_member': 'word/document.xml', 'all_other_members_byte_identical': True})
save_json('evidence_index.json', {'record_id': RID, 'files': index.copy(),
          'archive_script': str(Path(__file__).resolve()), 'archive_script_sha256': sha(Path(__file__).read_bytes())})
assert load(OUT / 'analysis.json')['runner_returncode'] == 3
print(json.dumps({'archive': str(OUT), 'report': str(OUT / 'REPORT.md'),
                  'word_log_updated': str(doc), 'verified_files': len(index)}, ensure_ascii=False))
