from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET,sys
b=Path(__file__).resolve().parent;w=b.parent.parent
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen8_station_requalification')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
files=list(json.loads((b/'candidate_sources.json').read_text()))
source_map={f:sha(b/f) for f in files};before=json.loads((b/'source_before.json').read_text())
assert source_map==json.loads((b/'candidate_sources.json').read_text()),'staged source changed after test freeze'
for f in files:assert (sha(w/f) if (w/f).exists() else None)==before[f],('production changed',f)
round_name=sys.argv[1] if len(sys.argv)>1 else 'final_related_r2'
root=ET.parse(out/(round_name+'.xml')).getroot()
suites=list(root.iter('testsuite'));counts={key:sum(int(x.get(key,0)) for x in suites) for key in ['tests','errors','failures','skipped']}
assert not counts['errors'] and not counts['failures'],counts
manifest=dict(stage=str(b),source_sha256=source_map,source_before_sha256=before,
    verification=counts,source_unchanged=True,test_files=json.loads((b/'final_test_list.json').read_text()),
    logs={str(out/name):sha(out/name) for name in [round_name+'.log',round_name+'.xml']},
    environment=dict(ROS_PACKAGE_PATH=str(b/'src')+':<ROS/devel>',PYTHONPATH=[str(b/'src/alicia_grasp_modes/src'),str(b/'src/alicia_flexible_grasp_supervisor/src'),str(b/'src/alicia_flexible_grasp_supervisor/tests'),str(b/'src/alicia_grasp_modes/tests')],PYTHONNOUSERSITE='1'),
    limitations=['Synthetic RGB-D and deterministic measured cloud; hardware success not claimed.','Transport publishers are inert callbacks; no ROS master, physical action, temperature query or disable command.','Initial reached-phase state is fixture setup; recovery uses real task phase publisher, real remote phase handler, registration and common fresh-source join.'])
(out/(round_name+'_manifest.json')).write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
delivery=dict(stage=str(b),production_files=files[:9],test_files=files[9:],
    files=[dict(path=f,sha256=source_map[f],source_before_sha256=before[f]) for f in files],
    source_sha256=source_map,source_before_sha256=before,
    verification_manifest=str(out/(round_name+'_manifest.json')),verification_manifest_sha256=sha(out/(round_name+'_manifest.json')),
    verification=counts,race_included=True,
    provenance={name:sha(b/name) for name in ['remote_delivery.json','remote_reached_delivery.json','remote_notice_delivery.json','remote_source_less_notice_delivery.json']},
    scope='One same-view identity-only measurement recovery from locally proven SDK drift; original phase/session and recovery deadline retained, no movement.',
    changes=['Qualified arrival marker revocation race uses locked typed boundary.','Task, producer and remote each require their local registered parent and local SDK before recovery admission.','New lease, stationary SDK window, three new measured RGB-D frames and both owner ACKs before new phase.','First full new-phase registration must beat original recovery clocks; only then ordinary fresh-source clocks resume.','New view phase keeps exact original integer nanosecond deadline and same-view measured information gain.','Old geometry/tickets never resurrect; used recovery key survives phase changes.'],
    baseline_failures_preserved=['GEN8 physical failure and marker-race baseline external records preserved.','three_owners_r7 reproduced strict post-request settle boundary; r12 reproduced 1 ns absolute deadline float loss.','final_related first run: 662 passed and one newly added success-return assertion expected None instead of actual empty string; no production gate relaxed.'])
(b/'delivery_final.json').write_text(json.dumps(delivery,ensure_ascii=False,indent=2))
integratable=dict(delivery)
integratable.update(files={f:source_map[f] for f in files[:9]},
    test_files={f:source_map[f] for f in files[9:]},base_sha256=before,
    source_frozen=True,ready=True)
(b/'delivery_integratable.json').write_text(json.dumps(integratable,ensure_ascii=False,indent=2))
print(json.dumps(dict(delivery=str(b/'delivery_integratable.json'),delivery_sha256=sha(b/'delivery_integratable.json'),manifest_sha256=sha(out/(round_name+'_manifest.json')),counts=counts)))
