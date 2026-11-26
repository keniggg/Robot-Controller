from pathlib import Path
import subprocess,sys,json,hashlib,xml.etree.ElementTree as ET,os
root=Path.cwd();out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen8_arrival_marker_revocation');assert Path('/media/zhuyupei/SanStand').is_mount();out.mkdir(parents=True,exist_ok=True)
name=sys.argv[1]
if name.startswith('fixture'):
 tests=['src/alicia_grasp_modes/tests/test_unknown_stream.py']
elif name.startswith('baseline'):
 p='src/alicia_grasp_modes/tests/test_arrival_marker_revocation_race.py'
 tests=[p+'::test_callback_between_scope_guard_and_binding_is_named_station_rejection']+[p+'::test_real_process_callback_cannot_reuse_marker_or_emit_keyerror[motion-'+boundary+']' for boundary in ('kwargs','fragment','completion')]
elif name.startswith('focused'):
 tests=['src/alicia_grasp_modes/tests/test_arrival_marker_revocation_race.py']
else:
 tests=['src/alicia_grasp_modes/tests/'+n for n in ('test_arrival_marker_revocation_race.py','test_observation_arrival_station.py','test_observation_arrival_recovery.py','test_station_compute_wait_producer.py','test_station_compute_reacquisition.py','test_station_planning_handoff.py','test_contact_station_retirement.py','test_observation_arrival_frame_completion_guards.py','test_unknown_cross_phase_frame_lifetime.py','test_arrival_feedback_gap_integration.py','test_station_compute_wait_remote.py','test_unknown_stream.py')]
cmd=[sys.executable,'-m','pytest','-q','--disable-warnings','-p','no:cacheprovider','--junitxml='+str(out/(name+'.xml'))]+tests
with (out/(name+'.log')).open('w') as f:p=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
xml=ET.parse(out/(name+'.xml'));cases=list(xml.iter('testcase'));failed=[dict(name=c.attrib['name'],failure=(c.find('failure').text or '')[-5000:]) for c in cases if c.find('failure') is not None];errors=[c.attrib['name'] for c in cases if c.find('error') is not None]
manifest=dict(cwd=str(root),command=cmd,exit_code=p.returncode,passed=len(cases)-len(failed)-len(errors),failed=len(failed),errors=errors,ROS_PACKAGE_PATH=os.environ.get('ROS_PACKAGE_PATH'),PYTHONPATH=os.environ.get('PYTHONPATH'),production_sources={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [root/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',root/'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_producer.py']},test_sha256={str(root/t.split('::')[0]):hashlib.sha256((root/t.split('::')[0]).read_bytes()).hexdigest() for t in tests},log_sha256=hashlib.sha256((out/(name+'.log')).read_bytes()).hexdigest(),xml_sha256=hashlib.sha256((out/(name+'.xml')).read_bytes()).hexdigest())
(out/(name+'_manifest.json')).write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(dict(run=name,passed=manifest['passed'],failed=manifest['failed'],errors=errors,failures=failed),ensure_ascii=False))
