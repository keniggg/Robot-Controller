import hashlib,json,os,subprocess,sys,time
from pathlib import Path
WORK=Path.cwd();STAGE=Path(__file__).resolve().parent
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/gen5_analysis')
changed=['src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',
 'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py',
 'src/alicia_grasp_modes/tests/test_observation_compensation_action_lease.py',
 'src/alicia_grasp_modes/tests/test_observation_compensation_handoff.py']
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
before={p:sha(STAGE/p) for p in changed}
new=str(STAGE/changed[2])
env=dict(os.environ,GEN5_SOURCE_ROOT=str(STAGE/'source_before'))
base=[sys.executable,'-m','pytest','-q','-p','no:cacheprovider',new+'::test_actual_mro_31_second_motion_reaches_compensation_without_refreshing_old_target',
 '--basetemp',str(OUT/'tmp_baseline_final'),'--junitxml',str(OUT/'baseline_final.xml')]
with (OUT/'baseline_final.log').open('w') as log:
 baseline_code=subprocess.run(base,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
assert baseline_code==1 and 'TARGET_STALE: live target observation age 31.914s' in (OUT/'baseline_final.log').read_text()
tests=[new,str(STAGE/changed[3])]+[str(WORK/'src/alicia_grasp_modes/tests'/p) for p in (
 'test_observe_return_measurement.py','test_observation_measurement_task_boundaries.py',
 'test_task_modes.py','test_observe_return_task.py')]
command=[sys.executable,'-m','pytest','-q','-p','no:cacheprovider',*tests,
 '--basetemp',str(OUT/'tmp_combined_r1'),'--junitxml',str(OUT/'combined_r1.xml')]
env['GEN5_SOURCE_ROOT']=str(STAGE)
with (OUT/'combined_r1.log').open('w') as log:
 code=subprocess.run(command,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
after={p:sha(STAGE/p) for p in changed}
report=dict(command=command,source_root=str(STAGE),source_sha256=before,source_after_sha256=after,
 source_unchanged=before==after,returncode=code,baseline_returncode=baseline_code,
 baseline_production_sha256=json.loads((STAGE/'baseline.json').read_text()),
 baseline_test_sha256=before[changed[2]],hardware_access=False,ROS_calls=False,
 limitation='Real task MRO/base invoke/validate/drift. Plan and RPC/feedback are fixtures; GEN5 relative time transplanted, not exact bag/private-cache replay.',
 evidence={p:dict(path=str(OUT/p),sha256=sha(OUT/p)) for p in ('baseline_final.log','baseline_final.xml','combined_r1.log','combined_r1.xml')})
(OUT/'combined_r1_manifest.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(dict(returncode=code,source_unchanged=before==after,manifest=str(OUT/'combined_r1_manifest.json'))))
raise SystemExit(code)
