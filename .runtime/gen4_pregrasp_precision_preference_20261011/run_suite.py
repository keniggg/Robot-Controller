from pathlib import Path
import sys,os,json,hashlib,time
w=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
stage=w/'.runtime/gen4_pregrasp_precision_preference_20261011'
out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_no_skin_20261011T000625Z/verification/gen4_pregrasp_precision_preference')
assert os.path.ismount('/media/zhuyupei/SanStand')
out.mkdir(parents=True,exist_ok=True)
supervisor=w/'src/alicia_flexible_grasp_supervisor'
sys.path[:0]=[str(supervisor/'src'),str(supervisor/'tests'),str(w/'src/alicia_grasp_modes/src'),str(w/'src/alicia_grasp_modes/tests')]
import alicia_flexible_grasp.robot
alicia_flexible_grasp.robot.__path__.insert(0,str(stage/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'))
import alicia_flexible_grasp.robot.pregrasp_gateway as gateway
assert stage in Path(gateway.__file__).parents
import pytest
name=sys.argv[1]
files=[str(stage/'src/alicia_flexible_grasp_supervisor/tests/test_pregrasp_precision_preference.py')]+sys.argv[2:]
source=list(stage.glob('src/**/*.py'))
old_tests=[Path(f).resolve() for f in files if stage not in Path(f).resolve().parents]
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
before={str(p.relative_to(stage)):sha(p) for p in source}
old_before={str(p):sha(p) for p in old_tests}
started=time.time();code=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(out/(name+'.xml'))]+files)
after={str(p.relative_to(stage)):sha(p) for p in source}
(out/(name+'_manifest.json')).write_text(json.dumps(dict(test_scope=files,source_sha256=before,source_after_sha256=after,source_unchanged=before==after and old_before=={str(p):sha(p) for p in old_tests},test_source_sha256=old_before,test_after_sha256={str(p):sha(p) for p in old_tests},exit_code=code,elapsed_sec=time.time()-started,imported_gateway=gateway.__file__),indent=2))
sys.exit(code)
