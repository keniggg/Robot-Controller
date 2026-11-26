from pathlib import Path
import os,sys,json,hashlib,contextlib,pytest
w=Path.cwd();out=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z/gen18_analysis/verification');assert os.path.ismount('/media/zhuyupei/SanStand');out.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(w/'src/alicia_grasp_modes/tests'));sys.path.insert(0,str(w/'src/alicia_flexible_grasp_supervisor/tests'))
stem=sys.argv[1];scope=sys.argv[2:];prod=['src/alicia_grasp_modes/'+x for x in ['scripts/unknown_tabletop_perception.py','src/alicia_grasp_modes/feedback_bracket_gap.py','src/alicia_grasp_modes/station_compute_wait_producer.py']];files=prod+sorted({x.split('::')[0] for x in scope});hashes=lambda:{f:hashlib.sha256((w/f).read_bytes()).hexdigest() for f in files};before=hashes()
with (out/(stem+'.log')).open('w') as log,contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):result=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(out/(stem+'.xml'))]+scope)
(out/(stem+'_manifest.json')).write_text(json.dumps(dict(test_scope=scope,source_sha256=before,source_unchanged=before==hashes(),exit_code=result),indent=2));print(stem,result);sys.exit(result)
