import os,sys,time,json,hashlib,subprocess,xml.etree.ElementTree as ET
from pathlib import Path
C=Path(__file__).resolve().parents[1];W=C.parents[1]
N=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_contact_admission_20261013T011103Z')
release=N/'verification/gen15_phase_timestamp_release_manifest.json'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
actual=json.loads(release.read_text())['source_sha256']
assert len(actual)==908 and all(sha(W/k)==v for k,v in actual.items())
files=[Path(x).resolve() for x in sys.argv[2:]];out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=False)
source={str(p):sha(p) for p in C.rglob('*') if p.is_file() and p.suffix in ('.py','.json','.yaml')}
args=[sys.executable,'-m','pytest','-q','-p','no:cacheprovider',*[str(x) for x in files],'--junitxml='+str(out/'junit.xml')]
env=dict(os.environ)
env['PYTHONPATH']=':'.join(str(C/x) for x in ('src/alicia_flexible_grasp_supervisor/tests','src/alicia_flexible_grasp_supervisor/src','src/alicia_grasp_modes/src'))+':'+env.get('PYTHONPATH','')
env['ROS_PACKAGE_PATH']=str(C/'src')+':'+env.get('ROS_PACKAGE_PATH','')
env['PYTHONDONTWRITEBYTECODE']='1'
env['PYTHONNOUSERSITE']='1'
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):env[name]='1'
start=time.time_ns()
with (out/'pytest.log').open('w') as log:proc=subprocess.run(args,cwd=C,env=env,stdout=log,stderr=subprocess.STDOUT)
xml=ET.parse(out/'junit.xml').getroot();suites=[xml] if xml.tag=='testsuite' else list(xml.findall('testsuite'))
summary={k:sum(int(s.attrib.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
actual_same=all(sha(W/k)==v for k,v in actual.items());stage_same=all(sha(k)==v for k,v in source.items())
result=dict(passed=proc.returncode==0 and actual_same and stage_same,exit_code=proc.returncode,test_summary=summary,started_ns=start,finished_ns=time.time_ns(),argv=args,candidate_root=str(C),test_scope=[str(p.relative_to(C)) for p in files],candidate_source_sha256=source,candidate_unchanged=stage_same,actual_source_sha256=actual,actual_unchanged=actual_same,prior_release=str(release),prior_release_sha256=sha(release),junit_sha256=sha(out/'junit.xml'),log_sha256=sha(out/'pytest.log'),physical_grasp_verified=False,motion_commands_sent=False)
(out/'result.json').write_text(json.dumps(result,indent=2,sort_keys=True)+'\n');print(json.dumps({k:result[k] for k in ('passed','exit_code','test_summary','actual_unchanged','candidate_unchanged')}));print(out/'result.json')
raise SystemExit(0 if result['passed'] else 1)
