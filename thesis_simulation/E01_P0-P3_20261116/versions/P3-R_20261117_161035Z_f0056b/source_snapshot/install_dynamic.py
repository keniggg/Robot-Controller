from pathlib import Path
import json,shutil,subprocess,sys,os,time,concurrent.futures,hashlib
r=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/P3-R_20261117_161035Z_f0056b');sys.path.insert(0,str(r/'project/scripts'));from deadline_guard import check;check(r)
for name in ['run_dynamic_pilot.py','test_dynamic_contracts.py']:shutil.copy2(Path('/tmp/p3r_dynamics')/name,r/'project/simulation'/name)
shutil.copy2('/tmp/p3r_root/run_owned.py',r/'project/scripts/run_owned.py')
for name in ['P3R_acceptance_matrix.csv','P3R_review_plan.md']:
 p=Path('/tmp/p3r_review')/name
 if p.exists():shutil.copy2(p,r/'documentation'/name)
for name in ['PREDICTOR_AVAILABILITY.md','source_component_audit.json']:shutil.copy2(Path('/tmp/p3r_predictor')/name,r/'documentation'/name)
plan={'scope':'P3-R finite dynamic observation validation, not formal E01/autonomous production grasp','max_trials':3,'objects':'analytic box40x30x12.5mm, smallbox15x12x12.5mm, cylinder20diax12.5mm; none asserted YOLO carton trained category','task_object_priority':'actual carton class audited; no measured CAD/instance identity so no fake digital twin trial','initialization':'one state restore at recorded230s per trial','commands':'9324 frozen8channel historical controls at2ms, then <=1s final-command hold','camera_fps':15,'stages':['S0初始观察','S1接近','S2首接触','S3持续闭合','S4双侧接触后保持'],'S4_criterion':'last0.5s bilateral MuJoCo numeric force >1e-6N each; no calibrated skin force/lift claim','prediction_every_regular_frames':5,'WSL_service_dependency':False,'WSL_note':'user starting WSL; this fixed-input dynamics and local CPU YOLO branch does not use remote service','collision_solver_limits':'unchanged; stop and retain unexpected collision/numeric/range failures; no auto tuning/retry','full_object_pose':'availability audit; visible-surface centroid/PCA only if genuine predicted mask supports it','deadline_policy':'deadline_policy.json','old_records':'immutable parent37 anchor hashes; old63frames/43checks/11fig not rerun'}
(r/'project/configs/preregistered_protocol.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',PYTHONPATH=str(r/'project/simulation')+':'+str(r/'project/perception'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='2')
files=[r/'project/simulation/test_dynamic_contracts.py',r/'project/tests/test_visual_observer.py']
def one(p):
 start=time.monotonic();x=subprocess.run([sys.executable,'-B','-m','pytest','-q','-p','no:cacheprovider',str(p)],cwd=r,env=env,capture_output=True,text=True);(r/'logs'/(p.stem+'_frozen.log')).write_text(x.stdout+x.stderr);return {'file':str(p.relative_to(r)),'returncode':x.returncode,'wall_s':time.monotonic()-start,'output':x.stdout+x.stderr}
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as ex:results=list(ex.map(one,files))
(r/'reports/frozen_component_contracts.json').write_text(json.dumps({'workers':2,'reason':'2 independent new frozen test files; max8; old43 not rerun','results':results},ensure_ascii=False,indent=2)+'\n');print(json.dumps(results,ensure_ascii=False))
if any(x['returncode'] for x in results):raise SystemExit(1)
subprocess.run(['git','add','project','documentation','reports','source_snapshot','parent_binding.json','storage_binding.json','deadline_policy.json','PRODUCTION_EXCLUSION.md','.gitignore','inputs'],cwd=r,check=True)
subprocess.run(['git','-c','user.name=Thesis Local Research','-c','user.email=thesis-local@localhost','commit','-m','Freeze P3-R bounded true dynamics, predictor availability and user deadline'],cwd=r,check=True,capture_output=True)
print('DYNAMIC SOURCE FROZEN',subprocess.check_output(['git','rev-parse','HEAD'],cwd=r,text=True).strip())
