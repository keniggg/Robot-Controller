from pathlib import Path
import shutil,subprocess,sys,os,json,time
r=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/P3-R_20261117_161035Z_f0056b');base=r.parent.parent;sys.path.insert(0,str(r/'project/scripts'));from deadline_guard import check;check(r)
# Frozen transform module reused without relaxing its old empirical condition guard.
shutil.copy2(base/'project/perception/degradation.py',r/'project/perception/degradation.py')
for name in ['conditions.py','derive_conditions.py']:shutil.copy2(Path('/tmp/p3r_root')/name,r/'project/perception'/name)
shutil.copy2('/tmp/p3r_root/test_conditions.py',r/'project/tests/test_conditions.py')
shutil.copytree(base/'camera_history/quality_analysis/history_masks',r/'inputs/history_masks')
# Latest vision source, with one shared cooperative pause guard added to the NEW copy.
s=Path('/tmp/p3r_predictor/run_visual_validation.py').read_text()
s=s.replace("for row in public:\n            frame=", "for row in public:\n            from deadline_guard import check,PauseRequested\n            try:check(root)\n            except PauseRequested as exc:\n                save(td/'prediction_metrics_partial.json',records)\n                save(out/'pause_checkpoint.json',{'reason':str(exc),'completed_trials':manifest['trials'],'active_trial':trial['trial_id'],'active_predictions':len(records),'no_automatic_resume':True})\n                raise SystemExit(75)\n            frame=")
s=s.replace("if a.historical_probe:historical_probe(root,base)", "from deadline_guard import check\n    check(root)\n    import signal\n    def on_signal(signum,frame):save(root/'logs/USER_PAUSE_REQUESTED.json',{'signal':signum,'reason':'visual_worker_cooperative_pause'})\n    signal.signal(signal.SIGINT,on_signal)\n    if a.historical_probe:historical_probe(root,base)")
(r/'project/perception/run_visual_validation.py').write_text(s)
# The first real-history probe is immutable; this correction clarifies its placeholder clocks.
correction={'scope':'annotation only, not a replacement for completed historical availability.json','single_saved_real_frame':True,'timing_evaluated':False,'frame_age_and_loss_duration_interpretable':False,'time_domain':'historical saved frame with unknown delivery history; zero simulation-time API placeholders are not true camera timestamps','support_note':'first availability probe used raw zero-depth geometry; latest future historical runner binds exact rectification support; no segmentation accuracy claim'}
(r/'results/vision_history_probe/timing_scope_annotation.json').write_text(json.dumps(correction,ensure_ascii=False,indent=2)+'\n')
# Install version-local figure pipeline without touching old figure generators.
for p in Path('/tmp/p3r_review/project/visualization').glob('*.py'):shutil.copy2(p,r/'project/visualization'/p.name)
for name in ['rebuild_all_figures.py','validate_figure_rebuild.py']:
 p=Path('/tmp/p3r_review/scripts')/name
 if p.exists():shutil.copy2(p,r/'project/scripts'/name)
for p in Path('/tmp/p3r_review/documentation').glob('*'):
 if p.is_file():shutil.copy2(p,r/'documentation'/p.name)
env=dict(os.environ,PYTHONPATH=str(r/'project/perception'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='2',PYTHONDONTWRITEBYTECODE='1')
test=subprocess.run([sys.executable,'-B','-m','pytest','-q','-p','no:cacheprovider',str(r/'project/tests/test_conditions.py')],cwd=r,env=env,capture_output=True,text=True);(r/'logs/condition_contract_tests.log').write_text(test.stdout+test.stderr);print(test.stdout,test.stderr)
if test.returncode:raise SystemExit(test.returncode)
import ast
for p in [r/'project/perception/run_visual_validation.py',r/'project/perception/derive_conditions.py']:ast.parse(p.read_text())
subprocess.run(['git','add','project','documentation','inputs/history_masks'],cwd=r,check=True);subprocess.run(['git','-c','user.name=Thesis Local Research','-c','user.email=thesis-local@localhost','commit','-m','Add observed-mask analysis, explicitly assumed template transfer, and new version figure tracing'],cwd=r,check=True,capture_output=True)
print('ANALYSIS SOURCE FROZEN')
