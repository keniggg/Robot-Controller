"""Offline, exact-current FK endpoint timing. No network, ROS, or motion."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', NUMEXPR_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import sys, argparse, hashlib, json, socket, time, resource, copy
import shutil
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/evidence_compare')
parser=argparse.ArgumentParser();parser.add_argument('--name',required=True);parser.add_argument('--first-pass',type=int,default=8);parser.add_argument('--clock-scale',type=float,default=1.);parser.add_argument('--profile',action='store_true');parser.add_argument('--seed-fraction',type=float,default=0.);parser.add_argument('--solver',choices=['slsqp','least_squares','homotopy','maximize_gain'],default='slsqp');parser.add_argument('--seed-id',type=int,default=-1);parser.add_argument('--source',default='current_source_exact_r3');parser.add_argument('--only-gap',type=int,default=-1);parser.add_argument('--prior-goal-counterfactual',action='store_true');parser.add_argument('--proposal-image-reserve-px',type=float,default=4.);parser.add_argument('--max-seconds',type=float,default=2.);parser.add_argument('--record-admission-times',action='store_true');args=parser.parse_args()
assert Path(args.name).name==args.name and args.name not in ('.','..')
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
storage=select('ssd');storage_binding=storage.validate(B/args.name)
resource_budget=dict(affinity_cpu_count=len(os.sched_getaffinity(0)),load_average=os.getloadavg(),
    memory_info_first_four_lines=Path('/proc/meminfo').read_text().splitlines()[:4],
    io_pressure=Path('/proc/pressure/io').read_text(),ssd_free_bytes=shutil.disk_usage(B).free,
    workers=1,math_library_threads=1,reason='Two exact timing comparisons run sequentially to avoid mutual CPU timing interference.')
class OfflineSocket(socket.socket):
    def __new__(cls,*a,**kw):raise RuntimeError('No socket or ROS I/O in FK replay')
socket.socket=OfflineSocket
sys.path[:0]=[str(W/'src/alicia_grasp_modes/src'),str(W/'src/alicia_flexible_grasp_supervisor/src')]
import numpy as np
import scipy
from scipy.optimize import minimize, least_squares, OptimizeResult
from alicia_grasp_modes import reachable_observation_views as views
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
I=B/args.source; meta=json.loads((I/'source.json').read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(I/'source.npz')==meta['source_npz_sha256']
assert all(v['exact'] for k,v in meta['checks'].items())
with np.load(I/'source.npz') as data: arrays={k:data[k].copy() for k in data.files}
source=copy.deepcopy(meta['source'])
source.update({k:arrays[k] for k in ['points_base','corners_base','center_base','tool_from_camera','base_from_tool']})
source['arrival_projection']=dict(audit=meta['arrival_audit'],**{k:arrays[k] for k in ['prism_base','rgb_valid','invalid_integral']})
model=Path(meta['model_path']);assert sha(model)==meta['model_sha256']
fk=SerialUrdfFk(model.read_text(),['Joint%d'%i for i in range(1,7)])
kwargs=dict(source=source,current_joint_positions=meta['current_joint_positions'],fk=fk,
 gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003),
 opening_width_m=meta['opening_width_m'],gaps=meta['gaps'],depth_uncertainty_m=.003,
 side_depth_uncertainty_m=meta['original_search_audit']['optical_side_uncertainty_m'],
 joint_error_bounds_rad=meta['joint_error_bounds_rad'],endpoint_error_bounds_rad=meta['endpoint_error_bounds_rad'],
 predicted_gain_target_m=.002,max_directions=2,max_iterations=96,max_seconds=args.max_seconds,proposal_image_reserve_px=args.proposal_image_reserve_px)
if args.only_gap>=0:kwargs['gaps']=[meta['gaps'][args.only_gap]]
path=Path(views.__file__);raw=path.read_text();original_sha=sha(path)
admission_events=[]
class AdmissionRecordingList(list):
    def __init__(self,clock,started):super().__init__();self.clock=clock;self.started=started
    def append(self,row):
        admission_events.append(dict(actual_elapsed_sec=time.monotonic()-wall0,shared_clock_elapsed_sec=self.clock()-self.started,
            direction_gap_index=row['direction_gap_index'],exposure_target_multiplier=row['exposure_target_multiplier'],
            all_final_ok_fields_true=all(v['ok'] for v in row['endpoint_checks'].values() if isinstance(v,dict) and 'ok' in v),
            configured_shared_max_seconds=args.max_seconds,execution_authority=False))
        return super().append(row)
if args.record_admission_times:
    assert raw.count('    candidates = []\n')==1
    raw=raw.replace('    candidates = []\n','    candidates = _AdmissionRecordingList(clock, started)\n',1)
if args.first_pass!=8:
    assert 8 <= args.first_pass <= 96
    raw=raw.replace('first_pass_iterations = min(8, max_iterations)', 'first_pass_iterations = min(%d, max_iterations)'%args.first_pass)
if args.first_pass!=8 or args.record_admission_times:
    ns=dict(views.__dict__,_AdmissionRecordingList=AdmissionRecordingList);exec(compile(raw,str(path)+'<offline_instrumented_diagnostic>','exec'),ns)
    generate=ns['generate_reachable_observation_views']
else:ns=views.__dict__;generate=views.generate_reachable_observation_views
counts=[]
def recorded_minimize(objective,x,*pargs,**kw):
    stats=dict(objective_count=0,inequality_count=0,objective_sec=0.,inequality_sec=0.)
    counts.append(stats)
    if args.prior_goal_counterfactual:
        prior=json.loads((B/'previous_accepted_source_exact_r1/source.json').read_text())
        pa=json.loads(Path(prior['source_audit_path']).read_text())
        q=pa['selected']['observation_view']['proposal']['q']
        stats['historical_goal_counterfactual_only']=q
        return OptimizeResult(x=q,nit=1,success=False,message='historical endpoint diagnostic only; never a numerical initialization or motion authority')
    def timed(f,key):
        def call(q):
            started=time.perf_counter();stats[key+'_count']+=1
            try:return f(q)
            finally:stats[key+'_sec']+=time.perf_counter()-started
        return call
    if args.seed_fraction:
        assert 0. <= args.seed_fraction <= 1.
        x=np.asarray(x)+args.seed_fraction*(np.mean(np.asarray(kw['bounds']),axis=1)-x)
        stats['diagnostic_seed']=x.tolist()
    if args.seed_id>=0:
        bounds=np.asarray(kw['bounds'])
        rng=np.random.RandomState(args.seed_id)
        x=np.clip(np.asarray(x)+rng.uniform(-.5,.5,len(x))*(bounds[:,1]-bounds[:,0]),bounds[:,0]+1e-8,bounds[:,1]-1e-8)
        stats['diagnostic_seed']=x.tolist()
    kw=dict(kw,constraints=[dict(c,fun=timed(c['fun'],'inequality')) for c in kw['constraints']])
    if args.solver=='maximize_gain':
        fun=kw['constraints'][0]['fun']
        def feasibility(q):
            values=fun(q).copy();values[48:51]=1.
            return values
        def gain_objective(q):return -min(fun(q)[48:50])
        r=minimize(gain_objective,x,method='SLSQP',bounds=kw['bounds'],constraints=[dict(type='ineq',fun=feasibility)],options=kw['options'],callback=kw['callback'])
        stats['non_authorizing_maximum_gain_minimum_original_inequality']=float(np.min(fun(r.x)))
        stats['non_authorizing_maximum_gain_exposure_inequalities']=fun(r.x)[48:51].tolist()
        return r
    if args.solver=='homotopy':
        fun=kw['constraints'][0]['fun']; initial=fun(x)
        offset=np.zeros_like(initial);offset[48:51]=-np.minimum(initial[48:51],0.)
        stages=[];q=np.asarray(x);total=0;allocation=kw['options']['maxiter']//5
        for fraction in (0.,.25,.5,.75,1.):
            def relaxed(q):return fun(q)+offset*(1.-fraction)
            opts=dict(kw['options'],maxiter=allocation-1)
            r=minimize(timed(objective,'objective'),q,method='SLSQP',bounds=kw['bounds'],constraints=[dict(type='ineq',fun=relaxed)],options=opts)
            q=r.x;total+=int(r.nit)
            stages.append(dict(fraction=fraction,nit=int(r.nit),success=bool(r.success),message=str(r.message),min_original=float(np.min(fun(q)))))
        stats['non_authorizing_seed_homotopy']=stages
        return OptimizeResult(x=q,nit=total,success=r.success,message=r.message)
    if args.solver=='least_squares':
        bounds=np.asarray(kw['bounds'])
        def residual(q):
            values=kw['constraints'][0]['fun'](q)
            stats['last_minimum_inequality']=float(np.min(values))
            stats['last_worst_inequality_indices']=np.argsort(values)[:5].tolist()
            return np.minimum(values,0.)
        r=least_squares(residual,x,bounds=(bounds[:,0],bounds[:,1]),max_nfev=kw['options']['maxiter'],ftol=1e-12,xtol=1e-12,gtol=1e-12)
        stats['least_squares_cost']=float(r.cost)
        return OptimizeResult(x=r.x,nit=r.nfev,success=r.success,message=r.message)
    return minimize(timed(objective,'objective'),x,*pargs,**kw)
ns['_backend']=lambda:recorded_minimize
real_clock=time.monotonic
assert 1. <= args.clock_scale <= 20.
kwargs['clock']=lambda:real_clock()/args.clock_scale
profile=None
if args.profile:
    import cProfile
    profile=cProfile.Profile();profile.enable()
wall0,cpu0=real_clock(),time.process_time();rows,audit=generate(**kwargs);wall,cpu=real_clock()-wall0,time.process_time()-cpu0
if profile:profile.disable()
assert sha(path)==original_sha
def plain(x):
 if isinstance(x,dict):return {str(k):plain(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [plain(v) for v in x]
 if isinstance(x,np.ndarray):return x.tolist()
 if isinstance(x,np.generic):return x.item()
 return x
result=dict(schema=1,kind='offline_frozen_source_fk_endpoint_diagnostic_only',name=args.name,
 storage_binding=storage_binding,resource_budget_before=resource_budget,
 input_metadata_sha256=sha(I/'source.json'),source_npz_sha256=sha(I/'source.npz'),source_audit_path=meta['source_audit_path'],
 original_source_sha256=original_sha,diagnostic_source_sha256=hashlib.sha256(raw.encode()).hexdigest(),
 first_pass_iterations=args.first_pass,clock_scale=args.clock_scale,diagnostic_seed_fraction=args.seed_fraction,diagnostic_seed_id=args.seed_id,diagnostic_solver=args.solver,only_gap=args.only_gap,prior_goal_counterfactual=args.prior_goal_counterfactual,proposal_image_reserve_px=args.proposal_image_reserve_px,original_2second_wall_budget=args.clock_scale==1. and args.max_seconds==2.,configured_shared_max_seconds=args.max_seconds,admission_events=admission_events,admission_append_only_instrumentation=args.record_admission_times,
 original_physical_gates_unchanged=True,actual_wall_sec=wall,cpu_sec=cpu,max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
 numpy_version=np.__version__,scipy_version=scipy.__version__,python=sys.executable,backend_preimported=True,all_array_hashes_match_original_audit=meta.get('all_array_hashes_exact',False),source_comparison_kind=meta.get('source_comparison_kind','all 13 captured original input hash/transform fields exact'),
 audit=audit,candidates=rows,solver_call_costs=counts,execution_authority=False,complete_path_checked=False,
 ROS_imported='rospy' in sys.modules,source_clock_or_input_freshness_authority=False,
 limitations=['Frozen source numerical endpoint replay only; no live freshness, ROS service, collision scene, whole path or execution authority.',
 'Any clock scale > 1 expands the offline diagnostic CPU search only and is not an online result or allowed timing change.',
 'Changing first-pass iterations is a local diagnostic derivation; production source bytes were not changed.',
 ('All captured input array/transform hashes and arrival projection metadata match the sealed original; freshness and execution authority are not restored.' if meta.get('all_array_hashes_exact') else 'Later-frame source is reconstructed from actual sealed RGB-D, TF, detector projection and registered measured surface. No full source audit exists for comparison; no freshness, contact or execution authority is restored.')])
out=B/args.name;storage.validate(out,expected=storage_binding);out.mkdir(parents=True,exist_ok=False)
(out/'result.json').write_text(json.dumps(plain(result),indent=2,allow_nan=False)+'\n')
if profile:
 import pstats
 profile.dump_stats(str(out/'profile.pstats'))
 with (out/'profile.txt').open('w') as f:pstats.Stats(profile,stream=f).sort_stats('cumtime').print_stats(40)
print(json.dumps(dict(name=args.name,count=len(rows),status=audit['status'],wall_sec=wall,cpu_sec=cpu,
 directions=[dict(gap=d['gap_index'],phase=d['search_phase'],nit=d.get('iterations'),seconds=d.get('elapsed_sec'),accepted=d['accepted'],reason=d.get('reason')) for d in audit['directions']]),indent=2))
