#!/usr/bin/env python3
"""Bounded, offline next-step proposal; never performs ROS I/O or physical motion."""
import os,sys,time,signal,platform,argparse,json,hashlib,tempfile
from pathlib import Path
START=time.monotonic();sys.dont_write_bytecode=True
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):os.environ[key]='1'
os.environ['ROS_MASTER_URI']='http://127.0.0.1:1'
os.sched_setaffinity(0,{min(os.sched_getaffinity(0))})
u=os.uname();platform._uname_cache=platform.uname_result(u.sysname,u.nodename,u.release,u.version,u.machine,u.machine)
class BudgetExpired(TimeoutError):pass
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--step',type=Path,required=True);p.add_argument('--out',type=Path);p.add_argument('--history-step',type=Path,action='append',default=[]);p.add_argument('--max-seconds',type=float,default=30.)
args=p.parse_args()
if not 0<args.max_seconds<=30.:p.error('--max-seconds must be positive and at most 30')
if args.out:
 OUT=args.out.resolve()
 if not OUT.is_relative_to(Path('/tmp')) if hasattr(OUT,'is_relative_to') else not str(OUT).startswith('/tmp/'):
  p.error('output must be a new directory below /tmp')
 OUT.mkdir(exist_ok=False)
else:OUT=Path(tempfile.mkdtemp(prefix='gen5_next_step_result_'))
HERE=Path(__file__).resolve().parent;deadline=START+args.max_seconds
network_attempts=[]
def audit(event,a):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):
  network_attempts.append(event);raise RuntimeError('OFFLINE_ONLY: networking and child processes prohibited')
sys.addaudithook(audit)
def guard():
 if time.monotonic()>=deadline:raise BudgetExpired('30_SECOND_OR_REQUESTED_PLANNING_BUDGET_EXHAUSTED')
def alarm(*_):raise BudgetExpired('30_SECOND_OR_REQUESTED_PLANNING_BUDGET_EXHAUSTED')
signal.signal(signal.SIGALRM,alarm);signal.setitimer(signal.ITIMER_REAL,max(.001,deadline-time.monotonic()))
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read(path):return json.loads(Path(path).read_bytes())
result=dict(status='FAILED_NO_PROPOSAL',scope=__doc__,input_step=str(args.step.resolve()),physical_actions='none; no action interfaces invoked',moveit_evaluated=False,current_physical_state_verified=False,hardware_response_or_stopping_certified=False,max_wall_seconds=args.max_seconds,cpu_affinity=sorted(os.sched_getaffinity(0)),worker_processes=1,source_sha256={},input_sha256={},failed_first_step_proofs=[])
return_code=2
try:
 guard();term=read(args.step/'terminal.json')
 result['input_sha256'][str((args.step/'terminal.json').resolve())]=sha(args.step/'terminal.json')
 if term.get('status')!='completed' or term.get('commands_published')!=1 or not term.get('archive_writer',{}).get('archive_complete'):raise ValueError('INPUT_NOT_COMPLETED_AND_ARCHIVE_COMPLETE')
 binding=read(HERE/'source_binding.json')
 for filename,v in binding.items():
  guard()
  if sha(filename)!=v['sha256']:raise ValueError('FROZEN_SOURCE_HASH_MISMATCH: '+filename)
 result['source_sha256']={k:v['sha256'] for k,v in binding.items()}
 for f in ['plan_next.py','offline_geometry.py','source_binding.json']:
  result['source_sha256'][str(HERE/f)]=sha(HERE/f)
 from offline_geometry import Geometry,STEP,BASELINE
 import numpy as np,itertools,heapq
 ctx=Geometry(args.step,guard,args.history_step);result['input_sha256'].update(ctx.input_hashes)
 result.update(actual_start_q_deg=np.degrees(ctx.q0[:6]).tolist(),recorded_sdk_target_deg=np.degrees(ctx.ref[:6]).tolist(),sdk_reference_source='exact command target event in completed archive, not a new SDK measurement',source_stamp_ns=ctx.g['source_stamp_ns'],epoch_ns=ctx.epoch,camera_fingerprint=ctx.model.fingerprint,baseline_source=str(BASELINE),actual_start_nominal_geometry=ctx.stats(ctx.q0),original35_goal_q_deg=np.degrees(ctx.goal).tolist(),planning_domain=dict(joint_bbox_lower_deg=np.degrees(ctx.boxlo).tolist(),joint_bbox_upper_deg=np.degrees(ctx.boxhi).tolist(),maximum_sum_excursion_outside_bbox_deg=float(np.degrees(2*STEP)),extra_camera_angle_gate=False,limits_changed=False),original_guard_requirements=dict(one_axis_words=22,active_physical_deg=4.8,held_physical_deg=.4,reverse_physical_deg=.5,full_board_edge_px=20.,depth_m=.12,cad_plane_m=.02),screening_margin_preference_px=24.,screen_is_continuous_proof=False)
 goal_choices=[]
 for x in (ctx.goal-ctx.q0[:6])/STEP:
  a=int(np.floor(x));b=int(np.ceil(x));goal_choices.append(sorted(set([a,b])))
 targets=[]
 for t in itertools.product(*goal_choices):
  q,_=ctx.state(t);stats=ctx.stats(q)
  if np.max(np.abs(np.degrees(q[:6]-ctx.goal)))<=1.4+1e-10 and ctx.domain(q):targets.append(t)
 result['quantized_goal_candidates']=[dict(counts=list(t),q_deg=np.degrees(ctx.state(t)[0][:6]).tolist(),geometry=ctx.stats(ctx.state(t)[0])) for t in targets]
 if not targets:raise ValueError('NO_QUANTIZED_TARGET_IN_ORIGINAL_1_4_DEG_JOINT_WINDOW_AND_FIXED_JOINT_DOMAIN; this does not prove physical infeasibility')
 zero=(0,)*6
 if zero in targets:
  result['status']='NOMINAL_GOAL_ALREADY_REACHED_NO_COMMAND';return_code=0
 else:
  h=lambda s:min(sum(abs(a-b) for a,b in zip(s,t)) for t in targets)
  maximum_steps=h(zero)+2
  result['planning_domain']['maximum_route_steps']=maximum_steps;result['planning_domain']['maximum_extra_moves_over_direct_goal']=2
  blacklist=set();cache={};attempts=[];selected=None
  search_deadline=min(deadline-5.,time.monotonic()+12.)
  for attempt in range(1,4):
   guard();heap=[(1.4*h(zero),0,zero)];cost={zero:0};parents={};expanded=0;found=None
   while heap and expanded<2500 and time.monotonic()<search_deadline:
    guard();_,g,s=heapq.heappop(heap)
    if cost.get(s)!=g:continue
    expanded+=1
    if s in targets:found=s;break
    for j in range(6):
     directions=[1] if j==2 and all(t[2]>=0 for t in targets) else [-1] if j==4 and all(t[4]<=0 for t in targets) else [-1,1]
     for d in directions:
      if s==zero and (j,d) in blacklist:continue
      t=list(s);t[j]+=d;t=tuple(t);ng=g+1
      if ng+h(t)>maximum_steps or cost.get(t,100000)<=ng:continue
      q,_=ctx.state(t)
      if not ctx.domain(q):continue
      key=(s,j,d)
      if key not in cache:cache[key]=ctx.screen(s,j,d)
      scr=cache[key]
      if scr is None:continue
      cost[t]=ng;parents[t]=(s,j,d,scr)
      priority=ng+1.4*h(t)-.012*min(50.,scr['sampled_edge_px'])-.18*t[2]
      heapq.heappush(heap,(priority,ng,t))
   attempts.append(dict(attempt=attempt,expanded_states=expanded,discovered_states=len(cost),goal_found=found is not None,elapsed_seconds=time.monotonic()-START))
   result['search_attempts']=attempts
   if found is None:raise ValueError('BOUNDED_SEARCH_FOUND_NO_ROUTE; expansion/time/sampling restrictions are not a physical infeasibility proof')
   sequence=[];s=found
   while s!=zero:
    prev,j,d,scr=parents[s];q,ref=ctx.state(prev);nq,nref=ctx.state(s);_,sdk=ctx.contract(q,ref,j,d)
    sequence.append(dict(joint=j+1,words=22*d,starting_counts=list(prev),ending_counts=list(s),starting_nominal_q_deg=np.degrees(q[:6]).tolist(),nominal_end_q_deg=np.degrees(nq[:6]).tolist(),nominal_sdk_target_deg=np.degrees(sdk[:6]).tolist(),nominal_geometry=ctx.stats(nq),screen=scr,full_continuous_geometry_proof_performed=False));s=prev
   sequence.reverse();first=sequence[0];j=first['joint']-1;d=first['words']//22
   try:
    proof,batch,target=ctx.prove_first(j,d)
   except (ValueError,RuntimeError) as exc:
    result['failed_first_step_proofs'].append(dict(joint=j+1,words=22*d,reason=str(exc)));blacklist.add((j,d));continue
   guard();cells=OUT/'first_step_continuous_cells.npz';np.savez_compressed(cells,camera_lower=batch[0],camera_upper=batch[1])
   with np.load(cells) as loaded:assert np.array_equal(loaded['camera_lower'],batch[0]) and np.array_equal(loaded['camera_upper'],batch[1])
   selected=dict(joint=j+1,words=22*d,source_start='actual archived post_hold',sdk_target_deg=np.degrees(target[:6]).tolist(),geometry_proof=proof,continuous_cells_path=str(cells),continuous_cells_sha256=sha(cells),execution_authorized_by_this_artifact=False)
   first['full_continuous_geometry_proof_performed']=True
   result.update(status='OFFLINE_NEXT_STEP_GEOMETRY_PASSED',next_single_axis_proposal=selected,conditional_nominal_route=sequence,search_attempts=attempts,nominal_goal=sequence[-1]['nominal_geometry']);return_code=0;break
  if selected is None:raise ValueError('NO_FIRST_STEP_PASSED_ORIGINAL_CONTINUOUS_PROOF_WITHIN_THREE_ATTEMPTS')
 # Reject a changed source or archived input rather than issuing a proposal against mixed files.
 for filename,digest in {**result['source_sha256'],**result['input_sha256']}.items():
  guard()
  if sha(filename)!=digest:raise ValueError('SOURCE_OR_INPUT_CHANGED_DURING_PLANNING: '+filename)
except Exception as exc:
 result.update(status='FAILED_NO_PROPOSAL',reason=str(exc),error_type=type(exc).__name__);result.pop('next_single_axis_proposal',None);return_code=2
finally:
 signal.setitimer(signal.ITIMER_REAL,0)
 result.update(elapsed_wall_seconds=time.monotonic()-START,network_or_child_process_attempts=network_attempts,limitations=['Only the first start is measured. Later poses assume exact signed 22-word actual increments while preserving the initial SDK-minus-measured bias.','Every physical next step requires fresh source/feedback/SDK checks, a new original full geometry proof and MoveIt validation.','RGB-independent view angle is not measured here; angle predictions use frozen FK and hand-eye.','No failed motion is relabeled; no latest physical state or permission is inferred from a completed historical input.'])
 with (OUT/'proposal.json').open('x') as f:json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
 assert read(OUT/'proposal.json')==result
 print(json.dumps(dict(status=result['status'],output=str(OUT/'proposal.json'),elapsed_wall_seconds=result['elapsed_wall_seconds'],next_joint=result.get('next_single_axis_proposal',{}).get('joint'),next_words=result.get('next_single_axis_proposal',{}).get('words'),reason=result.get('reason')),ensure_ascii=False),flush=True)
sys.exit(return_code)
