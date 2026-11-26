"""Synthetic messages only. The ROS master, subscribers, publishers and devices are never initialized."""
import ast,hashlib,importlib.util,io,json,sys,tempfile,threading,time
from pathlib import Path
from collections import OrderedDict,deque,Counter
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
here=Path(__file__).resolve().parent
C=here/'candidate';old=Path('/tmp/gen5_wide_settle20.q46g_0z2')
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
def forbid(event,args):
    if event=='subprocess.Popen' and tuple(args[1])==('uname','-p'):return
    if event=='subprocess.Popen' and tuple(args[1][:2])==('file','-b') and Path(args[1][2]).resolve()==Path(sys.executable).resolve():return
    if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen'):
        raise AssertionError('offline fixture denied '+event)
    if event=='open' and isinstance(args[0],str) and args[0].startswith(('/dev/tty','/dev/serial','/dev/video','/dev/bus/usb','/dev/hidraw')):
        raise AssertionError('offline fixture denied device')
sys.addaudithook(forbid)
sys.path.insert(0,str(C));sys.path.insert(1,str(work/'src/alicia_flexible_grasp_supervisor/src'))
import bounded_board_centering as bc
from continuous_rgb_retention import ContinuousRgbRetention,RGB,PROVENANCE
spec=importlib.util.spec_from_file_location('offline_base',work/'.runtime/bounded_joint_response_diagnostic.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
from sensor_msgs.msg import Image,JointState
from std_msgs.msg import Header,String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from diagnostic_msgs.msg import DiagnosticArray
import genpy
T=genpy.Time
cases={}
def chk(n,b):
 assert b,n
 cases[n]=True
def buf(obj):
 o=io.BytesIO();obj.serialize(o);return o.getvalue()
def stamp(n):return T(n//10**9,n%10**9)
def image(n,payload=b'abc'):
 return Image(header=Header(stamp=stamp(n),frame_id='camera_link'),height=1,width=1,encoding='rgb8',step=3,data=payload)
def tf(n):
 a=TransformStamped(header=Header(stamp=stamp(n),frame_id='camera_link'),child_frame_id='board')
 a.transform.rotation.w=1.;a.transform.translation.x=.3;return a
def joint(n):return JointState(header=Header(stamp=stamp(n)),name=base.NAMES,position=[0.]*6+[.04])
def quality(n):return String(data=json.dumps(dict(source_stamp_ns=n,board_frame='board',pose_ok=True,charuco_count=52,edge_clearance_px=20,reprojection_rms_px=0.2,camera_model_fingerprint='synthetic',intrinsics_source='realsense_runtime',board_size=[12,9],dictionary_id='DICT_5X5_100',square_length_m=.015,marker_length_m=.01125)))
class Sink:
 def __init__(self,fail):self.rows=[];self.fail=fail
 def write(self,topic,record,st,**kw):
  if topic==self.fail: raise OSError('injected write failure '+topic)
  self.rows.append((topic,record[1]))
 def close(self):pass
def fake_init(s,args,d):
 s.out=d;s.lock=threading.RLock();s.pair_changed=threading.Condition(s.lock);s.pair_generation=0;s.closed=False;s.subs=[];s.events=io.StringIO();s.bag=Sink(args.fail)
 s.accepted=deque();s.reference=deque();s.rgb,s.quality,s.board=(OrderedDict() for i in range(3));s.model_fingerprint=s.board_frame=None;s.state={};s.epoch=s.frozen_epoch=1;s.fault=None;s.expected_words=None;s.bootstrap_sync_origin=None;s.camera_backend=object();s.fk=lambda q: np.eye(4);s.buffer=N(lookup_transform=lambda *a:TransformStamped(transform=type(tf(0).transform)(rotation=type(tf(0).transform.rotation)(w=1))))
 s.started_ns=1;s.deadline=time.monotonic()+3
 (d/'robot_description.urdf').write_text('synthetic fixture')
def synthetic_guard(s):
 if s.fault:raise RuntimeError(s.fault)
now=10**9;mono=10**9
model=N(fingerprint='synthetic',intrinsics=object(),sdk=N(rs2_project_point_to_pixel=lambda intr,p:[300,210]))
cls=bc.make_diagnostic_class(base)
# Stub live environment and calibration, while exercising original live cache,
# pairing, candidate guards, writer thread and keyframe selection/write code.
from contextlib import ExitStack
with ExitStack() as q:
 for owner,attribute,val in [(base.Diagnostic,'__init__',fake_init),(base.Diagnostic,'guard',synthetic_guard),(cls,'check_model_identity',lambda s:True),(base.rospy.Time,'now',classmethod(lambda c:stamp(now))),(base.rospy,'get_name',lambda:'fixture'),(base.rosgraph,'get_master_uri',lambda:'offline'),(base.CAMERA,'read_runtime_camera_parameters',lambda *a:{}),(base.CAMERA,'runtime_color_model_evidence',lambda *a:{}),(base.CAMERA,'RuntimeColorModel',lambda *a,**k:model),(bc.wrist.time,'monotonic_ns',lambda:mono)]:
  q.enter_context(patch.object(owner,attribute,val))
 def scenario(fail=None):
  global now,mono
  with tempfile.TemporaryDirectory() as td:
   d=Path(td);o=cls(N(fail=fail),d)
   sources=[1_000_000_000,1_100_000_000,1_500_000_000,1_600_000_000,1_050_000_000,1_100_000_000]
   hosts=[1_000_000_000,1_100_000_000,1_400_000_000,1_600_000_000,1_700_000_000,1_750_000_000]
   selected_for_snapshot=1_100_000_000
   for i,(src,wall) in enumerate(zip(sources,hosts)):
    mono=wall; now=src+1_000_000
    a=joint(src); dep=image(src,b'12');dep.encoding='16UC1';dep.step=2
    for topic,msg in [('/alicia_d/accepted_joint_states',a),('/alicia_d/control_reference',a),('/alicia_d/sdk_command',a),('/alicia_d/sdk_diagnostics',DiagnosticArray()),(base.RGB,image(src)),(bc.motor.DEPTH,dep),('/charuco/quality',quality(src)),('/tf',TFMessage([tf(src)]))]:
     o.receive(topic,msg)
    if i==1 and not fail:
     assert src not in o.saved_rgb
     got=o.snapshot('offline_test')
     assert got['source_stamp_ns']==src and got['board_observation']['source_stamp_ns']==src
    if fail and i==0:break
   if fail:
    end=time.monotonic()+2
    while o.archive_writer.failure is None and time.monotonic()<end:time.sleep(.001)
    try:o.guard()
    except RuntimeError as e:assert 'injected write failure' in str(e)
    else:raise AssertionError('failure did not reach guard')
   else:
    o.event('synthetic_event',key='only')
    chk('all_control_and_observation_caches_received_every_input',len(o.accepted)==6 and len(o.reference)==6 and set(o.rgb)==set(sources) and len(o.board)==5 and o.pair_generation==18)
   o.close()
   rs=json.loads((d/'continuous_rgb_retention.json').read_bytes()); rows=o.bag.rows
   if fail:
    chk('incomplete_'+fail.split('/')[-1],not rs['complete'] and not o.writer_summary['archive_complete'] and 'injected write failure' in o.writer_summary['failure'])
    if fail==RGB:chk('failed_image_cannot_emit_orphan_provenance',not any(t==PROVENANCE for t,_ in rows))
    if fail==PROVENANCE:chk('failed_provenance_explicit_unpaired_image',rs['rgb_without_successful_provenance']==[sources[0]])
    return
   counts=Counter(t for t,_ in rows)
   chk('all_quality_tf_joint_sdk_and_event_records_preserved',all(counts[t]==6 for t in ['/alicia_d/accepted_joint_states','/alicia_d/control_reference','/alicia_d/sdk_command','/alicia_d/sdk_diagnostics','/charuco/quality','/tf']) and counts['/bounded_response/events']==1)
   chk('snapshot_original_rgb_and_z16_bytes_preserved', [b for t,b in rows if t=='/bounded_response/snapshot_rgb']==[buf(image(selected_for_snapshot))] and counts['/bounded_board/snapshot_depth']==1 and Image().deserialize(next(b for t,b in rows if t=='/bounded_board/snapshot_depth')).data==b'12')
   rgb_ids=[Image().deserialize(b).header.stamp.to_nsec() for t,b in rows if t==RGB]
   prov_ids=[json.loads(String().deserialize(b).data)['source_stamp_ns'] for t,b in rows if t==PROVENANCE]
   chk('actual_serialized_rgb_provenance_one_to_one',rgb_ids==prov_ids==[sources[0],sources[3]])
   chk('source_and_monotonic_spacing_duplicates_and_out_of_order_counted',rs['selected']==rs['written_rgb']==rs['written_provenance']==2 and rs['eligible_unique']==5 and rs['skipped_insufficient_source_spacing_or_late']==2 and rs['skipped_insufficient_monotonic_spacing']==1 and rs['complete'] and not rs['full_continuous_rgb_saved'])
 scenario();scenario(RGB);scenario(PROVENANCE)
 # Execute the unchanged outer runner's real try/except/finally AST with
 # an in-memory missing-pair injection and original run exception.
 with tempfile.TemporaryDirectory() as td:
  sid=Path(td);args=N(fail=None,execute=False)
  instance=cls(args,sid)
  original_error=RuntimeError('injected original guard failure')
  def fault_after_admission():
   instance.rgb_retention.choose(888_000_000,888_000_000)
   raise original_error
  instance.run=fault_after_admission
  tree=ast.parse((C/'wider_board_step.py').read_text())
  outer=next(node for node in tree.body if isinstance(node,ast.Try) and 'experiment.close()' in ast.get_source_segment((C/'wider_board_step.py').read_text(),node))
  ctx=dict(Probe=lambda *a:instance,args=args,sid=sid,experiment=None,terminal=dict(status='failed'),base=base,
           record_failure_tail=lambda *a,**kw:dict(simulated=True),signal=N(setitimer=lambda *a:None,ITIMER_REAL=0),json=json)
  try:exec(compile(ast.Module(body=[outer],type_ignores=[]),'wider_board_step.py','exec'),ctx)
  except RuntimeError as e:assert e is original_error
  else:raise AssertionError('original failure lost')
  terminal=json.loads((sid/'terminal.json').read_text());summ=json.loads((sid/'archive_writer_summary.json').read_text())
  chk('original_run_failure_and_terminal_preserved_on_missing_pair',terminal['reason']==str(original_error) and terminal['status']=='failed' and terminal['archive_writer']==summ and not summ['archive_complete'] and summ['retention_failure']==summ['failure']=='continuous RGB retention evidence is incomplete')
sam=ContinuousRgbRetention()
chk('exact_500ms_boundary',sam.choose(1,1) and not sam.choose(500000000,500000000) and sam.choose(500000001,500000001))
chk('negative_age_and_duplicate_never_backfill',not sam.choose(0,9*10**9) and not sam.choose(1,9*10**9))
code=lambda p:ast.parse(p.read_text())
def methods(p):
 return {x.name:ast.dump(x,include_attributes=False) for x in ast.walk(code(p)) if isinstance(x,ast.FunctionDef)}
for f,allow in [('bounded_wrist_response_diagnostic.py',{'make_diagnostic_class','__init__','receive'}),('bounded_board_centering.py',{'make_diagnostic_class','__init__','write_raw','close'})]:
 a,b=methods(old/f),methods(C/f);changes={k for k in set(a)|set(b) if a.get(k)!=b.get(k)}
 chk('unchanged_guards_and_motion_logic_'+f,changes==allow)
print(json.dumps(dict(cases=cases,passed=len(cases),physical_commands=0,ros_nodes_started=0,device_handles_opened=0),indent=2))
