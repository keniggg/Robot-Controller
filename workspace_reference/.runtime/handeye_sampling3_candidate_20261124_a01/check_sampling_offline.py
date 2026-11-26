"""Check retained original safety guards with controlled offline records."""
import ast,json,time,threading,hashlib
from pathlib import Path
from types import SimpleNamespace as N
D=Path(__file__).resolve().parent;R=D.parents[1];W=R/'.worktrees/protocol-v3-upgrade'
M=R/'.runtime/diagnostic_checkpoints/gen5_archive2hz_20261123T072301762390Z/archive_candidate/candidate'
read=lambda f:ast.parse(f.read_text())
def fn(tree,name):
 return next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
for name in ['guard','execute_step']:
 old=fn(read(M/'bounded_wrist_response_diagnostic.py'),name)
 new=fn(read(D/'bounded_wrist_response_diagnostic.py'),name)
 if name=='execute_step':
  class RestoreSampling(ast.NodeTransformer):
   def visit_Expr(self,node):
    if isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name) and node.value.func.id=='extended_hold_evidence':
     return ast.parse('self.stable_hold_recording(3.)').body[0]
    return node
  old=RestoreSampling().visit(old)
 assert ast.dump(old,include_attributes=False)==ast.dump(new,include_attributes=False),name
assert (M/'bounded_board_centering.py').read_bytes()==(D/'bounded_board_centering.py').read_bytes()
for name in ['SingleAxisContract']:
 assert (M/'joint_contract.py').read_bytes()==(D/'joint_contract.py').read_bytes()
guard=fn(read(W/'.runtime/bounded_joint_response_diagnostic.py'),'guard')
ns={'time':time,'rospy':N(is_shutdown=lambda:False,Time=N(now=lambda:N(to_nsec=lambda:5_000_000_000)))}
exec(compile(ast.Module(body=[guard],type_ignores=[]),'original_guard','exec'),ns)
binding=fn(read(D/'bounded_wrist_response_diagnostic.py'),'validate_source_binding')
exec(compile(ast.Module(body=[binding],type_ignores=[]),'original_source_binding','exec'),ns)
cases=[]
for kind in ['fresh','stale_accepted_receipt','stale_accepted_stamp','stale_sdk_stamp','status_unconfirmed','protection_active','wrong_ownership']:
 now=time.monotonic();msg=N(header=N(frame_id='sdk_manual',stamp=N(to_nsec=lambda:4_950_000_000)))
 state={'status':'CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE','status_received':now,'accepted_received':now,'/alicia_d/feedback_ready':True,'/alicia_d/protection_latched':False,'/gui/joint_direct_mode':True,'task_active':False}
 sdk=4_950_000_000
 if kind=='stale_accepted_receipt':state['accepted_received']=now-.31
 if kind=='stale_accepted_stamp':msg.header.stamp=N(to_nsec=lambda:4_699_000_000)
 if kind=='stale_sdk_stamp':sdk=4_699_000_000
 if kind=='status_unconfirmed':state['status']='UNCONFIRMED:CONFIRMED_FEEDBACK_STALE'
 if kind=='protection_active':state['/alicia_d/protection_latched']=True
 if kind=='wrong_ownership':state['/gui/joint_direct_mode']=False
 probe=N(lock=threading.RLock(),deadline=now+10,fault=None,bootstrap_phase=None,state=state,accepted=[msg],reference=[msg],epoch=1)
 try:
  ns['guard'](probe)
  ns['validate_source_binding'](5_000_000_000,1,msg.header.stamp.to_nsec(),sdk)
  accepted=True
 except RuntimeError:accepted=False
 assert accepted==(kind=='fresh'),kind
 cases.append({'case':kind,'accepted':accepted,'pass':True})
out={'cases':cases,'passed':len(cases),'guard_and_snapshot_ast_identical':True,'execute_step_only_post_arrival_measurement_changed':True,'joint_contract_bytes_identical':True,'physical_commands':0,'ros_connections':0,'scope':'Specific safety-regression checks for restoring original three-second calibration sampling.'}
with (D/'offline_check.json').open('x') as f:json.dump(out,f,indent=2)
print(json.dumps(out))
