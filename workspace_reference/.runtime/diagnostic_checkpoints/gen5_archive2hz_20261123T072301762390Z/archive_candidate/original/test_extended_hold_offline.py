import ast,json,math,threading,sys
from pathlib import Path
from types import SimpleNamespace as N
import numpy as np

def offline(event,args):
    if event in ('socket.connect','socket.bind','socket.sendto'):
        raise RuntimeError('offline test cannot access network')
sys.addaudithook(offline)
w=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
ns={'np':np,'math':math,'ARM_NAMES':tuple('Joint%d'%i for i in range(1,7))}
tree=ast.parse((w/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/stationary_following.py').read_text())
for name in ['_window','accepted_stationary_window']:
    f=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name==name)
    exec(compile(ast.Module(body=[f],type_ignores=[]),name,'exec'),ns)
p=Path(__file__).resolve().parent
f=next(x for x in ast.parse((p/'bounded_wrist_response_diagnostic.py').read_text()).body if isinstance(x,ast.FunctionDef) and x.name=='extended_hold_evidence')
exec(compile(ast.Module(body=[f],type_ignores=[]),'extended_hold','exec'),ns)
class Stamp:
    def __init__(self,n):self.n=n
    def to_nsec(self):return self.n
names=list(ns['ARM_NAMES'])+['right_finger']
def messages():
    return [N(header=N(stamp=Stamp(2_000_000_000+i*100_000_000),frame_id='sdk_measured'),name=names,position=[0.]*6+[.05]) for i in range(201)]
results=[]
for kind in ['stable','late_drift','gap','stale','duplicate','wrong_frame','incomplete_duration','guard_failure']:
    rows=messages();now=22.05;after=2_000_000_000;events=[];holds=[]
    if kind=='late_drift':
        for i,r in enumerate(rows):r.position[3]=math.radians(.18*max(0,i-100)/100)
    if kind=='gap':rows=[r for i,r in enumerate(rows) if i not in (151,152,153)]
    if kind=='stale':now=22.5
    if kind=='duplicate':rows[-1].header.stamp=rows[-2].header.stamp
    if kind=='wrong_frame':rows[-1].header.frame_id='sdk_transmitted'
    if kind=='incomplete_duration':after=15_000_000_000
    def guard():
        if kind=='guard_failure':raise RuntimeError('original guard rejected')
    probe=N(accepted=rows,lock=threading.RLock(),frozen_epoch=1_000_000_000,guard=guard,
        stable_hold_recording=lambda seconds:holds.append(seconds),event=lambda *a,**k:events.append((a,k)))
    base=N(accepted_stationary_window=ns['accepted_stationary_window'],rospy=N(Time=N(now=lambda:N(to_sec=lambda:now))))
    try:
        result=ns['extended_hold_evidence'](probe,base,kind,after);ok=True;reason=None
    except (RuntimeError,ValueError) as e:ok=False;reason=str(e)
    assert holds==[20.]
    assert ok==(kind=='stable'),(kind,ok,reason)
    assert bool(events)==ok
    results.append({'case':kind,'expected_accept':kind=='stable','accepted':ok,'reason':reason,'pass':True})
# Existing consecutive-step identity and .15-degree comparison are byte-identical.
old=Path('/tmp/gen5_board_plane20.vUVZWtxw/wider_board_step.py').read_text()
new=(p/'wider_board_step.py').read_text()
a='            if args.previous is not None:';z='            increments=np.zeros'
assert old[old.index(a):old.index(z)]==new[new.index(a):new.index(z)]
print(json.dumps({'cases':results,'passed':len(results),'unchanged_previous_step_checks':True,'physical_commands':0},indent=2))
