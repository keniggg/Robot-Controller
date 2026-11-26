"""Bind the actual recorded eight-channel state to the frozen owner, without actuator transport or integration."""
import argparse,hashlib,json,os,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'checks/ownership'))
from stop_owner import EightAxisOwner,Clock
from stop_owner_adapter import ReferenceSchedule

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def persists(path,doc):
 with path.open('x') as f:
  f.write(json.dumps(doc,sort_keys=True)+'\n');f.flush();os.fsync(f.fileno())
 fd=os.open(path.parent,os.O_RDONLY|os.O_DIRECTORY)
 try:os.fsync(fd)
 finally:os.close(fd)
def run(folder,output):
 output.mkdir(parents=True,exist_ok=False)
 bench=ROOT/'checks/ownership/bench_path.npz'
 a=ReferenceSchedule.from_frozen_path(bench,sha(bench))
 state=folder/'state_before.bin'
 x=np.fromfile(state,dtype='<f8');assert x.shape==(108,) and x[0]==0 and sha(state)==sha(ROOT/'checks/ownership/historical_108.bin')
 ident=dict(model_hash=sha(ROOT/'model/new_stop_bench.mjb'),scene_hash=json.loads((ROOT/'sources/IDENTITY.json').read_bytes())['scene_contract'],
    path_hash=a.path_hash,source_state_hash=sha(state),trial_id='READ_ONLY_OWNERSHIP_'+os.urandom(8).hex())
 schedule=np.asarray([a.at(i) for i in range(len(a))]);assert schedule.shape==(247,8) and (schedule[0].view('u8')==x[25:33].view('u8')).all()
 assert np.all(schedule[:,1:]==schedule[0,1:])
 c=lambda:Clock(0,0,time.monotonic_ns())
 kw=dict(policy=None,authorization={'scope':'software_dry_run','trial_id':ident['trial_id'],'path_hash':a.path_hash})
 owner=EightAxisOwner(ident,a,c(),**kw)
 try:EightAxisOwner(ident,a,c(),**kw)
 except ValueError as e:duplicate=str(e)
 else:raise ValueError('duplicate owner admitted')
 observed=owner.observe(c(),ident,q=x[1:9],dq=x[9:17],reference_echo=x[25:33])
 assert not observed.get('reason'),observed
 stale=owner.lease();request=owner.request_stop('ZERO_STOP','all',c(),ident);freeze=owner.accept_stop('ZERO_STOP',c(),ident)
 denial=[owner.advance(stale,c(),ident,producer=which) for which in ('arm','fingers')]
 assert freeze['stop_latched'] and tuple(freeze['q_reference8'])==a.at(0)
 assert all(d['event']=='stale_reference' for d in denial) and owner.lease() is None
 # A software transaction that exits immediately after durable claiming. No model imported by the child.
 lease=output/'software_attempt.json';payload={'binding':ident,'scope':'read_only_replay','no_automatic_retry':True}
 proc=subprocess.run([sys.executable,'-B','-c','import os,sys;from pathlib import Path;p=Path(sys.argv[1]);f=p.open("x");f.write(sys.argv[2]);f.flush();os.fsync(f.fileno());f.close();d=os.open(p.parent,os.O_RDONLY);os.fsync(d);os.close(d);os._exit(86)',str(lease),json.dumps(payload)])
 assert proc.returncode==86 and json.loads(lease.read_bytes())==payload
 try:persists(lease,payload)
 except FileExistsError:closed=True
 else:raise RuntimeError('unexpected second claim')
 persists(output/'receipt.json',dict(scope='zero-motion dry interface receiving freshly captured static feedback bytes; abnormal exit is a software-only transaction',identity=ident,source_before_sha256=sha(state),source_after_sha256=sha(folder/'state_after.bin'),software_fixtures=1,schedule_rows=len(a),eight_row_zero=a.at(0),duplicate_owner=duplicate,observed=observed,stop_request=request,freeze=freeze,
     obsolete_producers=denial,software_crash_exit=proc.returncode,second_claim_refused=closed,physical_writers=0,physical_steps=0,dispatch=0,policy='no measured dwell at t=0'))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('qualified_state',type=Path);p.add_argument('output',type=Path);a=p.parse_args();run(a.qualified_state,a.output)
