"""Load each ELF in a separate restricted-lifetime process. Calls only restoration and read-only native APIs."""
import csv
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time
H=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(H))
from release_candidate.native.adapter import NativeBackend, require
def dump(p,data):
    p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def sha(data):
    return hashlib.sha256(data).hexdigest()
def worker(budget):
    p=H/'atomic_preflight'/('one_shot_static' if budget else 'zero_static')
    p.mkdir(exist_ok=True)
    source=(H/'inputs/initial.bin').read_bytes();f=json.loads((H/'inputs/freeze.json').read_text())
    require(sha(source)==f['source_id'],'INPUT_BINDING')
    n=NativeBackend(budget)
    record={'build':n.out.name,'elf_sha256':sha(n.elf.read_bytes()),'child_pid':os.getpid(),'parent_pid':os.getppid(),
            'driver':'native static entry points only','isolated_primary_mjdata':True,
            'requested_action':'read-only preparation','performed_apis':[]}
    stamp=time.monotonic_ns()
    try:
        n.restore(source);record['performed_apis'].append('ng_restore');before=n.snapshot()
        (p/'before.bin').write_bytes(before)
        require(before==source and n.ctrl()==tuple(f['reference']),'RESTORE_OR_ROW0')
        require(n.owner_ok() and n.call_counts()==(0,0) and not n.stop_latched() and n.queue_depth()==0,'OWNER_QUEUE')
        record['float_environment']=n.environment()
        pairs=n.fcl()
        after=n.snapshot()
        (p/'after.bin').write_bytes(after)
        record['performed_apis']+=['ng_read','ng_status','ng_environment','ng_distances','ng_read']
        require(after==before==source,'FCL_MUTATED_MASTER')
        with (p/'fcl85.csv').open('w',newline='') as fp:
            writer=csv.DictWriter(fp,fieldnames=['row','i','j','a','b','distance_m','collision','expected_m','bits_equal'])
            writer.writeheader()
            for i,(r,ref) in enumerate(zip(pairs['pairs'],f['pairs'])):
                same=struct.pack('<d',r['distance_m'])==struct.pack('<d',ref['distance_m'])
                writer.writerow(dict(r,row=i,expected_m=ref['distance_m'],bits_equal=same))
        require(len(pairs['pairs'])==85 and all(not r['collision'] and r['distance_m']>0 and
            all(r[k]==old[k] for k in ('i','j','a','b')) and
            struct.pack('<d',r['distance_m'])==struct.pack('<d',old['distance_m'])
            for r,old in zip(pairs['pairs'],f['pairs'])),'85_PAIR_MEMBERSHIP')
        facts=n.diagnostics();stamps=n.times()
        record['performed_apis']+=['ng_diagnostics','ng_times']
        require(n.call_counts()==(0,0) and all(x==0 for x in stamps.values()) and
                facts['sim_time']==0 and facts['equality_active'] and facts['ctrl']==f['reference'],'ZERO_MOTION_OR_SOLVER')
        slots=struct.iter_unpack('<d',source)
        def label(i):
            if i==0:return 'time'
            if i<9:return 'qpos'
            if i<17:return 'qvel'
            if i<25:return 'qacc_warmstart'
            if i<33:return 'ctrl'
            if i<41:return 'qfrc_applied'
            if i<107:return 'xfrc_applied'
            return 'eq_active'
        with (p/'state108.csv').open('w',newline='') as fp:
            w=csv.writer(fp);w.writerow(('slot','component','value_hex','source_bytes_hex','before_bytes_hex','after_bytes_hex'))
            for i,(v,) in enumerate(slots):
                span=slice(8*i,8*i+8);w.writerow([i,label(i),v.hex(),source[span].hex(),before[span].hex(),after[span].hex()])
        distances=b''.join(struct.pack('<d',r['distance_m']) for r in pairs['pairs'])
        (p/'distances85.bin').write_bytes(distances)
        record.update(status='PASS',match_108_before_after=True,state_sha256=sha(source),source_state_count=108,
                      queue_depth=n.queue_depth(),owner_ok=n.owner_ok(),native_entry_count=0,native_return_count=0,
                      stop_at_preflight=n.stop_latched(),fcl_pairs=85,fcl_sha256=sha(distances),
                      minimum_clearance_m=min(r['distance_m'] for r in pairs['pairs']),clocks=stamps,
                      observation=facts,physical_integrations=0,control_dispatches=0)
    except Exception as error:
        record.update(status='BLOCKED',reason=str(error))
        raise
    finally:
        n.close();record['performed_apis'].append('ng_close')
        record['elapsed_ms']=(time.monotonic_ns()-stamp)/1e6
        dump(p/'receipt.json',record)
def main():
    if len(sys.argv)>1:
        return worker(int(sys.argv[1]))
    deps=json.loads((H/'one_shot_build/build_receipt.json').read_text())['runtime_dependencies']
    mj=next(Path(k).parent for k in deps if 'libmujoco' in k)
    env={k:os.environ[k] for k in ('PATH','LANG','LC_ALL') if k in os.environ}
    env.update(LD_LIBRARY_PATH=str(mj)+':/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib',
              PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MUJOCO_GL='disable')
    for i in (0,1):
        sub=subprocess.run([sys.executable,'-B',str(Path(__file__).resolve()),str(i)],env=env,
                           capture_output=True,text=True,cwd=str(H/'atomic_preflight'),timeout=60)
        (H/'atomic_preflight'/('worker_'+str(i)+'.log')).write_text(sub.stdout+sub.stderr)
        if sub.returncode:raise RuntimeError(sub.stderr)
    receipts=[json.loads((H/'atomic_preflight'/folder/'receipt.json').read_text()) for folder in ('zero_static','one_shot_static')]
    require(all(r['status']=='PASS' for r in receipts) and len({r['fcl_sha256'] for r in receipts})==1,'CROSS_BUILD')
    dump(H/'atomic_preflight/summary.json',dict(status='PASS',separate_private_processes=2,private_mjdata_per_process=1,
        source_slots_per_process=108,bit_identical_state_and_distance_in_two_builds=True,native_fcl_pairs_per_process=85,
        simulation_time=0,mj_step_calls=0,actuator_dispatches=0,production_authorizations=0,
        state_sha256=receipts[0]['state_sha256'],fcl_sha256=receipts[0]['fcl_sha256'],
        minimum_clearance_m=receipts[0]['minimum_clearance_m'],reference=receipts[0]['observation']['ctrl']))
    print('PASS: both native preflights, no step calls')
if __name__=='__main__':main()
