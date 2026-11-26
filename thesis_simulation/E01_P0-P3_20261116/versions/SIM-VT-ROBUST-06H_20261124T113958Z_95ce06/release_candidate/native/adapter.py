"""06H private native adapter. Merely importing this file does not load MuJoCo, create state or step."""
import csv
import ctypes as c
import hashlib
import json
import os
from pathlib import Path
import platform
import struct
import sys

class Blocked(RuntimeError):
    pass
def require(ok, reason):
    if not ok:raise Blocked(reason)
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
F=ROOT.parent/'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
C=ROOT.parent/'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'
E=ROOT.parent/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678'
PREP=ROOT.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
FREEZE_DIGEST='5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833'
def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def hashed_json(obj):
    return hashlib.sha256(json.dumps(obj,sort_keys=True,separators=(',',':')).encode()).hexdigest()
class Pair(c.Structure):
    _fields_=[('i',c.c_int),('j',c.c_int),('collision',c.c_int),('distance',c.c_double)]
class NativeBackend:
    """Each process has one thread-owned native Master. No queue submission or ctrl setter exists."""
    def __init__(self,budget=0):
        require(type(budget) is int and budget in (0,1),"COMPILED_BUDGET")
        self.budget=budget
        self.out=ROOT/("one_shot_build" if budget else "zero_budget_build")
        self.elf=self.out/("native_one.so" if budget else "native_zero.so")
        require(sha(ROOT/'inputs/freeze.json')==FREEZE_DIGEST,'FROZEN_METADATA_HASH')
        self.freeze=json.loads((ROOT/'inputs/freeze.json').read_text())
        self.build=json.loads((self.out/'build_receipt.json').read_text())
        self.lib=None
        self.restored=False
        self.closed=False
    def identity(self):
        # 06F source identities remain source pins, and the new executor is separately bound in the signed bundle.
        b=F/'native_launcher_06f'
        id_receipt=b/'identity_receipt.json'
        require(sha(id_receipt)==self.freeze['provenance']['native_launcher_06f/identity_receipt.json'],'FROZEN_06F_IDS')
        original=json.loads(id_receipt.read_text())['identities']
        expected=dict(model_hash=sha(PREP/'models/stop_bench/model.xml'),scene_hash=sha(PREP/'models/stop_bench/scene_contract.json'),
            initial_state_hash=sha(ROOT/'inputs/initial.bin'),equilibrium_hash=sha(C/'equilibrium/bound_candidate.json'),
            local_domain_hash=sha(C/'geometry_binding/local_safe_domain.json'),terminal_set_hash=sha(E/'terminal_candidates/selected_shape_definition.json'),
            bench_path_hash=sha(E/'bench_single_axis/bench_path.npz'),stop_owner_hash=sha(PREP/'source/stop_owner.py'))
        ctrl={key:sha(PREP/'source'/key) for key in ('stop_owner.py','stop_owner_adapter.py')}
        ctrl.update(native_backend=sha(b/'readonly.so'),launcher=sha(b/'launcher.py'),state_reader=sha(b/'backend.py'),ownership=sha(b/'ownership.py'))
        expected['controller_hash']=hashed_json(ctrl)
        expected['watchdog_hash']=hashed_json(dict(monitor=sha(F/'watchdog/monitor.py'),freshness=sha(F/'watchdog/bench_clock.py'),
            parent_watchdog=sha(E/'wallclock_watchdog/fail_closed.py'),policy=sha(E/'wallclock_watchdog/policy.json')))
        require(expected==original==self.freeze['identities'],'PARENT_IDENTITIES')
        for path,expected_hash in self.build['runtime_dependencies'].items():
            require(sha(path)==expected_hash,'LIBRARY_HASH:'+path)
        require(sha(self.elf)==self.build['elf_sha256'] and self.build['compiler_budget']==self.budget,'NATIVE_ELF_ID')
        for path,expected_hash in self.build['source_files'].items():
            require(sha(HERE/path)==expected_hash,'NATIVE_BUILD_HASH:'+path)
        return expected
    def restore(self,source):
        require(not self.restored and not self.closed and self.lib is None,'NO_RESTORE_REENTRY')
        require(type(source) is bytes and len(source)==864 and hashlib.sha256(source).hexdigest()==self.freeze['source_id'],'SOURCE_BYTES')
        require(not os.environ.get('LD_PRELOAD') and not os.environ.get('LD_AUDIT'),'DYNAMIC_INTERPOSITION')
        self.identity()
        lib=c.CDLL(str(self.elf),mode=os.RTLD_NOW|os.RTLD_LOCAL)
        ints=c.POINTER(c.c_int)
        doubles=c.POINTER(c.c_double)
        for name,args,rv in [('ng_restore',[doubles],c.c_int),('ng_read',[doubles],c.c_int),
                ('ng_distances',[c.POINTER(Pair)],c.c_int),('ng_environment',[ints],c.c_int),
                ('ng_diagnostics',[doubles,ints,ints],c.c_int),('ng_status',[ints],c.c_int),('ng_error',[],c.c_char_p),('ng_stop',[],c.c_int),
                ('ng_budget',[],c.c_uint),('ng_bind_prepared',[c.c_char_p,c.c_size_t],c.c_int),('ng_times',[c.POINTER(c.c_int64)],c.c_int),('ng_commit',[c.c_char_p,c.c_size_t,c.c_char_p,c.c_char_p,c.c_char_p,c.c_int,c.c_char_p,c.c_char_p],c.c_int),('ng_close',[],None)]:
            fn=getattr(lib,name);fn.argtypes=args;fn.restype=rv
        self.lib=lib
        require(lib.ng_budget()==self.budget,"WRONG_COMPILED_BUDGET")
        mapped={Path(line.split(maxsplit=5)[5].strip()).resolve() for line in Path('/proc/self/maps').read_text().splitlines()
                if len(line.split(maxsplit=5))==6 and line.split(maxsplit=5)[5].startswith('/')}
        for path in self.build['runtime_dependencies']:
            require(Path(path) in mapped,'NATIVE_LIBRARY_NOT_LOADED:'+path)
        require(self.elf in mapped,'NATIVE_MODULE_MAP')
        self._ok(lib.ng_restore((c.c_double*108).from_buffer_copy(source)))
        self.restored=True
    def _ok(self,accepted):
        if accepted!=1:
            message=(self.lib.ng_error() or b'NATIVE_FAILURE').decode('ascii','replace')
            raise Blocked(message)
    def snapshot(self):
        v=(c.c_double*108)();self._ok(self.lib.ng_read(v));return bytes(v)
    def ctrl(self):
        return struct.unpack_from('<8d',self.snapshot(),25*8)
    def environment(self):
        words=(c.c_int*7)();self._ok(self.lib.ng_environment(words))
        lines=Path('/proc/cpuinfo').read_text().split('\n\n')
        cpus=[dict((a.strip(),v.strip()) for a,v in (x.split(':',1) for x in block.splitlines() if ':' in x)) for block in lines if block.strip()]
        state=None
        allowed=os.sched_getaffinity(0)
        for cpu in cpus:
            if int(cpu['processor']) not in allowed:
                continue
            observed=dict(machine=platform.machine(),cpu_vendor=cpu['vendor_id'],cpu_family=cpu['cpu family'],
                cpu_model=cpu['model'],cpu_stepping=cpu['stepping'],cpu_name=cpu['model name'],
                flags_sha256=hashlib.sha256(' '.join(sorted(cpu['flags'].split())).encode()).hexdigest(),
                binary64_bytes=words[1],mantissa_bits=words[2],mujoco_version=words[0],mujoco_hash=self.freeze['float_env']['mujoco_hash'],
                libm_hash=self.freeze['float_env']['libm_hash'],sin_offset=words[5],cos_offset=words[6],
                rounding='nearest_even' if words[3]==0 and not (words[4]&0x6000) else 'unknown',
                ftz=bool(words[4]&0x8000),daz=bool(words[4]&0x40))
            require(observed==self.freeze['float_env'],'NATIVE_FLOAT_OR_CPU_MISMATCH');state=observed
        require(state is not None,'CPU_AFFINITY_UNKNOWN')
        return state
    def fcl(self):
        before=self.snapshot();output=(Pair*85)();self._ok(self.lib.ng_distances(output))
        require(self.snapshot()==before,'FCL_PRIMARY_MUTATION')
        pairs=[]
        for observed,frozen in zip(output,self.freeze['pairs']):
            require((observed.i,observed.j)==(frozen['i'],frozen['j']),'PAIR_ORDER')
            pairs.append(dict(i=observed.i,j=observed.j,a=frozen['a'],b=frozen['b'],
                              distance_m=observed.distance,collision=bool(observed.collision)))
        return dict(state_sha256=hashlib.sha256(before).hexdigest(),pairs=pairs,
                    transform_source='same private MjData, mj_kinematics',pair_count=len(pairs))
    def bind_prepared(self,raw):
        require(type(raw) is bytes,"PREPARED_BYTES")
        self._ok(self.lib.ng_bind_prepared(raw,len(raw)))
    def commit(self,claims_bytes,sig_hex_str,ticket_sha,state_sha,fd,prepared_sha,fcl_sha):
        require(type(claims_bytes) is bytes,"CLAIM_BYTES")
        self._ok(self.lib.ng_commit(claims_bytes,len(claims_bytes),sig_hex_str.encode('ascii'),ticket_sha.encode('ascii'),
                    state_sha.encode('ascii'),fd,prepared_sha.encode('ascii'),fcl_sha.encode('ascii')))
    def times(self):
        keys=('prepared_ns','parent_ack_ns','ticket_verified_ns','budget_reserved_ns','final_gate_ns','step_enter_ns',
              'step_return_ns','stop_latched_ns','final_utc_ns')
        v=(c.c_int64*len(keys))()
        require(self.lib.ng_times(v)==1,'NATIVE_CLOCK_DIAGNOSTICS')
        return dict(zip(keys,v))
    def _status(self):
        words=(c.c_int*4)();self._ok(self.lib.ng_status(words));return tuple(words)
    def stop(self):
        self._ok(self.lib.ng_stop())
    def stop_latched(self):
        return bool(self._status()[2])
    def call_counts(self):
        return self._status()[:2]
    def owner_ok(self):
        self._status();return True
    def queue_depth(self):
        return self._status()[3]
    def diagnostics(self):
        require(self.lib is not None,'NO_NATIVE_STATE')
        information=(c.c_int*10)();warnings=(c.c_int*32)();v=(c.c_double*108)()
        require(self.lib.ng_diagnostics(v,information,warnings)==1,'DIAGNOSTICS_UNAVAILABLE')
        body,ncon,nefc,neq,active,entered,returned,latched,fault,nwarnings=information
        require(body==11 and neq==1 and 0<=nwarnings<=16,'DIAGNOSTIC_LAYOUT')
        raw=bytes(v)
        return dict(state_hex=raw.hex(),state_sha256=hashlib.sha256(raw).hexdigest(),sim_time=v[0],
            qpos=list(v[1:9]),qvel=list(v[9:17]),warmstart=list(v[17:25]),ctrl=list(v[25:33]),
            equality_id=0,equality_name='A_urdf_finger_mimic',equality_active=bool(active),
            generalized_applied_force=list(v[33:41]),cartesian_applied_wrench=[list(v[j:j+6]) for j in range(41,107,6)],
            solver_outputs_phase=('last_mj_step_solver_evaluation_at_source_step_0' if returned==1
                                  else 'not_evaluated' if entered==0 else 'unconfirmed_after_entry'),
            solver_evaluated_at_s=0.0 if returned==1 else None,
            ncon=ncon if returned==1 else None,nefc=nefc if returned==1 else None,
            warning_counts_and_lastinfo=[list(warnings[2*i:2*i+2]) for i in range(nwarnings)],
            native_entry_count=entered,native_return_count=returned,stop_latched=bool(latched),faulted=bool(fault))
    def close(self):
        if self.lib is not None:
            self.lib.ng_close()
        self.closed=True
