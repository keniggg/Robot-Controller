"""Narrow native ABI. Only input is the bound complete archived state. No control or integration entry."""
from common import *
import ctypes as ct
import numpy as np
from contextlib import contextmanager
import io,subprocess,tempfile
PTR=ct.c_void_p; DP=ct.POINTER(ct.c_double);IP=ct.POINTER(ct.c_int)
def pointer(a):return a.ctypes.data_as(DP)
def api():
    lib=ct.CDLL(str(N/'readonly.so'),mode=os.RTLD_LOCAL|os.RTLD_NOW)
    api_types={'r06f_abi':(ct.c_int,[IP]),'r06f_open':(PTR,[ct.c_char_p,DP,ct.c_uint,DP,DP,DP,DP,IP]),
      'r06f_tf':(ct.c_int,[PTR,ct.c_int,DP]),'r06f_feedback':(ct.c_int,[PTR,DP]),'r06f_close':(None,[PTR])}
    for name,(ret,args) in api_types.items():
        f=getattr(lib,name);f.restype=ret;f.argtypes=args
    return lib
class ReadOnlyState:
    def __init__(self):
        self.lib=api();ab=(ct.c_int*7)()
        if self.lib.r06f_abi(ab)!=1:raise RuntimeError('incorrect_native_abi')
        self.abi=list(ab);self.lib_maps=None
        with Path('/proc/self/maps').open() as fp:self.lib_maps={line.split(maxsplit=5)[-1].strip() for line in fp if 'libmujoco.so' in line}
        if self.lib_maps!={str(LIB.resolve())}:raise RuntimeError('loaded_mujoco_library_mismatch')
        x=np.fromfile(N/'initial.bin',dtype='<f8');self.before=np.empty_like(x);self.after=np.empty_like(x);self.shadow=np.empty_like(x)
        self.channels=np.empty(32,dtype='<f8');stats=(ct.c_int*4)()
        xml=src(P,'models/stop_bench/model.xml')
        self.h=self.lib.r06f_open(os.fsencode(xml),pointer(x),len(x),pointer(self.before),pointer(self.after),pointer(self.shadow),pointer(self.channels),stats)
        if not self.h:raise RuntimeError('private_state_or_callback_guard')
        self.ngeom,self.ncon,self.nefc,self.spec=stats;self.source=x
    def feedback(self):
        ret=np.empty(25)
        if not self.h or self.lib.r06f_feedback(self.h,pointer(ret))!=1:raise RuntimeError('missing_private_state')
        return ret
    def snapshot(self):
        f=self.feedback();c=self.channels
        if not(self.before.tobytes()==self.after.tobytes()==self.source.tobytes() and f[1:9].tobytes()==c[:8].tobytes() and f[9:17].tobytes()==c[8:16].tobytes() and f[17:].tobytes()==c[16:24].tobytes()):raise RuntimeError('inconsistent_state_readback')
        return dict(state_spec=self.spec,full_source_slots=len(self.source),state_sha256=hashlib.sha256(self.after.tobytes()).hexdigest(),
          equal_108_before_after_forward=True,qpos=c[:8].tolist(),qvel=c[8:16].tolist(),ctrl=c[16:24].tolist(),warmstart=c[24:].tolist(),simulation_time=float(f[0]),
          full_source_f64_hex=self.source.tobytes().hex(),full_restored_f64_hex=self.before.tobytes().hex(),full_post_forward_f64_hex=self.after.tobytes().hex(),
          abi=self.abi,actual_loaded_mujoco=sorted(self.lib_maps),forward_calls=1,state_restore_calls=1,ctrl_restores=8,
          evaluation_copy_state_f64_hex=self.shadow.tobytes().hex(),evaluation_changed_slots=np.flatnonzero(self.source.view('uint64')!=self.shadow.view('uint64')).tolist(),evaluation_qacc_warmstart=self.shadow[17:25].tolist(),geometry_source='mj_forward on private evaluation clone; full primary data isolated',ncon=self.ncon,nefc=self.nefc,native_steps=0,actuator_dispatches=0)
    def transforms(self):
        ans=[]
        for g in range(self.ngeom):
            tf=np.empty(12)
            valid=self.lib.r06f_tf(self.h,g,pointer(tf))
            if valid==1:ans.append(tf)
            elif valid!=0:raise RuntimeError('geometry_transform_failed')
        if len(ans)!=17:raise RuntimeError('geometry_roster_wrong')
        return np.asarray(ans)
    def close(self):
        if self.h:self.lib.r06f_close(self.h);self.h=None
@contextmanager
def private_state():
    s=ReadOnlyState()
    try:yield s
    finally:s.close()
def static_fcl(s):
    roster=read_csv(src(P,'geometry/pair_roster.csv'))
    pairs=[(int(r['i']),int(r['j'])) for r in roster if r['relation']=='must_check']
    if len(set(pairs))!=len(pairs) or len(pairs)!=85:raise RuntimeError('FCL_INCOMPLETE')
    with tempfile.TemporaryDirectory(dir=S) as tmp:
        query=Path(tmp)/'query'
        with query.open('x') as fp:
            fp.write('source06f\n');np.savetxt(fp,s.transforms(),fmt='%.17g')
            fp.write(str(len(pairs))+'\n');np.savetxt(fp,np.array(pairs),fmt='%d')
        query_sha=sha(query)
        pc=subprocess.run([str(src(P,'geometry/fcl_bench_static')),str(N/'shapes.bin'),str(query)],
          check=True,timeout=8,capture_output=True,text=True,env=env())
    records=list(csv.DictReader(io.StringIO(pc.stdout)))
    names={(int(r['i']),int(r['j'])):(r['a'],r['b']) for r in roster}
    for r in records:
        i,j=int(r['i']),int(r['j']);r['geometry1'],r['geometry2']=names[i,j]
    validate_fcl(records,pairs)
    return records,query_sha
def validate_fcl(records,pairs):
    if len(records)!=85 or {(int(r['i']),int(r['j'])) for r in records}!=set(pairs):
        raise ValueError('FCL_INCOMPLETE')
    if not all(r['pose']=='source06f' and r['collision']=='0' and np.isfinite(float(r['distance_m'])) and float(r['distance_m'])>0 for r in records):
        raise ValueError('FCL_COLLISION_OR_INVALID')
def check_intent(intent):
    if intent!='ZERO_MOTION_PREFLIGHT':raise ValueError('OPERATION_DISABLED_ZERO_BUDGET')
