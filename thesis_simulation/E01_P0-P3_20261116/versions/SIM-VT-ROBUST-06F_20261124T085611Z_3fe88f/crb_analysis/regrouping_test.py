"""Native fixed-ABI pure arithmetic regressions with exact rational independent oracles."""
from pathlib import Path
from fractions import Fraction as F
import sys,subprocess,json,random,ctypes,math,hashlib
R=Path(__file__).resolve().parents[1];C=R/'crb_analysis';V=R.parent;O=next(V.glob('SIM-VT-ROBUST-06C_*'))
if len(sys.argv)==1:
 L=next(V.glob('SIM-VT-ROBUST-03A_*'))/'restore_design/locked_inputs.json';p=Path(json.loads(L.read_text())['inputs']['runtime___init__.py']['path']).parent/'plugin';e=O/'interval_transition/empty'
 cmd=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(e),'/sys','--ro-bind',str(e),'/run','--ro-bind',str(e),str(p),'--bind',str(C),str(C),'--chdir',str(C),'/usr/bin/python3','-ISB',str(Path(__file__).resolve()),'--inner']
 sys.exit(subprocess.run(cmd,env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',MUJOCO_GL='disable',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdin=subprocess.DEVNULL).returncode)
sys.path.insert(0,str(O/'interval_transition'));import static_map as sm
sys.path.insert(0,str(C));import round_model as rm
np=sm.np;c=ctypes
def f(a):return [F(float(t)) for t in a]
def xx(a):return [rm.X(t) for t in a]
def a(v,w):return [t+u for t,u in zip(v,w)]
def s(v,c):return [c*h for h in v]
def d(v,w):return sum(x*y for x,y in zip(v,w))
def cross(v,w):return [v[i]*w[j]-v[j]*w[i] for i,j in [(1,2),(2,0),(0,1)]]
def rotate(q,v):return a(v,s(cross(q[1:],a(s(v,q[0]),cross(q[1:],v))),2))
def qr(q):
 a,b,c,d=q
 return [[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c)],[2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b)],[2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d]]
def matvec(mat,v):return [d(z,v) for z in mat]
def spatial(i,v):
 a,b,c,d,e,f,g,h,j,k=i
 M=[[a,d,e,0,-j,h],[d,b,f,j,0,-g],[e,f,c,-h,g,0],[0,j,-h,k,0,0],[-j,0,g,0,k,0],[h,-g,0,0,0,k]]
 return matvec(M,v)
def worldI(mat,ipos,I,m):
 g=[[(sum(mat[i][k]*I[k]*mat[j][k] for k in range(3)) + m*((d(ipos,ipos) if i==j else 0)-ipos[i]*ipos[j])) for j in range(3)] for i in range(3)]
 return [g[i][j] for i,j in [(0,0),(1,1),(2,2),(0,1),(0,2),(1,2)]]+s(ipos,m)+[m]
npz=np.load(C/'same_state_witnesses.npz');rng=np.random.default_rng(240611);path=Path(sm.inputs['runtime_libmujoco.so.3.2.3']['path'])
nm=subprocess.check_output(['nm','--defined-only',str(path)],text=True).splitlines()
sym={w[-1]:int(w[0],16) for l in nm if len(w:=l.split())==3 and w[1] in ('T','t')}
base=c.cast(sm.so.mju_dot,c.c_void_p).value-sym['mju_dot'];P=c.c_void_p
def fn(n,res,args):return c.CFUNCTYPE(res,*args)(base+sym[n])
nrot=fn('mju_rotVecQuat',None,[P,P,P]);nmat=fn('mju_quat2Mat',None,[P,P]);ndot=fn('mju_dot',c.c_double,[P,P,c.c_int]);nI=fn('mju_inertCom',None,[P,P,P,P,c.c_double]);nIV=fn('mju_mulInertVec',None,[P,P,P])
results={};examples=[]
def check(name,oracle,native,bound):
 rec=results.setdefault(name,{'checked':0,'max_relative_budget_use':0.,'max_abs_error':0.,'fails':0})
 for e,n,z in zip(oracle,native,bound):
  err=abs(F(float(n))-e);lim=F(z.e);rec['checked']+=1;rec['max_abs_error']=max(rec['max_abs_error'],float(err))
  if lim:rec['max_relative_budget_use']=max(rec['max_relative_budget_use'],float(err/lim))
  if err>lim:rec['fails']+=1;examples.append((name,float(err),float(lim)))
for k in range(128):
 q=rng.normal(size=4);q=q/np.linalg.norm(q);y=rng.uniform(-.3,.3,3);mat=np.empty(9);nmat(sm.ptr(mat),sm.ptr(q))
 flt=mat.reshape(3,3);check('quat2Mat',sum(qr(f(q)),[]),mat,sum(rm.mat(xx(q)),[]))
 z=np.empty(3);nrot(sm.ptr(z),sm.ptr(y),sm.ptr(q));check('rotVecQuat',rotate(f(q),f(y)),z,rm.rot(xx(q),xx(y)))
 I=rng.uniform(1e-6,1e-3,3);mass=float(rng.uniform(.01,.3));iw=np.empty(10)
 nI(sm.ptr(iw),sm.ptr(I),sm.ptr(mat),sm.ptr(y),mass)
 check('inertCom',worldI([f(r) for r in flt],f(y),f(I),F(mass)),iw,rm.inert([xx(r) for r in flt],xx(y),xx(I),rm.X(mass)))
 vel=rng.uniform(-1,1,6);out=np.empty(6);nIV(sm.ptr(out),sm.ptr(iw),sm.ptr(vel));check('mulInertVec',spatial(f(iw),f(vel)),out,rm.inertvec(xx(iw),xx(vel)))
 u=rng.uniform(-1,1,6)
 if k==0:u=np.array([1.,2**-53,-1.,0.,0.,0.]);vel=np.ones(6)
 val=ndot(sm.ptr(u),sm.ptr(vel),6);check('six_term_SIMD_dot',[d(f(u),f(vel))],[val],[rm.dot(xx(u),xx(vel))])
 if k==0:
  left=0.
  for i,j in zip(u,vel):left+=i*j
  stress=dict(native=val,scalar_left_associated=left,exact=str(d(f(u),f(vel))),native_grouping_differs=bool(val!=left))
assert not examples and stress['native_grouping_differs']
res=dict(status='PASS',arithmetic_abi=sm.sha(path),component_tests=sum(v['checked'] for v in results.values()),helper_families=results,hand_constructed_cancellation=stress,
 private_arithmetic_symbol_source='ELF local text symbol address from the hash-verified object; 2 numerical helper functions have hidden linkage; all calls only use detached arrays',source=sm.sha(Path(__file__)),original_guard_state='unchanged',native_forwards=0,steps=0)
(C/'regrouping_tests.json').write_text(json.dumps(res,indent=2));print(res['component_tests'],stress)
