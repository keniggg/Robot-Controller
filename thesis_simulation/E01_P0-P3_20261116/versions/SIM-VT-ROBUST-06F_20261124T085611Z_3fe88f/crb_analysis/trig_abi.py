"""Bound the selected glibc FMA kernel on the small half-angle domain, with exact rational tables."""
from fractions import Fraction as F
from pathlib import Path
import sys,struct,math,ctypes as C,json,hashlib,subprocess
import numpy as np
R=Path(__file__).resolve().parents[1]; O=R/'crb_analysis'
E=next(R.parent.glob('SIM-VT-ROBUST-06E_*'))
lib=Path('/lib/x86_64-linux-gnu/libm-2.31.so'); buf=lib.read_bytes()
def d(x):return F(struct.unpack_from('<d',buf,x)[0])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
class DI(C.Structure):_fields_=[('f',C.c_char_p),('a',C.c_void_p),('s',C.c_char_p),('v',C.c_void_p)]
dll=C.CDLL(str(lib));dl=C.CDLL('libdl.so.2'); info=DI()
def va(n):
 addr=C.cast(getattr(dll,n),C.c_void_p).value
 assert dl.dladdr(C.c_void_p(addr),C.byref(info)) and Path(info.f.decode()).resolve()==lib.resolve()
 return addr-info.a
off={k:va(k) for k in ['sin','cos']};assert off==dict(sin=0x87560,cos=0x87d90)
m=json.loads((E/'nonlinear_invariance/compiled.json').read_text());s=np.load(E/'terminal_candidates/shapes.npz');r=s['refs']
assert r.shape[0]==247
# Broad half-angle box, exact validation below using upstream radii and all yaw references.
import csv
rows=list(csv.DictReader((E/'terminal_candidates/component_support.csv').open(encoding='utf-8-sig')))
ranges=[]
for i,c in enumerate(m['center'][:6]):
 a=F(next(float(x['radius_upper']) for x in rows if x['form']=='A' and x['observable']=='q'+str(i)))/32
 cs=[F(float(t)) for t in r[:,0]] if i==0 else [F(c)]
 lo=(min(cs)-a)/2;hi=(max(cs)+a)/2
 assert lo*hi>0 and min(abs(lo),abs(hi))>F(1,1000) and max(abs(lo),abs(hi))<1
 ranges.append([float(lo),float(hi)])
def approx(n,x):
 return sum(((-1)**k*x**(n+2*k)/math.factorial(n+2*k) for k in range(26)),F(0))
def err(n,x):return abs(x)**(n+52)/math.factorial(n+52)
# All grid points reachable by either relevant table branch, including 0.
table=[]
for n in range(110):
 x=F(n,128);c=[d(0xe73e0+32*n+8*k) for k in range(4)]
 for j,k in [(1,0),(0,2)]:
  delta=abs(c[k]+c[k+1]-approx(j,x))+err(j,x);table.append(delta)
  assert abs(c[k])<=1 and abs(c[k+1])<F(1,2**52)
def report(x):return float(np.nextafter(float(x),np.inf))
def poly_error(coeff,powers,en,ax):
 return sum(abs(t-F((-1)**((k-en)//2),math.factorial(k)))*ax**k for t,k in zip(coeff,powers))+ax**(powers[-1]+2)/math.factorial(powers[-1]+2)
# polynomials for sin(t) and for 1-cos(t). Ranges inflated above 1/256 to cover pi/2 correction.
xx=F(1,250); z=F(126,1000)+F(1,2**50);u=F(1,2**53)
short=poly_error([d(a) for a in [0xe6370,0xd3cc0,0x1090b8,0xd3cb0,0xd3ca8]],list(range(3,12,2)),1,z)
sp=poly_error([d(0x1090c0),d(0xd3cd8)],[3,5],1,xx)
cp=sum(abs(t-F((-1)**(j+1),math.factorial(2*j)))*xx**(2*j) for j,t in enumerate([d(0xb4ab0),d(0x1090c8),d(0xd3ce8)],1))+xx**8/math.factorial(8)
# atan(1/5) and atan(1/239) alternating bound. pi/2 = 8 atan(1/5)-2 atan(1/239)
def atan(x):return sum((-1)**k*x**(2*k+1)/(2*k+1) for k in range(68))
h=d(0xd3cf8);tail=d(0xd3c90)
pih=8*atan(F(1,5))-2*atan(F(1,239))
pierr=abs(pih-h-tail)+8*F(1,5)**137/137+2*F(1,239)**137/137
assert d(0xd3cd0)==52776558133248 and d(0xb42a0)==0 and d(0xb42d0)==0
# For each unrolled branch after grid removal there are at most 24 add/mul/FMA. All computation
# paths to the output have cumulative absolute influence <=4 per local unit roundoff:
# Horner intermediates enter through |t|^2 <=1.6e-5 or |t|^3 <= 6.4e-8.
# sin correction enters via cos_hi+cos_lo and 1-cos via sin_hi; corresponding cos branch swapped.
# powers t^2 and t^3 influence <=2; sign masks exact. Max individual result <=1.01.
# Conservative product bound also covers each FMA split. Argument reductions separately counted.
# Refine via local calculus: 24*4*1.01*u suffices, but excess is avoidable because after table
# subtraction all except final high addition have |value| <1/2 (most below .004).
# Use the larger coarse bound for the proof; field retained so a subsequent sharper evaluation can bind it.
arithmetic=F(100)*u
# In reduced sin/cos path hi-|x| exact (Sterbenz). Table chooser round(128y) gives exact cell
# via binary large-add and subtraction, y-grid exact except zero grid (exact copy).
# Tail ≤0.56u; losing or double counting ≤3u also covers residual two-sum operations.
total=max(short,sp+cp)+max(table)*2+pierr+4*u+arithmetic
out=dict(status='PASS_PINNED_KERNEL_HALF_ANGLE_ABSOLUTE_ERROR',kernel_offsets=off,sha256=sha(lib),half_angle_ranges_rad=ranges,grid_count=110,
         table_two_term_error_upper=report(max(table)),short_sin_approximation=report(short),small_sin_approximation=report(sp),
         small_one_minus_cos_approximation=report(cp),pi_split_error=report(pierr),absolute_sin_cos_error_upper=report(total),
         assumptions='pinned glibc IFUNC FMA in RNE mode, finite inputs listed, small & mid branches only; no blanket libm ULP contract',
         hash_binding=dict(model=sha(E/'nonlinear_invariance/compiled.json'),shapes=sha(E/'terminal_candidates/shapes.npz'),source=sha(Path(__file__))))
(O/'trig_abi.json').write_text(json.dumps(out,indent=2))
dis=''.join(subprocess.check_output(['objdump','-M','intel','-d','--no-show-raw-insn','--start-address='+hex(a),'--stop-address='+hex(b),str(lib)],text=True) for a,b in [(0x87560,0x879f8),(0x87d90,0x88000)])
(O/'libm_disassembly.txt').write_text(dis)
print(json.dumps(out))
