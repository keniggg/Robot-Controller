"""Local floating error proof of each short-angle sin/cos block (exact rational positive arithmetic)."""
from pathlib import Path
from fractions import Fraction as F
import runpy,math,json,numpy as np
O=Path(__file__).resolve().parent
# Reuse independently proved ROM and rational polynomial approximations. Run base script only as a module.
# First script has no physical operations; read the source definitions without regenerating its saved output.
src=(O/'trig_abi.py').read_text();ns={'__file__':str(O/'trig_abi.py')}
exec(compile(src[:src.index('out=dict(status=')],str(O/'trig_abi.py')+'[rational ROM proof]','exec'),ns)
globals().update({k:ns[k] for k in ['d','short','sp','cp','pierr','table','ranges','sha']})
U=F(1,2**53);tiny=F(1,2**1074)
# For each binary op carry an upper bound on the magnitude of the exact output and absolute error.
# Magnitude arithmetic treats operands independently and therefore includes every rounding branch.
# FMA is bounded as two independently rounded operations, using separate product rounding then addition
# also covers native FMA directly, since latter has no product rounding.
class Z:
 def __init__(self,n=0,e=0):self.n=abs(F(n));self.e=abs(F(e))
 def __add__(self,b):
  if not isinstance(b,Z):b=Z(b)
  n=self.n+b.n;e=self.e+b.e
  return Z(n,e+U*(n+e)+tiny)
 __radd__=__add__
 def __mul__(self,b):
  if not isinstance(b,Z):b=Z(b)
  n=self.n*b.n;e=self.e*b.n+b.e*self.n+self.e*b.e
  return Z(n,e+U*(n+e)+tiny)
 __rmul__=__mul__
def upper(v):return float(np.nextafter(float(v),np.inf))
z=Z(F(126,1000)+F(1,2**50));z2=z*z
p=Z(d(0xd3ca8))
for addr in [0xd3cb0,0x1090b8,0xd3cc0,0xe6370]:p=p*z2+Z(d(addr))
short_out=z+(p*z)*z2
# For 0.855..1, pi_hi/2-|x| is exact by Sterbenz and pi split residual bounded by Machin proof.
# Complementary cosine uses compensated y_hi,dy, |dy|<=u, recovered by TwoSum; exact subtraction
# y0-y_hi by Sterbenz. Bound remaining final residual addition directly by U*3U+tiny.
# Complementary sine adds pi_tail to the exact grid residual, incurring <=U*0.004 plus tiny.
residual=F(1,250)
# All six half-angle ranges avoid grid ties for each actual branch; enumerate all possibly used indexes.
ng=set()
for l,h in ranges:
 yl=min(abs(F(l)),abs(F(h)));yu=max(abs(F(l)),abs(F(h)))
 if yl>F(855,1000):
  yl,yu=d(0xd3cf8)-yu-F(2,2**52),d(0xd3cf8)-yl+F(2,2**52)
 nmin=math.floor(128*yl+F(1,2));nmax=math.floor(128*yu+F(1,2))
 assert 0<=nmin<=nmax<110;ng.update(range(nmin,nmax+1))
worst=F(0);per=[]
for k in sorted(ng):
 sh,sl,ch,cl=[d(0xe73e0+32*k+8*i) for i in range(4)]
 for kind in ['sin_table','cos_table']:
  t=Z(residual,U*residual+pierr+4*U*U+tiny);dx=Z(U,4*U*U+tiny)
  tt=t*t;ttt=t*tt
  sin_t=t+(ttt*(Z(d(0xd3cd8))*tt+Z(d(0x1090c0)))+dx)
  cos_t=tt*((Z(d(0xd3ce8))*tt+Z(d(0x1090c8)))*tt+Z(d(0xb4ab0)))+t*dx
  # Recombination follows the frozen branch. Using absolute operands covers signs.
  if kind=='sin_table':s=Z(sh)+(((Z(cl)*sin_t+Z(sl))+Z(sh)*cos_t)+Z(ch)*sin_t);omitted=abs(sl)*cos_t.n
  else:s=Z(ch)+(((Z(sl)*sin_t+Z(cl))+Z(ch)*cos_t)+Z(sh)*sin_t);omitted=abs(cl)*cos_t.n
  # sin(t+dx)-sin(t)-dx and (1-cos(t+dx))-(1-cos(t))-t*dx by MVT.
  small_dx=(residual**2/2+residual**3/6)*U+2*U**2
  bound=s.e+2*max(table)+2*(sp+cp)+small_dx+omitted+pierr
  worst=max(worst,bound);per.append([k,kind,upper(bound)])
ans=max(short_out.e+short,worst)
read=json.loads((O/'trig_abi.json').read_text())
assert ans<F(1,2**52) and upper(ans)<read['absolute_sin_cos_error_upper']
out=dict(status='PASS_PINNED_LIBM_DIRECTED_SAME_ANGLE',absolute_sin_cos_error_upper=upper(ans),short_sin=upper(short_out.e+short),grid_points=sorted(ng),branches=per,
 table_rom_rational_proof=sha(O/'trig_abi.py'),source=sha(Path(__file__)),branch_disassembly=sha(O/'libm_disassembly.txt'),libm_sha256=read['sha256'],offsets=read['kernel_offsets'],
 argument_contract='half-angle binary64 exact scale, qpos0 zero, six audited domains; no generic claim about libm',operational_steps=0)
(O/'trig_tight.json').write_text(json.dumps(out,indent=2));print(out['absolute_sin_cos_error_upper'],out['grid_points'])
