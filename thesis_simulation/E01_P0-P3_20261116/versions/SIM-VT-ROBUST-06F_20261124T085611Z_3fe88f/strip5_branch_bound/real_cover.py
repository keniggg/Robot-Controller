"""Adaptive, exhaustive cover of the generated 24D ellipsoid over common/secondary latent axes."""
from pathlib import Path
import sys,json,csv,hashlib,subprocess,heapq
from fractions import Fraction as Q
import numpy as np
O=Path(__file__).resolve().parent;R=O.parent;V=R.parent;E=next(V.glob('SIM-VT-ROBUST-06E_20261124T065303Z_32d678'))
sys.path.insert(0,str(R/'implicitfast_error'))
from math_bounds import *
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def digest(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def dump(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def run():
    src=E/'interval_branch_bound/model_A.dat';kernel=O/'tail_oracle';ident=json.loads((O/'oracle_build.json').read_text())
    assert ident['binary_sha256']==sha(kernel) and sha(src)==ident['model_sha256']
    f=np.load(E/'terminal_candidates/shapes.npz'); W=f['A_W'];P=f['A_P'];scale=f['D'];g=np.loadtxt(src)[-(2*24*24+24+2+24*24):-(2*24*24+24+2)].reshape(24,24)
    proc=subprocess.Popen([str(kernel),str(src)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    cells=[];roots=[]
    def node(den,parent,depth,label,x0,x1,axis,y0,y1):
        c=dict(id=f'R{den:02d}-{len(cells):03d}',parent=parent,depth=depth,radius_den=den,common=[x0,x1],secondary_generator=axis,secondary=[y0,y1],orientation=label,leaf=True)
        c['input_hash']=digest([sha(src),ident['binary_sha256'],den,x0,x1,axis,y0,y1]);r=ceilq(Q(1,den))
        proc.stdin.write(f'{x0:.17g} {x1:.17g} {r:.17g} {axis} {y0:.17g} {y1:.17g}\n');proc.stdin.flush();ar=proc.stdout.readline().split()
        assert ar[0]=='OK' and len(ar)==42,ar
        vals=list(map(float,ar[1:]));assert all(isfinite(v) and v>=0 for v in vals)
        c.update(real_cost_W=vals[0],normalized_abs_residual=vals[1:25],constrained_acc_abs=vals[25:33],implicit_acc_abs=vals[33:41],direct_residual_P=weighted_upper(P,[1]*24,vals[1:25]))
        c['real_budget']=floorq((1-Q(float(f['A_rho']))**2)/den**2);c['real_norm_reserve']=dn(dn(sqrt(c['real_budget']))-up(sqrt(c['real_cost_W'])))
        c['output_hash']=digest([c['input_hash'],vals]);cells.append(c);return c
    for den in (32,40,48):
        root=node(den,None,0,'full normalized generator ball',-1.,1.,-1,-1.,1.);roots.append(root);queue=[]
        def pri(c):
            a,b=c['common'];l,h=c['secondary']
            diameter=max(b-a, h-l if c['secondary_generator']>=0 else b-a)
            return (-diameter*(1+0.4*c['real_cost_W']/root['real_budget']),c['id'],c)
        heapq.heappush(queue,pri(root));target=32
        while len(queue)<target:
            _,_,par=heapq.heappop(queue);par['leaf']=False; a,b=par['common'];l,h=par['secondary'];axis=par['secondary_generator']; dep=par['depth']
            # Assign one projected generator to each of the first four disjoint signed-sum subtrees.
            # k=argmax in arm pose, coupled speed, and warm sources; the restricted coordinates
            # always retain the Euclidean sphere of the other 22 components.
            if dep>=2 and axis<0:
                q=0 if b<=-.5 else 1 if b<=0 else 2 if b<=.5 else 3
                band=[(0,8),(8,16),(16,22),(22,24)][q]
                phys=[max(np.abs(g[band[0]:band[1],k]/scale[band[0]:band[1]])) for k in range(1,24)]
                axis=1+int(np.argmax(phys))
            dim=0 if axis<0 or b-a>h-l or (b-a==h-l and dep%2==1) else 1
            ab=(a,b)if dim==0 else(l,h);mid=(ab[0]+ab[1])/2;parts=[(ab[0],mid),(mid,ab[1])]
            par['cut_axis']=0 if dim==0 else axis;par['cut_at']=mid;par['children']=[]
            for u,v in parts:
                x,y=((u,v),(l,h)) if dim==0 else ((a,b),(u,v))
                ch=node(den,par['id'],dep+1,'restricted generator cofactors; all 24 state dimensions retained',*x,axis,*y)
                par['children'].append(ch['id']);heapq.heappush(queue,pri(ch))
        assert len(queue)==target
    proc.stdin.close();assert proc.wait()==0
    index={c['id']:c for c in cells}
    for c in cells:
        if not c['leaf']:
            a,b=(index[j]for j in c['children']);dim='common' if c['cut_axis']==0 else 'secondary';other='secondary'if dim=='common' else 'common'
            assert a[dim][0]==c[dim][0] and a[dim][1]==b[dim][0] and b[dim][1]==c[dim][1] and a[other]==b[other]==c[other] and a['parent']==b['parent']==c['id']
    dump(O/'correlated_real_tree.json',cells);dump(O/'three_radii_real.json',roots)
    print([(c['radius_den'],c['real_cost_W'],c['real_norm_reserve'],c['direct_residual_P'])for c in roots])
if __name__=='__main__':run()
