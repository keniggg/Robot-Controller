"""Exhaust every binary64 input of each declared local 8-ULP-edge tile."""
from pathlib import Path
import sys,itertools
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
source=src('C','interval_transition/static_map.py')
sys.path.insert(0,str(source.parent));import static_map as sm
import numpy as np
z=np.load(R/'terminal_candidates/shapes.npz');P=z['A_P'];D=z['D'];center=z['center'];refs=z['refs'];pos=lambda x:np.nextafter(x,np.inf)
def upper(x,xc):
 # In these tiles x_q and xc_q have same sign and ratio in [1/2,2] (exact subtraction).
 assert np.all((x[:8]/xc[:8]>.5)&(x[:8]/xc[:8]<2))
 e=(x-xc)/D
 v=e@P@e;ab=abs(e)@abs(P)@abs(e)
 # 2 divisions per term and at most 2*24 multiply-add accumulations in the BLAS expression.
 # The relaxed margin also bounds the rounding in ab, the final sum and subnormal products.
 return float(pos(v+1e-12*ab+1e-300))
rowsout=[];a=[];b=[];domain=[]
for rr in [0,76,168]:
 xc=center.copy();xc[0]=refs[rr,0]
 under=xc.copy();under[8:16]=[1e-6,-1e-6,1e-6,-1e-6,1e-6,-1e-6,1e-7,-1e-7];under[16:]=[.01,-.01,.01,-.01,.01,-.01,.002,-.002]
 for factor in [1.,1/32]:
  u0=under.copy();u0[8:]*=factor
  for block,axes in [('q',range(8)),('v',range(8,16)),('warm',range(16,24))]:
   axes=list(axes);peakx=peaky=0.;first=len(a)
   for bits in itertools.product([0,1],repeat=8):
    x=u0.copy()
    for j,k in zip(axes,bits):
     if k:x[j]=pos(x[j])
    y=sm.evaluate(x[:8],x[8:16],x[16:],refs[rr],0.)
    peakx=max(upper(x,xc),peakx);peaky=max(upper(y,xc),peaky)
    a.append(x);b.append(y)
   status='PASS_EXHAUSTIVE_BINARY_TILE' if max(peakx,peaky)<1/1024 else 'INPUT_OUTSIDE_OR_ENCLOSURE_INCONCLUSIVE' if peakx>=1/1024 else 'IMAGE_BOUND_INCONCLUSIVE'
   rowsout.append(dict(reference_row=rr,block=block,perturbation_factor=factor,state_low=u0.tolist(),nextafter_axes=axes,closed_interval_cardinality=256,first_packed_row=first,last_packed_row=len(a)-1,max_input_energy_upper=peakx,max_image_energy_upper=peaky,energy_limit=1/1024,status=status))
table=R/'nonlinear_invariance/native_binary_tiles.npz'
with table.open('xb') as fp:np.savez_compressed(fp,x=np.array(a),y=np.array(b))
put('nonlinear_invariance/native_binary_tiles.json',dict(code=sha(Path(__file__)),selection_hash=sha(R/'terminal_candidates/selected_shape_definition.json'),tables=sha(table),tiles=rowsout,native_point_forwards=sm.coef_calls,all_source_q_v_warm_points=np.unique(np.array(a),axis=0).shape[0],native_steps=0,scope='one-ULP rectangular slices; each listed binary64 input evaluated exhaustively in each tile, all unlisted coordinates singleton; no coverage of the ellipsoid interior from these tests'))
