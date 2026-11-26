"""Enumerate a binary64 16-axis q/v cell. Use only native readback at zero-time boundaries."""
from pathlib import Path
import sys,hashlib,time,resource
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
source=src('C','interval_transition/static_map.py')
sys.path.insert(0,str(source.parent));import static_map as sm
import numpy as np
from fractions import Fraction
out=R/'nonlinear_invariance'
def main():
 started=time.monotonic();parent=get(out/'native_newton_warm_boxes.json')
 rec=next(z for z in parent['rows'] if z['row']==0 and z['fixed_v'][2] and z['status'].startswith('PASS'))
 f=np.load(R/'terminal_candidates/shapes.npz');ref=f['refs'][rec['row']];qv=np.r_[rec['fixed_q'],rec['fixed_v']];w=np.array(rec['warm_center']);rad=rec['halfwidth']
 endpoints=np.stack([qv,np.nextafter(qv,np.inf)],axis=1)
 assert np.all(endpoints[:,1]>endpoints[:,0]);assert np.all(sm.m.dof_simplenum==0) and sm.m.opt.disableflags==sm.m.opt.enableflags==0 and not sm.mj.mj_isSparse(sm.m)
 opts=np.arange(256,dtype=np.uint16);bits=(opts[:,None]>>np.arange(8,dtype=np.uint16))&1
 qs=endpoints[:8][np.arange(8),bits];vs=endpoints[8:][np.arange(8),bits]
 seed=sm.seed.copy();seed[0]=0.;seed[17:25]=w;seed[25:33]=ref
 ids=[('dense_M',64),('qM',sm.m.nM),('f',8),('a',8),('D',1),('aref',1),('b',1),('L',64),('der',sm.m.nM)]
 total=sum(n for k,n in ids);minimum=np.full(total,np.inf);maximum=np.full(total,-np.inf)
 packed_hash=hashlib.sha256();inputs_hash=hashlib.sha256();qrows=[];count=0;newton_diagnostic=set()
 M=np.empty((8,8));H=np.empty((8,8));d=sm.mj.MjData(sm.m);expectedJ=np.array([0.]*6+[1.,1.])
 assert np.all(qs[0].view('u8')==qv[:8].view('u8')) and np.all(vs[255].view('u8')==endpoints[8:,1].view('u8'))
 for qi,q in enumerate(qs):
  if time.monotonic()-started>210:raise RuntimeError('wall budget')
  local=hashlib.sha256();seed[1:9]=q
  for vi,v in enumerate(vs):
   seed[9:17]=v
   sm.mj.mj_setState(sm.m,d,seed,sm.spec);sm.mj.mj_forward(sm.m,d)
   assert d.time==0 and d.ncon==0 and d.ne==d.nefc==1 and np.array_equal(d.efc_J,expectedJ)
   assert np.array_equal(d.qpos.view('u8'),q.view('u8')) and np.array_equal(d.qvel.view('u8'),v.view('u8')) and np.array_equal(d.ctrl,ref)
   sm.mj.mj_fullM(sm.m,M,d.qM);H[:,:]=M;H[6:,6:]+=float(d.efc_D[0]);L=H.copy();assert sm.mj.mju_cholFactor(L,1e-15)==8
   sm.derivative(sm.m._address,d._address,0);der=np.ascontiguousarray(d.qDeriv[d.mapD2M])
   cv=np.concatenate((M.ravel(),d.qM,d.qfrc_smooth,d.qacc_smooth,d.efc_D.copy(),d.efc_aref.copy(),d.efc_b.copy(),L.ravel(),der))
   assert np.all(np.isfinite(cv));np.minimum(minimum,cv,out=minimum);np.maximum(maximum,cv,out=maximum)
   key=memoryview(cv).cast('B');packed_hash.update(key);local.update(key);inputs_hash.update(q.tobytes()+v.tobytes());count+=1
   newton_diagnostic.add(int(sum(d.solver_niter)))
  qrows.append(dict(q_bits_index=qi,first=qi*256,last=qi*256+255,native_coefficients_sha256=local.hexdigest()))
 assert count==2**16
 data={};i=0
 for name,num in ids:data[name+'_lo']=minimum[i:i+num];data[name+'_hi']=maximum[i:i+num];i+=num
 with (out/'native_microcell_coefficients.npz').open('xb') as fh:np.savez_compressed(fh,endpoints=endpoints,anchor=w,warm_radius=rad,fixed_reference=ref,**data)
 tab('nonlinear_invariance/native_microcell_qblocks.csv',qrows)
 put('nonlinear_invariance/native_microcell_enumeration.json',dict(samples=count,unique_encoded_q_positions=256,unique_encoded_velocities=256,grid_order='q index then velocity index; bit j picks that component upper; closed positive zero endpoint encoded 0x0000000000000000, negative zero excluded by total order',parent=sha(out/'native_newton_warm_boxes.json'),shape=sha(R/'terminal_candidates/selected_shape_definition.json'),parent_row=rec['row'],warm_radius=rad,nominal_solver_iterations=sorted(newton_diagnostic),input_qv_stream=inputs_hash.hexdigest(),coefficient_stream=packed_hash.hexdigest(),packed_coefficients=sha(out/'native_microcell_coefficients.npz'),qblock_digests=sha(out/'native_microcell_qblocks.csv'),source_model=sm.sha(sm.xml),native_abi=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],native_static_forward_calls=count,physical_integrations=0,control_dispatches=0,wall_limit_s=240,elapsed_s=time.monotonic()-started,zero_velocity_lower_endpoint_count=int(np.sum(qv[8:]==0))))
if __name__=='__main__':main()
