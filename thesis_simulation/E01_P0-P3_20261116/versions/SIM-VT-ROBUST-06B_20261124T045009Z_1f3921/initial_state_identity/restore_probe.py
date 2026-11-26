"""Archive-only startup identity readback. All imported full states live in private memory."""
import csv, copy, ctypes, hashlib, json, os, runpy, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT.parent
OUT=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
assert sys.flags.isolated and sys.flags.no_site and Path.cwd()==OUT
A=BASE/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
PRE=BASE/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
A4=BASE/'SIM-VT-ROBUST-04A_20261123T070016Z_173aff'
A3=BASE/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def write(p,obj):
    with (OUT/p).open('x',encoding='utf-8') as f:json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False)
lineage={}
manifests={}
def sealed(p):
    p=p.resolve(); v=BASE/p.relative_to(BASE).parts[0]
    if v not in manifests:
        manifests[v]={s.split('  ',1)[1]:s.split('  ',1)[0] for s in (v/'SHA256SUMS').read_text().splitlines()}
    h=sha(p); assert manifests[v].get(p.relative_to(v).as_posix())==h, str(p)
    lineage[str(p)]=h
    assert os.statvfs(str(p)).f_flag & os.ST_RDONLY
    return p
def checked(p):return read(sealed(p))
protocol=read(ROOT/'initial_state_identity/protocol.json')
assert protocol['bench']['forward_budget']==1 and protocol['historical']['forward_calls']==0
locked=checked(A3/'restore_design/locked_inputs.json')
for k in ('runtime_configuration','runtime___init__.py','runtime_libmujoco.so.3.2.3','model_xml','settled','observed','state_layout','scene_identity'):
    ptr=locked['inputs'][k];p=Path(ptr['path'])
    assert sha(p)==ptr['sha256'],str(p);lineage[str(p)]=ptr['sha256']
    if k not in ('runtime___init__.py','runtime_libmujoco.so.3.2.3'):sealed(p)
sealed(A4/'source_snapshot/restore_once.py')
sealed(A4/'restored_state/state_vectors.npz')
sealed(A4/'restored_state/restore_receipt.json')
sec=sealed(A3/'finger_certificate/native_platform/simulation_validation/child_bootstrap.py')
runpy.run_path(str(sec))['install_seccomp']()
cfg=read(Path(locked['inputs']['runtime_configuration']['path']))
sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
import mujoco as mj
import numpy as np
assert mj.__version__=='3.2.3'
native=ctypes.CDLL(locked['inputs']['runtime_libmujoco.so.3.2.3']['path'])
assert native.mjp_pluginCount()==0
cb=('control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter','time')
def callback_free():
    return all(getattr(mj,'get_mjcb_'+k)() is None and ctypes.c_void_p.in_dll(native,'mjcb_'+k).value is None for k in cb)
assert callback_free()
ns={k:[os.environ['HOST_NS_'+k],os.readlink('/proc/self/ns/'+k)] for k in ('net','pid','mnt')}
assert all(x!=y for x,y in ns.values())
assert not any(p.name.startswith(('ttyUSB','ttyACM','hidraw','video','alicia','bus','dri')) for p in Path('/dev').iterdir())
proc={k:v.strip() for k,v in (s.split(':',1) for s in Path('/proc/self/status').read_text().splitlines() if ':' in s)}
assert proc['NoNewPrivs']=='1' and proc['Seccomp']=='2' and int(proc['CapEff'],16)==0
spec=int(mj.mjtState.mjSTATE_INTEGRATION)
assert spec==locked['state_spec']==8191
setstate=mj.mj_setState;forward=mj.mj_forward
attempts=[]
def forbidden(*args,**kwargs):
    attempts.append('forbidden native call');raise AssertionError('unexpected state mutator')
for k in ('mj_setState','mj_forward','mj_step','mj_step1','mj_step2','mj_implicit','mj_Euler','mj_RungeKutta','mj_forwardSkip','mj_resetData','mj_resetDataKeyframe','mjd_transitionFD'):
    if hasattr(mj,k):setattr(mj,k,forbidden)
def vh(x):return hashlib.sha256(np.asarray(x,dtype='<f8').tobytes(order='C')).hexdigest()
def bits(x):return np.asarray(x,dtype='<f8').view('<u8')
def diff(x,y):return np.flatnonzero(bits(x)!=bits(y)).tolist()
def get(m,d):
    x=np.empty(mj.mj_stateSize(m,spec),dtype='float64')
    mj.mj_getState(m,d,x,spec)
    return x
schema=list(csv.DictReader(Path(locked['inputs']['state_layout']['path']).read_text(encoding='utf-8-sig').splitlines()))
def layout(m):
    offset=0;ret={}
    for row in schema:
        n=mj.mj_stateSize(m,int(row['bit']));ret[row['field']]=[offset,n];offset+=n
    assert offset==mj.mj_stateSize(m,spec)
    return ret
counts={'full_state_import_history':0,'full_state_import_bench':0,'full_forward_bench_scratch':0}
def restore(model,state,label):
    d=mj.MjData(model); fresh=get(model,d)
    orig=np.asarray(state,dtype='<f8')
    orig.flags.writeable=False
    x=np.array(orig,copy=True,order='C',dtype=np.float64)
    assert x.flags.owndata and x.flags.aligned and x.flags.c_contiguous and x.flags.writeable
    assert x.dtype==np.float64 and not np.shares_memory(x,orig) and not any(np.shares_memory(x,getattr(d,k)) for k in ('qpos','qvel','ctrl','qacc_warmstart'))
    assert x.shape==(len(fresh),) and np.isfinite(x).all() and callback_free() and not counts['full_state_import_'+label]
    counts['full_state_import_'+label]+=1
    setstate(model,d,x,spec)
    immediate=get(model,d)
    assert not diff(immediate,orig) and not diff(x,orig)
    return d,fresh,immediate

old_xml=Path(locked['inputs']['model_xml']['path']);old_settled=read(Path(locked['inputs']['settled']['path']))
expected_obs=read(Path(locked['inputs']['observed']['path']))
for k,v in locked['inputs'].items():
    if k.startswith('asset_'):
        assert sha(sealed(Path(v['path'])))==v['sha256']
hist=np.asarray(old_settled['state'],dtype='<f8')
assert sha(Path(locked['inputs']['settled']['path']))==expected_obs['fresh_state_sha256']
assert vh(hist)==locked['integration_sha256'] and locked['source_step']==128 and len(hist)==146
hist_model=mj.MjModel.from_xml_path(str(old_xml))
assert hist_model.nplugin==0
layout_h=layout(hist_model)
assert all(layout_h[x['field']]==[int(x['offset']),int(x['size'])] for x in schema)
with np.load(A4/'restored_state/state_vectors.npz',allow_pickle=False) as arc:
    assert not diff(hist,arc['historical']) and not diff(hist,arc['final_readonly'])
h,hfresh,hnow=restore(hist_model,hist,'history')
assert vh(h.ctrl)==locked['ctrl_bytes_sha256'] and vh(h.qpos)==vh(old_settled['qpos'])
assert vh(h.qvel)==vh(old_settled['qvel']) and h.time==old_settled['source_simulated_seconds']

local=checked(A/'admission/start_87z9c4y_/local_start.json')
c=checked(A/'controller_integration/static_uy14kcao/result.json')
cold_pre=checked(PRE/'isolation/probe_xmcbi0_h/probe.json')
contract=checked(PRE/'models/stop_bench/scene_contract.json')
bench_xml=sealed(PRE/'models/stop_bench/model.xml')
assert sha(bench_xml)==local['model_hash']==contract['model_sha256']
for name,expected in contract['asset_sha256'].items():assert sha(sealed(bench_xml.parent/'assets'/name))==expected
assert sha(PRE/'models/stop_bench/scene_contract.json')==local['scene_hash']
path=sealed(A/'bench_trajectory/bench_path.npz'); assert sha(path)==local['path_hash']
with np.load(path,allow_pickle=False) as arc:q0=arc['ref'][0].copy()
with np.load(sealed(A/'admission/start_87z9c4y_/start_vectors.npz'),allow_pickle=False) as arc:
    design=arc['intended_initial_state'];geometry_stub=arc['native_static_q_with_ctrl_zero']
    assert np.array_equal(q0,arc['r8'])
q=contract['bench_static_inspection_q8']
assert vh(q0)==vh(q)==vh(local['proposed_r8'])==vh(h.ctrl)
assert not local['intended_state_installed'] and contract['bench_dynamic_initialization']=='not executed'
assert vh(design)==local['source_state_hash'] and vh(geometry_stub)==local['actual_private_state_hash']
bench=mj.MjModel.from_xml_path(str(bench_xml)); assert bench.nq==bench.nv==bench.nu==8 and bench.na==bench.nplugin==0
layout_b=layout(bench)
d,cold,now=restore(bench,design,'bench')
assert vh(now)==local['source_state_hash'] and vh(cold)==c['source_state_sha256']==cold_pre['state_sha256_before']
assert not diff(d.qpos,q) and not diff(d.ctrl,q) and np.all(d.qvel==0.) and np.all(d.qacc_warmstart==0.) and d.time==0.
assert diff(geometry_stub,now)==list(range(25,33)) and len(diff(cold,now))==16
assert len(diff(h.qpos[:8],q))==8
snapshot=copy.copy(d)
assert all(not np.shares_memory(getattr(snapshot,k),getattr(d,k)) for k in ('qpos','qvel','ctrl','qacc_warmstart','qacc'))
assert vh(get(bench,snapshot))==vh(design) and not counts['full_forward_bench_scratch'] and callback_free()
counts['full_forward_bench_scratch']+=1
forward(bench,snapshot)
aft=get(bench,snapshot)
w0,wn=layout_b['mjSTATE_WARMSTART']
assert all(w0<=i<w0+wn for i in diff(now,aft)) and vh(get(bench,d))==vh(design) and vh(get(hist_model,h))==vh(hist)
assert d.time==snapshot.time==0.0 and not any(int(w.number) for w in snapshot.warning)
sys.path.insert(0,str(PRE/'source'))
for n in ('bench_clearance','measurement_geometry','measurement_clearance'):sealed(PRE/('source/'+n+'.py'))
for n in ('pair_roster.csv','fcl_bench_static','range_receipt.json'):sealed(PRE/('geometry/'+n))
from bench_clearance import BenchClearance
fcl=BenchClearance(mj,bench,OUT)
try: pair_result,pair_data=fcl.read(snapshot,0)
finally:fcl.close()
assert pair_result['count']==85 and not pair_result['overlapping_pairs']
assert pair_result['minimum_m']==local['native_minimum_m'] and vh(get(bench,d))==vh(now)
write('static_fcl.json',pair_data)

names=[f'Joint{i}' for i in range(1,7)]+['left_finger','right_finger']
assert list(bench.jnt_qposadr)==list(range(8)) and list(bench.jnt_dofadr)==list(range(8))
def payload(m,d,vals):
    ids=[m.joint(n).id for n in names];all_names=[m.actuator(i).name for i in range(m.nu)]
    return dict(state_vector_length=len(vals),state_spec=spec,time=float(d.time),state_sha256=vh(vals),q8=d.qpos[m.jnt_qposadr[ids]].tolist(),v8=d.qvel[m.jnt_dofadr[ids]].tolist(),
                qpos=d.qpos.tolist(),qvel=d.qvel.tolist(),warmstart=d.qacc_warmstart.tolist(),ctrl8=d.ctrl.tolist(),activation=d.act.tolist(),actuator_order=all_names,eq_active=d.eq_active.tolist(),
                nbody=m.nbody,nq=m.nq,nv=m.nv,na=m.na,neq=m.neq,nu=m.nu,layout=layout(m))
ids=dict(model_sha256=local['model_hash'],scene_sha256=local['scene_hash'],path_sha256=local['path_hash'])
write('historical_146.json',dict(**payload(hist_model,h,hnow),model_sha256=sha(old_xml),source_step=128,source_group_id=old_settled['source_group_id'],scene=old_settled['scene'],path_association='historical settled source only; no local trajectory',forward_calls=0))
write('bound_bench_108.json',dict(**ids,**payload(bench,d,now),role='D: installed isolated simulation initial state',source_step=0,physical_trial_id=None,
        frozen_state_sha256=vh(design),geometry_center_equals_qpos=True,actual_recovery_bit_equal=True,retained_owner_state_after_scratch_sha256=vh(get(bench,d)),source_vector_file_sha256=sha(A/'admission/start_87z9c4y_/start_vectors.npz'),historical_preparation_claim=contract['bench_dynamic_initialization']))
write('derived_on_scratch.json',dict(**ids,time_s=snapshot.time,source_state_sha256=vh(now),scratch_state_after_sha256=vh(aft),changed_full_state_slots=diff(now,aft),
        changed_fields=['mjSTATE_WARMSTART'] if diff(now,aft) else [],qacc=snapshot.qacc.tolist(),qacc_warmstart=snapshot.qacc_warmstart.tolist(),qfrc_bias=snapshot.qfrc_bias.tolist(),
        qfrc_passive=snapshot.qfrc_passive.tolist(),qfrc_actuator=snapshot.qfrc_actuator.tolist(),actuator_force=snapshot.actuator_force.tolist(),qfrc_constraint=snapshot.qfrc_constraint.tolist(),
        qM=snapshot.qM.tolist(),qfrc_smooth=snapshot.qfrc_smooth.tolist(),qpos=snapshot.qpos.tolist(),qvel=snapshot.qvel.tolist(),ctrl=snapshot.ctrl.tolist(),eq_active=snapshot.eq_active.tolist(),pre_forward_qacc_warmstart=d.qacc_warmstart.tolist(),qDeriv_post_forward_uncomputed=snapshot.qDeriv.tolist(),nefc=snapshot.nefc,efc_type=snapshot.efc_type.tolist(),efc_id=snapshot.efc_id.tolist(),efc_pos=snapshot.efc_pos.tolist(),efc_vel=snapshot.efc_vel.tolist(),efc_force=snapshot.efc_force.tolist(),efc_aref=snapshot.efc_aref.tolist(),ncon=snapshot.ncon,solver_niter=snapshot.solver_niter.tolist(),contacts_new_dynamic=0,scope='zero-step instantaneous derivative, no transition or stop measurement'))
for n,src,fresh,imm,fin,lay in [('146',hist,hfresh,hnow,get(hist_model,h),layout_h),('108',design,cold,now,get(bench,d),layout_b)]:
    with (OUT/(n+'_slots.csv')).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['index0','field','field_index','source_le_f64','source_bits_hex','fresh_bits_hex','immediate_bits_hex','post_scratch_owner_bits_hex','final_equal'])
        for name,(start,size) in lay.items():
            for i in range(start,start+size):
                w.writerow([i,name,i-start,repr(float(src[i]))]+[format(bits(z)[i],'016x') for z in (src,fresh,imm,fin)]+[bool(bits(fin)[i]==bits(src)[i])])
A_meta=dict(role='A: registered geometric q8 without velocity, CTRL or solver state',q8=q,q8_sha256=vh(q),geometric_convenience_snapshot_sha256=vh(geometry_stub),full_state_defined=False)
C_meta=dict(role='C: original cold static wiring; new fresh state equals original digest',full_state_sha256=vh(cold),q8=cold[1:9].tolist(),control=cold[25:33].tolist(),original_source='static_zero06a')
write('four_state_comparison.json',dict(A=A_meta,B=payload(hist_model,h,hnow),C=C_meta,D=payload(bench,d,now),
       comparisons={'A_B':{'q8_equal':False,'q8_different_axes':diff(q,h.qpos[:8]),'full_vector':'undefined for A; B from different model'},
                    'A_C':{'q8_equal':False,'full_vector':'undefined for A'},'A_D':{'q8_equal':True,'full_vector':'undefined for A; enriched old A snapshot differs from D exactly in eight CTRL'},
                    'B_C':{'full_vector':'different models and dimensions','q8_equal':False},'B_D':{'q8_equal':False,'v8_equal':False,'ctrl8_equal':True,'full_vector':'different models and dimensions'},
                    'C_D':{'q8_equal':False,'full_vector_equal':False,'mismatch_indices':diff(cold,now)}},
       fake_geometry_A_full_snapshot_vs_D_mismatches=diff(geometry_stub,now),historical_8_actual_minus_geometry=(h.qpos[:8]-q0).tolist()))
np.savez_compressed(OUT/'full_states.npz',historical_source=hist,historical_fresh=hfresh,historical_live=hnow,static_cold=cold,geometry_only_companion=geometry_stub,bench_source=design,bench_live=now,bench_live_after_diagnostics=get(bench,d),bench_scratch_after_forward=aft)
assert not attempts and callback_free() and not any(n in sys.modules for n in ['rospy','roscpp','rclpy','serial','pyrealsense2','simulation_validation.a_physics_worker'])
write('source_sha256.json',lineage)
write('receipt.json',dict(status='PASS',kernel_namespaces=ns,seccomp=proc['Seccomp'],no_new_privs=proc['NoNewPrivs'],cap_eff=proc['CapEff'],callbacks_null=cb,
        frozen_path_hash=local['path_hash'],bench_source_hash=vh(design),bench_restored_state_hash=vh(get(bench,d)),bench_restore_count=1,historical_146_source_hash=vh(hist),
        historical_146_matched=146,local_108_matched=108,source_after_scratch_exact=True,bench_scratch_changed_slots=diff(now,aft),solver_warmstart_changed_only=bool(diff(now,aft)),
        fcl_pair_count=pair_result['count'],minimum_static_clearance_m=pair_result['minimum_m'],pair=pair_result['pair'],runtime=mj.__version__,counts=counts,
        isolated_restores_of_eight_historical_or_planned_CTRL_scalars=2,total_restored_ctrl_scalar_slots=16,manual_ctrl_assignment=0,dispatch=0,mj_steps=0,physical_trials=0,hardware=0,carton_dynamic_contact=0,
        RGBD=0,YOLO=0,method_B_motion=0,forbidden_calls=attempts,nominal_time_advanced_s=0,admission_issued=False))
print('PASS 146/146 and 108/108, 2 state copies, 1 workspace forward, 0 physical intervals')
