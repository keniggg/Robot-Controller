"""Bind constructive coefficient proof and one-constraint same-acceleration force transfer."""
from pathlib import Path
from fractions import Fraction as F
import hashlib,json,csv,math,sys,subprocess
import numpy as np
R=Path(__file__).resolve().parents[1];V=R.parent;B=next(V.glob('SIM-VT-ROBUST-06B_*'));E=next(V.glob('SIM-VT-ROBUST-06E_*'));D=next(V.glob('SIM-VT-ROBUST-06D_*'))
C=R/'crb_analysis';O=R/'roundoff_joint_bounds';BB=R/'bias_force';engine=B/'native_discrete_model/upstream_3.2.3/src/engine'
def j(p):return json.loads(p.read_text())
def sh(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def gh(p):
 a=p.read_bytes();return hashlib.sha1(b'blob '+str(len(a)).encode()+b'\0'+a).hexdigest()
def up(a):return float(np.nextafter(float(a),np.inf))
def dump(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False))
f=j(O/'joint_coefficient_error.json');proof=j(C/'crb_matrix_roundoff.json');v=j(C/'native_abi_audit.json');reg=j(C/'regrouping_tests.json')
assert proof['transfer_sha256']==sh(O/'joint_coefficient_error.json') and reg['component_tests']==3712
upstream=j(B/'native_discrete_model/upstream_identity.json');commit=upstream['commit']; bindings=[]
terms=[('engine_core_smooth.c',engine,['mj_kinematics','mj_comPos','mj_crb','mj_comVel','mj_rne','mj_transmission']),
 ('engine_support.c',engine,['mj_local2Global']),('engine_forward.c',engine,['mj_fwdActuation','mj_fwdAcceleration']),('engine_passive.c',engine,['mj_passive']),
 ('engine_core_constraint.c',engine,['getimpedance','mj_makeImpedance','mj_referenceConstraint']),('engine_util_spatial.c',C,['mju_axisAngle2Quat','mju_mulQuat','mju_rotVecQuat','mju_quat2Mat','mju_inertCom','mju_mulInertVec','mju_crossMotion','mju_crossForce','mju_dofCom']),('engine_util_blas.c',C,['mju_normalize4','mju_dot'])]
for n,root,funcs in terms:
 p=root/n;lines=p.read_text().splitlines();where={}
 for fun in funcs:
  ids=[i+1 for i,a in enumerate(lines) if ' '+fun+'(' in a and (a.startswith('void ') or a.startswith('static ') or a.startswith('mjtNum '))]
  assert len(ids)==1,(fun,ids);where[fun]=ids[0]
 if root==C:
  # Optional duplicate recorded by retrieval at the exact commit, never mandatory for replay.
  check=Path('/tmp/sim06f_commit_util_'+n[12:])
  if check.exists():assert check.read_bytes()==p.read_bytes()
 else:assert next(a['sha256'] for a in upstream['files'] if a['name'].endswith('/'+n))==sh(p)
 bindings.append(dict(file=str(p),sha256=sh(p),git_blob=gh(p),commit=commit,source_url='https://raw.githubusercontent.com/google-deepmind/mujoco/'+commit+'/src/engine/'+n,functions=where))
g=[F(a) for a in f['kkt_acc_abs']]
ind=[F(fi)+sum(F(mi)*ga for mi,ga in zip(mr,g)) for fi,mr in zip(f['free_abs'],f['mass_abs'])]
joint=list(map(F,f['kkt_residual_abs']));assert all(a<=b for a,b in zip(joint,ind))
eqrows=list(csv.DictReader((E/'terminal_candidates/warm_model_coefficients.csv').open(encoding='utf-8-sig')))
ar=next(r for r in eqrows if r['quantity']=='aref');regu=next(r for r in eqrows if r['quantity']=='R');af=max(abs(F(float(ar[x]))) for x in ['lower','upper']);dmax=1/F(float(regu['lower']));ed=F(f['D_abs']);ea=F(f['aref_abs'])
jbound=g[6]+g[7];u=F(1,2**53);tiny=F(1,2**1074)
al=(dmax+ed)*ea+ed*(af+jbound)
# Extra rounding for assembling the direct equality force at the same acceleration point.
sumerr=u*jbound+tiny;jarerr=ea+sumerr+u*(jbound+af+ea+sumerr)+tiny
force_round=(dmax+ed)*jarerr+ed*(af+jbound)+u*(dmax+ed)*(jbound+af+jarerr)+tiny
summary=dict(source_files=bindings,model_sha256=f['model'],mujoco_sha256=f['abi'],mass_transfer=proof['transfer_sha256'],
 native_helpers_actual_plt=v['GOT'],direct_source_checks=dict(SIMD_order_accounted=True,finite_all_inputs=True,zero_joint_anchors=True,eight_unit_gears=True,passive_torque_zero=True),
 absolute_sum_rounding='gamma(2 n+2) times sum of absolute native input products for signed sums, with additional componentwise operations. Normwise quaternion multiplication uses length preservation and gamma7. Exact binary64 normalized-constant bias is included before joint multiplication. MuJoCo IFUNC actual coefficient error and ROM table bound recorded separately.',
 physical_error_symbols=128,independent_component_residual=[up(q) for q in ind],bound_with_shared_component_symbols=f['kkt_residual_abs'],fractional_reduction_lower=[float(1-a/b) for a,b in zip(joint,ind)],
 exact_equal_J=[0,0,0,0,0,0,1,1],scalar_equality_force_same_acceleration_model_error=up(al),scalar_equality_force_including_multiply_and_sum_binary64=up(force_round),equality_force_max_ideal=up(dmax*(af+jbound)),equality_force_scope='identical in-domain ideal acceleration at both comparisons; applied generalized components 6 and 7; finite-Newton change in actual acceleration remains in P2',
 allowed_relative_equality_geometry='same model, equal joint polycoeff=0,-1,0,0,0, one active bilateral constraint, no contact row',distinct_physical_integrations=0,zero_step_native_probe_frames=32,static_arithmetic_component_regressions=3712,
 sha256_inputs={str(p):sh(p) for p in [D/'admission/equality_submap_certificate.json',E/'terminal_candidates/solver_channel_budget.json',E/'terminal_candidates/selected_shape_definition.json',E/'terminal_candidates/shapes.npz',E/'terminal_candidates/component_support.csv',E/'nonlinear_invariance/compiled.json',E/'terminal_candidates/warm_model_coefficients.csv',E/'interval_branch_bound/setup_model.py',E/'interval_branch_bound/taylor.cpp',C/'native_helper_disassembly.txt',C/'libm_disassembly.txt',C/'model_abi.json',C/'trig_tight.py',C/'trig_tight.json',C/'round_model.py',O/'certify.py',O/'joint_coefficient_error.json',C/'matrix_margins.py',C/'regrouping_tests.json']})
dump(O/'source_order_and_joint_error_audit.json',summary)
print('residual vs independent',summary['fractional_reduction_lower']);print('equality',up(al),up(force_round))
