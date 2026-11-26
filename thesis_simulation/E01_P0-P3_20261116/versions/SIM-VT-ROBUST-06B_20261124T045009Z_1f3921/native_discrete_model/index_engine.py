"""Index real definitions in pinned 3.2.3 C sources; no MuJoCo module imported."""
import re,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import ROOT,sha,j,save,write_rows
D=ROOT/'native_discrete_model'
sources=j(D/'upstream_identity.json')
for r in sources['files']:assert sha(D/'upstream_3.2.3'/r['name'])==r['sha256']
roles={'forward':{'mj_fwdPosition':'FK / M / collision / instantiate / transmission / projection','mj_fwdVelocity':'velocities, passive forces, equality reference and bias','mj_fwdActuation':'clamp control and forces, moment transpose, joint limits','mj_fwdAcceleration':'unconstrained acceleration','warmstart':'compare candidate initialization costs','mj_fwdConstraint':'native Newton selection, qacc_warmstart updated','mj_forwardSkip':'per-stage order, optional callback','mj_forward':'zero advancing time, mutable derived state','mj_advance':'semi-implicit update: v first, q with updated v, then clock','mj_implicitSkip':'M-hD; LDL; smooth plus constraint force','mj_step1':'position and velocity stages; analysis only','mj_step2':'input-dependent derivative and integrator; forbidden','mj_step':'integrator dispatch; forbidden'},
'support':{'mj_stateSize':'packed state width','mj_getState':'packed state read','mj_setState':'component-ordered state restore','mj_integratePos':'scalar hinge/slide position update in the source; not invoked'},
'core_constraint':{'mj_instantiateEquality':'e(q), sign and sparse Jacobian','mj_diagApprox':'invweight0 for both joints','getsolparam':'solref/solimp and refsafe','getimpedance':'piecewise impedance','mj_makeImpedance':'regularizer R and K/B/I','mj_referenceConstraint':'Jv and aref','mj_constraintUpdate_island':'equality quadratic branch','mj_makeConstraint':'assemble active rows','mj_projectConstraint':'dual projection if needed'},
'derivative':{'mjd_actuator_vel':'affine velocity bias, no force clamp branch in derivative','mjd_passive_vel':'mechanical passive velocity term','mjd_smooth_vel':'bias derivative excluded by implicitfast'},
'core_smooth':{'mj_crb':'composite inertia','mj_factorI':'factorization','mj_solveLD':'sparse factor solve','mj_rne':'bias acceleration inverse dynamics'},
'passive':{'mj_passive':'passive elements, damping and callbacks'},'sensor':{'mj_sensorPos':'position-stage sensor observations','mj_sensorVel':'velocity stage','mj_sensorAcc':'acceleration stage'},
'solver':{'mj_solNewton':'primal Newton entry','mj_solCG':'alternative, inactive here'}}
rows=[]
for file,spec in roles.items():
    p=D/'upstream_3.2.3/src/engine'/('engine_'+file+'.c')
    lines=p.read_text().splitlines()
    for name,role in spec.items():
        regex=re.compile(r'^(?:static )?(?:void|int|mjtNum) '+re.escape(name)+r'\(')
        i=next(i for i,s in enumerate(lines) if regex.search(s))
        end=next(n for n in range(i+1,len(lines)) if lines[n]=='}')
        rows.append(dict(file=str(p.relative_to(ROOT)),function=name,first_line=i+1,last_line=end+1,role=role,sha256=sha(p)))
write_rows('native_discrete_model/源码函数索引.csv',rows)
save('native_discrete_model/map.json',dict(commit=sources['commit'],audited_functions=len(rows),timestep_s=.002,
 integrator='implicitfast',dynamic_state=['q8','v8','ctrl8','qacc_warmstart8','eq_active','time','other frozen integration components'],
 controller_state=['owner/epoch','stop_latch','held_reference','last_written_index','one_inflight','arm/finger dwell','hold reference'],
 eq_force_state='per-step efc_force and solver efc_state derived, not packed history; single joint equality remains enabled',
 force_law='unit gear: clamp of kp*(r-q)-kv*v after ctrl range check; second joint force limit applied',
 constrained_stage='Newton initializes from warmstart or smooth solve, outputs qacc and constraint force; qacc_warmstart becomes constrained qacc',
 update='B=M-h*D_native; a_star=solve(B,f_smooth+J^T lambda_native); v_plus=fl(v+h*a_star); q_plus=fl(q+h*v_plus); t_plus=fl(t+h)',
 derivative='D_native uses current affine actuator velocity bias and passive part; velocity derivative of RNE skipped. Source derivative routine does not remove bias merely because actual actuator force is clamped.',
 state_write_vs_dispatch='restoration sets private state slots, including ctrl. No controller callback, no target dispatch and no integration.',
 integrators_invoked=0,step1_invoked=0,step2_invoked=0))
print(len(rows),'native definitions indexed')
