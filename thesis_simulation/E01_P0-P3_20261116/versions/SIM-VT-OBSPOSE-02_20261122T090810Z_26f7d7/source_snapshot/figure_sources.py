"""Build plot inputs with per-figure lineage, explicit units and scientific scopes."""
from archive_recovery import D,P,read,save,sha
from compare_designs import rows
pack=D/'figures/numerical_sources'
scope='simulation-derived | original wrist mount | analytic projection / native planning | no observation exposure'
def emit(name,sources,data):
    for n in sources:assert (D/n).is_file()
    save('figures/numerical_sources/'+name+'.json',dict(scope=scope,sources={n:sha(D/n) for n in sources},data=data))
decision=read(D/'results/decision.json')
old=read(D/'geometry/recovered_AB.json')
s=rows('geometry/height_sweep.csv')
def before_after(k,z):
    return {'z':old[z][2]*1000,**{n:old[k][n]['fov_ratio'] for n in ('A','B')}}
emit('F01_height_sensitivity',['geometry/height_sweep.csv','geometry/recovered_AB.json','geometry/old_sensitivity.json'],
    dict(height_mm=[float(x['target_z_mm']) for x in s],A=[float(x['A_fov_ratio']) for x in s],B=[float(x['B_fov_ratio']) for x in s],
         before=before_after('nominal','nominal_target'),after=before_after('terminal','terminal_target')))
bound=read(D/'geometry/new_A_upper_bound.json')
extra=read(D/'results/refinement_window.json')
emit('F02_conditional_B_bound',['geometry/new_A_upper_bound.json','results/refinement_window.json','results/decision.json'],
     dict(edge_y=bound['K']['height']-.5,outer=bound['outer_hull_uv'],inner=bound['inner_hull_uv'],actual=bound['reference_uv'],
          values=[extra['terminal']*100,decision['terminal_only_B_best']*100,decision['conditional_upper']*100]))
a_search=rows('geometry/A_search.csv');a_poses=read(D/'geometry/A_exploration_poses.json')
b_search=rows('geometry/B_search.csv');b_poses=read(D/'geometry/B_candidate_details.json')
ref=read(D/'geometry/refinement.json')
# The recovered six-angle f1391 reference is pinned by the previous source evidence.
from pathlib import Path
import ast
src=P/'source_snapshot/geometric_pair.py'
assign=next(n for n in ast.parse(src.read_text()).body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='qlate')
reference=ast.literal_eval(assign.value.args[0])
emit('F03_joint_space_candidates',['geometry/A_search.csv','geometry/B_search.csv','geometry/A_exploration_poses.json','geometry/B_candidate_details.json','geometry/refinement.json'],
    dict(reference_q=reference,reference_source_sha256=sha(src),A=[dict(id=r['candidate_id'],q=a_poses[r['candidate_id']]['q_rad'],
        group='eligible A' if r['stable_A']=='True' else 'screened out') for r in a_search if r['candidate_id'] in a_poses],
        B=[dict(id=r['id'],q=b_poses[r['id']]['q_rad'],group='strict' if r['mode'].startswith('strict') else 'operational')
           for r in b_search]+[dict(id=ref['candidate_id'],q=ref['q_rad'],group='supplement')]))
schemes=rows('results/schemes.csv')
cells=[]
for x,label in zip(schemes,['1   Strict partial','2   Strict 90%','3   Operational']):
    val=lambda k:float(x[k])
    valid=x['geometry']=='PASS'
    cells.append([label,f"{val('A_min')*100:.2f}–{val('A_max')*100:.2f}",
                  f"{val('B_min')*100:.2f}–{val('B_max')*100:.2f}" if valid else f"≤{val('B_conditional_upper')*100:.2f} (bound)",
                  f"{val('SO3_deg'):.2f} / {val('target_view_deg'):.2f}" if valid else 'No B',f"{val('linear_scale_ratio'):.3f}" if valid else '—',x['native'] if valid else 'Excluded\nby geometry'])
emit('F04_three_designs',['results/schemes.csv','results/decision.json'],dict(cells=cells,units='degree, fraction, percent; pose differences at terminal state'))
trace=rows('geometry/per_step_conditional_projections.csv');fine=rows('geometry/refinement_per_step.csv')
a=decision['A_id'];op=decision['recommended_B'] if decision['recommended_scheme']=='scheme3' else next(r['B_id'] for r in schemes if r['scheme']=='scheme3')
rec=[[r for r in trace if r['id']==a],fine,[r for r in trace if r['id']==op]]
assert all([int(r['step']) for r in g]==list(range(129)) for g in rec)
emit('F05_settling_window',['geometry/per_step_conditional_projections.csv','geometry/refinement_per_step.csv','raw/independent_settled/trajectory.jsonl','results/schemes.csv'],
    dict(time=[float(r['sim_s']) for r in rec[0]],series=[[float(r['ratio']) for r in group] for group in rec],ids=[a,ref['candidate_id'],op]))
routes=rows('results/selected_path_evidence.csv')
assert all(x['native_pass']=='True' for x in routes)
emit('F06_native_collision_planning',['results/selected_path_evidence.csv']+sorted({v['native_receipt'] for v in routes}),
     dict(names=[r['label'] for r in routes],env_mm=[float(r['continuous_world_mm']) for r in routes],self_mm=[float(r['continuous_self_mm']) for r in routes]))
