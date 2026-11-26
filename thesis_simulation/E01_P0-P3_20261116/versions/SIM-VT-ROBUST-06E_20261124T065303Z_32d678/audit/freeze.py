from io06e import *
import numpy as np,os,subprocess
term=get(src('D','terminal_sets/terminal_set_certificate.json'))
bindings=term['identity'];w=src('D','nonlinear_invariance/quiet_probe_states.npz')
with np.load(w) as z:assert z['x'].shape==z['y'].shape==(591,24)
with np.load(src('D','nonlinear_invariance/quiet_parameters.npz')) as z:assert z['B_policy_scaled_P'].shape==(24,24) and z['refs'].shape==(247,8)
critical=['terminal_sets/terminal_set_certificate.json','terminal_sets/selected_membership.npz','nonlinear_invariance/quiet_parameters.npz','nonlinear_invariance/quiet_probe_states.npz','nonlinear_invariance/global_real_cells.csv','prefix_coverage/247_prefixes.csv','prefix_coverage/493_branches.csv','prefix_coverage/timing_subcases.csv','prefix_coverage/raw_subcases.jsonl','prefix_coverage/986_predicate_intervals.csv','settling_criteria/policy.json','wallclock_monitor/timestamps.csv','nonlinear_invariance/extended_graph.npz']
hashes={p:sha(src('D',p)) for p in critical}
for k,h in term['evidence_sha256'].items():assert sha(src('D',k))==h
assert all(len(rows(src('D',p)))==n for p,n in zip(critical[4:8],[8,247,493,986]))
put('audit/baseline_terminal_manifest.json',dict(parent=N['D'],parent_sha256sums={N[k]:sha(V/N[k]/'SHA256SUMS') for k in N},terminal_set_hash=term['candidate_parameters_sha256'],terminal_certificate_hash=hashes[critical[0]],prefix_manifest_hash=hashes[critical[5]],branch_manifest_hash=hashes[critical[6]],shape='24 = q8,v8,warmstart8',specific_files=hashes,host_cpu=len(os.sched_getaffinity(0)),mount=subprocess.check_output(['findmnt','-no','SOURCE,TARGET,FSTYPE','-T',str(R)],text=True).strip(),**bindings))
