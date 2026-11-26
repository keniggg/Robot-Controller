"""Read-only audit of the two proof levels and their denominators."""
import collections,csv,json,math
from pathlib import Path
from first_boundary import OUT,ROOT,PARENT,load,sha
def table(name):
    with (OUT/name).open(newline='') as f:return list(csv.DictReader(f))
first=load(OUT/'first_boundary.json');nextbox=load(OUT/'interval_coverage.json')
for doc in (first,nextbox):
    for path,expected in doc.get('source_sha256',doc.get('input_sha256',{})).items():
        assert sha(Path(path))==expected,path
stored=load(ROOT/'initial_state_identity/readback/receipt.json')
assert first['initial']==stored['bench_restored_state_hash']==stored['bench_source_hash'] and stored['counts']['full_forward_bench_scratch']==1
data=table('first_boundary_axes.csv')
assert len(data)==8 and all(float(r['implicit_acc_lower'])<=float(r['native_detached_LD_solve'])<=float(r['implicit_acc_upper']) for r in data)
assert all(r['velocity_lower'] and r['position_lower'] for r in data)
assert float(data[4]['constrained_forward_qacc'])*float(data[4]['implicit_acc_upper'])<0
states=table('conditional_tube_axes.csv')
assert len(states)==16 and all(r['native_qualified']=='False' for r in states)
assert [min(float(r['signed_remaining_to_face']) for r in states if int(r['destination'])==k)>0 for k in [2,3]]==[True,False]
pref=table('stop_prefix_coverage.csv')
assert len(pref)==493 and {int(r['stop_after_accepted_reference']) for r in pref}==set(range(247))
assert all(int(r['last_accepted_row'])==int(r['stop_after_accepted_reference'])+int(r['adversarial_inflight_rows']) for r in pref)
assert all(r['full_stop_from_this_prefix']=='UNPROVEN' and not r['hold_end_step'] for r in pref)
assert nextbox['native_covered_edges']==first['certified_native_edges_from_exact_start']==1
assert nextbox['steps_granted']==nextbox['actual_steps']==first['native_steps_executed']==0
print('PASS: bound-state identity, eight independent detached sparse-solve checks, two conditional interval levels, 493 timing rows over 247 prefixes, no terminal inference or physical steps')
