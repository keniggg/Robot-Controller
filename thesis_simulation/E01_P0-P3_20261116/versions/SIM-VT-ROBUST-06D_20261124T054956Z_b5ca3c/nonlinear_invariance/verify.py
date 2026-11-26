"""Read back identities, bounded graph rows and the negative all-domain decision."""
from common import *
import re
import numpy as np
c=read(T/'terminal_set_certificate.json')
assert c['selected_candidate']=='B_policy_scaled' and not c['full_native_invariance_proved']
for name,h in c['evidence_sha256'].items():
    assert sha(D/name)==h,name
with np.load(T/'selected_membership.npz') as x:
    b=x['all_contained']
    assert b.shape==(247,448) and np.array_equal(b[:,:248],x['contained'])
    assert b[:,0].sum()==176 and np.all(b[:,1:]>=b[:,:-1]) and np.all(b[:,32:]) and not np.all(b[:,31])
with np.load(N/'extended_graph.npz') as z:
    states=z['states'];en=z['enclosures']
    assert states.shape==(247,201,24) and en.shape==(247,200,8,4)
    q=states[:,1:,:8];v=states[:,1:,8:16]
    assert np.all((en[...,0]<=q)&(q<=en[...,1])&(en[...,2]<=v)&(v<=en[...,3]))
assert len(rows(N/'directed_probe_forms.csv'))==2955 and len(rows(T/'terminal_reachability_by_prefix.csv'))==247
assert read(N/'greatest_finite_invariant_subset.json')['size_of_greatest_positive_invariant_subset']==0
assert read(N/'global_real_enclosure.json')['unresolved']==8
report=D/'reports/P1_终端非线性.md'
for link in re.findall(r'\]\(([^)]+)\)',report.read_text()):
    assert (report.parent/link).is_file(),link
print('PASS terminal identities, 49400 appended mathematical edges, 247 complete finite memberships, 2955 point certificates, 8 unresolved real cells and report links. No dynamics.')
