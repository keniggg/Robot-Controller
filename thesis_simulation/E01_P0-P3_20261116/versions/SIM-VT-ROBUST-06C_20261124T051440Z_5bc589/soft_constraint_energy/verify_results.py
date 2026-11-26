"""Reconcile graph hashes, energy counters, all logical prefixes, terminal-set membership and report links."""
from shared import *
import re
import numpy as np

def main():
    eq,path=design()
    cert=read(ROOT/'soft_constraint_energy/final_energy_certificate.json')
    assert cert['identities']==ids(eq)
    assert cert['state_graph_sha256']==sha(ROOT/'interval_transition/finite_states.npz')
    assert cert['inflight_extension_sha256']==sha(ROOT/'interval_transition/inflight_extra.npz')
    assert cert['bound_stream_sha256']==sha(ROOT/'soft_constraint_energy/final_edge_bounds.npz')
    with np.load(ROOT/'soft_constraint_energy/final_edge_bounds.npz',allow_pickle=False) as data:
        a,b,c=[data[k] for k in ('normal','frozen','extra')]
        assert a.shape==(246,5) and b.shape==(247,246,5) and c.shape==(247,5)
        assert a.shape[0]+(b.shape[0]*b.shape[1])+c.shape[0]==61255
        for arr in (a,b,c):
            assert np.all(np.isfinite(arr)) and np.all(arr[...,0]<=arr[...,1]) and np.all(arr[...,1:]>0)
    def get_rows(p):
        with (ROOT/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    pref=get_rows('soft_constraint_energy/final_defect_by_prefix.csv')
    highest=max(pref,key=lambda row:float(row['total_with_extra_J']))
    assert int(highest['last_reference_index'])==cert['maximizing_upper_including_extra_row']
    assert float(highest['total_with_extra_J'])==cert['cumulative_positive_including_extra_upper_J']
    assert cert['remaining_after_finite_bounds_J']>0 and cert['whole_stop_and_physical_hold_sum_upper_J'] is None
    rectangle=read(ROOT/'terminal_invariant/rectangle_counterexample.json')
    assert rectangle['outward_on_J1_rad'][0]>0 and rectangle['reachable_from_design']=='UNKNOWN'
    ell=read(ROOT/'terminal_invariant/ellipsoid_certificate.json')
    arrival=read(ROOT/'terminal_invariant/finite_entry_certificate.json')
    assert 0<ell['weighted_one_step_contraction_upper']<1 and ell['actual_nonlinear_remainder_supremum'] is None
    assert arrival['shape_sha256']==sha(ROOT/'terminal_invariant/ellipsoid_parameters.npz')
    with np.load(ROOT/'terminal_invariant/finite_membership.npz',allow_pickle=False) as f:
        assert f['contained'].shape==(247,248) and f['contained'][:,-1].all()
        assert f['first_entry'].max()==arrival['latest_first_entry_relative_steps']
    tests=get_rows('prefix_coverage/493_branches.csv')
    assert len(tests)==len({(x['request_after_row'],x['at_most_one_inflight_row']) for x in tests})==493
    assert all(x['observed_postfreeze_event']=='physical_settling_criteria_unbound' for x in tests)
    report=ROOT/'reports/P3P5_能量与停稳.md'
    for link in re.findall(r'\]\(([^)]+)\)',report.read_text()):assert (report.parent/link).is_file(),link
    print('PASS 61255 energy edges, 61256 terminal memberships, 247 frozen rows, 493 timing branches, report links; no dynamics')
if __name__=='__main__':main()
