"""Build the offline entry's trust list from reviewed primary receipts. Run once before sealing this version."""
from pathlib import Path
import sys,pprint
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'settling_criteria'))
from common import *
def main():
    cert=read(ROOT/'terminal_sets/terminal_set_certificate.json')
    candidate=cert['selected_candidate']
    if candidate!='B_policy_scaled' or cert['full_native_invariance_proved'] is not False:
        raise ValueError('Terminal design changed; this negative qualification review is no longer applicable')
    membership='terminal_sets/selected_membership.npz'
    if cert['membership_sha256']!=sha(ROOT/membership) or cert['policy_sha256']!=sha(ROOT/'settling_criteria/policy.json'):
        raise ValueError('terminal certificate/calibration source mismatch')
    pairs=read(ROOT/'nonlinear_invariance/schur_certificates.json')['result'][candidate]
    assert pairs['global_Fh_remainder_upper'] is None and pairs['full_native_invariance'] is False
    assert pairs['all_velocity_support_pass'] and pairs['geometry_support_pass'] and pairs['all_peak_to_peak_drift_support_pass']
    files=['terminal_sets/terminal_set_certificate.json',membership,'settling_criteria/policy.json','nonlinear_invariance/schur_certificates.json',
           'prefix_coverage/raw_subcases.jsonl','prefix_coverage/finite_predicate_certificate.json','prefix_coverage/986_predicate_intervals.csv',
           'prefix_coverage/owner_replay.json','prefix_coverage/bound_feedback_replay.json','supervisor_integration/validated_feedback.py',
           'supervisor_integration/finite_hold.py','supervisor_integration/terminal_gate.py','prefix_coverage/replay.py','prefix_coverage/interval_check.py']
    checks={n:sha(ROOT/n) for n in files}
    dump('prefix_coverage/terminal_binding_fields.json',dict(selected=candidate,invariant=False,
         certificate=checks[files[0]],membership=checks[membership],source='review of current bounded receipts and complete-set proof status'))
    with (ROOT/'supervisor_integration/pinned_review.py').open('x') as f:
        f.write('"""Artifacts inspected and pinned before final archive. Do not regenerate during replay."""\nSELECTED='+repr(candidate)+'\nPINNED='+pprint.pformat(checks,sort_dicts=True)+'\n')
if __name__=='__main__':main()
