"""Check positive finite diagnostics and fail-closed evidence identity with no state writes."""
import sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'settling_criteria'), str(ROOT/'supervisor_integration')]
import final_review as review
from common import dump
def run():
    gate=review.ReviewedReplay()
    out=[gate.decision(k,o) for k in range(493) for o in (0,1)]
    assert len(out)==986 and all(r.get('finite_terminal_window') and r['diagnostic'] for r in out)
    assert all(not r['qualified'] and r['reason']=='nonlinear_invariance_unproven' for r in out)
    for bad in [(None,0),(False,0),(493,0),(0,2),(-1,0)]:
        assert gate.decision(*bad)['reason']=='unknown_timing_input'
    try:gate.decision(0,0,invariant_proved=True)
    except TypeError:pass
    else:raise AssertionError('caller asserted a proof')
    from pinned_review import PINNED
    # Inject corrupt bytes under a disposable local test view; the original files stay immutable.
    for changed in ('terminal_sets/selected_membership.npz','prefix_coverage/raw_subcases.jsonl','terminal_sets/terminal_set_certificate.json'):
        with tempfile.TemporaryDirectory(dir=ROOT/'tests') as tmp:
            base=Path(tmp)
            for f in PINNED:
                p=base/f;p.parent.mkdir(exist_ok=True,parents=True)
                if f==changed:p.write_bytes(b'{"invariant_proved":true}')
                else:p.symlink_to(ROOT/f)
            src=review.ROOT
            try:
                review.ROOT=base
                try:review.ReviewedReplay()
                except ValueError as exc:assert 'input digest changed' in str(exc)
                else:raise AssertionError(changed)
            finally:review.ROOT=src
    if '--archive' in sys.argv:dump('tests/final_review_receipt.json',dict(complete_physical_permission=False,
        cases=['986 histories finite diagnostic and whole-set gate closure','invalid indexes including bool','caller asserted invariance refused',
        'changed terminal bitmap rejected','corrupt original-owner record refused','self-reported terminal proof rejected'],
        passed=6,math_variants=986,physical_steps=0,actuator_writes=0))
    print('PASS 6 final entry tests, all 986 bounded histories')
if __name__=='__main__':run()
