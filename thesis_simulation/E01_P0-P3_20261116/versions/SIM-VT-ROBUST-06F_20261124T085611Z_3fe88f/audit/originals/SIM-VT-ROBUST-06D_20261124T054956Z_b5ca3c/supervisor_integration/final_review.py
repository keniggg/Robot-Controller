"""Version-specific, read-only adjudication. No caller supplies a success Boolean.

The public entry accepts only two ordinal identifiers; all inputs, frames and
complete-window checks are looked up from frozen, hash-pinned artifacts.
No checker for non-linear invariance of the *whole* set has been certified
for 06D. The positive state of this interface is consequently a finite diagnostic.
"""
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'settling_criteria'))
from common import *

class ReviewedReplay:
    def __init__(self):
        from pinned_review import PINNED,SELECTED
        self.ids=dict(PINNED)
        for name,h in self.ids.items():
            if sha(ROOT/name)!=h:raise ValueError('input digest changed: '+name)
        self.source=read(ROOT/'terminal_sets/terminal_set_certificate.json')
        with np.load(ROOT/'terminal_sets/selected_membership.npz',allow_pickle=False) as npz:
            self.members=npz['all_contained']
        self.members.setflags(write=False)
        data=[json.loads(s) for s in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_bytes().splitlines()]
        self.rows={(r['branch_index'],r['freeze_native_offset']):r for r in data}
        if len(self.rows)!=986 or len(data)!=986:raise ValueError('missing, duplicate or changed subcase')
        proof=read(ROOT/'prefix_coverage/finite_predicate_certificate.json')
        if proof['raw_replay_sha']!=self.ids['prefix_coverage/raw_subcases.jsonl'] or not proof['all_pass']:
            raise ValueError('predicate certificate missing')
        hard=read(ROOT/'prefix_coverage/bound_feedback_replay.json')
        if hard['raw_replay_sha256']!=proof['raw_replay_sha'] or hard['subcases_compared']!=986:raise ValueError('owner provenance missing')
        if not hard['all_results_byte_equivalent'] or not SELECTED:raise ValueError('incomplete replay')
    def decision(self,branch_index,freeze_offset):
        if type(branch_index) is not int or type(freeze_offset) is not int or (branch_index,freeze_offset) not in self.rows:
            return dict(qualified=False,diagnostic=False,reason='unknown_timing_input')
        row=self.rows[branch_index,freeze_offset]
        j=row['last_reference_row'];a=row['hold_start_boundary'];b=row['diagnostic_end_boundary']
        if a is None or b is None or b-a!=100 or row['conditional_result']!='PASS':
            return dict(qualified=False,diagnostic=False,reason='finite_diagnostic_missing')
        if not row['latched_through_last_boundary'] or not row['stale_ticket_rejected'] or row['owner_end_hold_boundary']!=b:
            return dict(qualified=False,diagnostic=False,reason='owner_evidence_incomplete')
        if self.members.shape!=(247,448) or not (self.members[j,a:b+1].size==101 and self.members[j,a:b+1].all()):
            return dict(qualified=False,diagnostic=True,reason='finite_terminal_window_missing')
        # A future positive result requires a separately implemented whole-set verifier; no externally supplied flag can enter here.
        return dict(qualified=False,diagnostic=True,finite_terminal_window=True,reason='nonlinear_invariance_unproven')

if __name__=='__main__':
    r=ReviewedReplay()
    states=[r.decision(k,o) for k in range(493) for o in (0,1)]
    print('finite diagnostics',sum(s['diagnostic'] for s in states),'certified complete',sum(s['qualified'] for s in states))
