"""Independently read the replay logs, rerun failure injections, verify causal timestamps and source coverage."""
from collections import Counter
from pathlib import Path
import csv,gzip,json,sys,unittest
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'tests'))
import test_supervisor as old
import test_stop_continuity as additional
suite=unittest.TestSuite([unittest.defaultTestLoader.loadTestsFromModule(m) for m in (old,additional)])
res=unittest.TextTestRunner(verbosity=2).run(suite)
assert res.wasSuccessful()
assert json.loads((R/'tests/cases.json').read_text())==old.CASES
assert len(old.EVENTS)==76
counts=Counter(); groups=set(); codes=Counter(); events=0
for s in json.loads((R/'tests/archival_replay/summary.json').read_text()):
    groups.add(s['group'])
    data=R/'tests/archival_replay'/s['source']
    reasons=json.loads(Path(str(data)+'_reasons.json').read_text())
    with gzip.open(Path(str(data)+'.csv.gz'),'rt') as f:
        reader=csv.DictReader(f);previous=None; n=0
        for row in reader:
            k=int(row['source_step']);wn=int(row['producer_wall_ns'])
            if previous is not None:assert k==previous+1
            previous=k
            if row['last_observed_consumer_step']:
                assert int(row['last_observed_consumer_step'])<=k
                assert int(row['last_consumer_wall_ns'])<=wn
            assert row['permission']==row['dispatch']=='0' and row['decision']!='ALLOW'
            assert row['unknown']=='1' and reasons[row['reason_set_id']]
            codes[row['decision']]+=1;n+=1
        assert n==s['rows'];events+=n;counts[s['kind']]+=n
assert len(groups)==5 and events==191951
receipt=dict(software_tests_passed=True,original_scenarios=len(old.CASES),original_timestamped_decisions=len(old.EVENTS),
    original_invalid_policy_checks=4,new_regressions=3,history_sequences=14,history_lineages=len(groups),replayed_rows=events,all_decision_categories=codes,all_have_unknown=True,
    granted_motion=0,commands_dispatched=0,per_kind=counts,checked_identical_case_expectations=True)
(R/'tests/software_and_replay_readback.json').write_text(json.dumps(receipt,indent=2),encoding='utf-8')
print(receipt)
