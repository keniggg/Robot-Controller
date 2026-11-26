from pathlib import Path
import hashlib
import json
import sys
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
stage = root/'.runtime/gen9_contact_selected_height_20261012'
session = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
assert Path('/media/zhuyupei/SanStand').is_mount()
manifest = stage/'delivery_manifest.json'
delivery_sha = hashlib.sha256(manifest.read_bytes()).hexdigest()
assert delivery_sha == sys.argv[1]
test = Path(__file__).with_name('test_gen9_height_three_build_independent.py')
test_sha = hashlib.sha256(test.read_bytes()).hexdigest()
assert test_sha == '6c5a3f5643f110984d04a502c6afbedea4cf20c6fe7a6b2aeb431fe3ee4eb3dc'
target = 'src/alicia_flexible_grasp_supervisor/tests/'+test.name
assert (stage/target).read_bytes() == test.read_bytes()

def evidence(name):
    folder = session/'verification'/name
    imports = json.loads((folder/'imports.json').read_text())
    tree = ET.parse(folder/'pytest.xml')
    suites = tree.getroot().findall('.//testsuite')
    summary = {key:sum(int(s.attrib[key]) for s in suites) for key in ('tests','failures','errors','skipped')}
    return dict(directory=str(folder), summary=summary, imports=imports,
                files_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in (folder/'imports.json',folder/'pytest.xml',folder/'pytest.log')})

before = evidence('gen9_height_three_build_baseline_r2')
after = evidence('gen9_height_three_build_candidate_r2')
assert before['summary'] == dict(tests=10, failures=4, errors=0, skipped=0)
assert after['summary'] == dict(tests=10, failures=0, errors=0, skipped=0)
for filename, sha in after['imports']['files'].items():
    path = Path(filename)
    if not path.is_absolute():
        path = root/path
    assert hashlib.sha256(path.read_bytes()).hexdigest() == sha

first = 1791808341.288757-1791808264.957453250
duplicate = 7.786099
simulation = 7.6057729280000785
deadline = (1791808354957432985-1791808264957453250)/1e9
report = dict(schema=1, passed=True, delivery_sha256=delivery_sha,
    scope='independent_real_three_build_controlled_clock_counterexample',
    test_scope=[target], test_source=str(test), test_sha256=test_sha,
    source_files_sha256=after['imports']['files'], baseline=before, candidate=after,
    observations=[
        'Real ModeAware _check_direct_registered_candidate invokes its real base method and builder, then builds again before simulated MuJoCo; real _publish_selected_preview builds a third time.',
        'Three returned rich plans are equal in every field and have the same recomputed plan_id; all four poses acquire the same translation once, and source sequence is unchanged.',
        'Baseline makes six fresh adapter requests [original,height]*3. Candidate makes four [original,height,height,height]; all use original unchanged phase deadline.',
        'Each strict request invokes original _final_contact_sequence_evaluation, original current phase validation and a new test-double service response with an independent fresh_call counter.',
        'Production MuJoCo validator accepts the existing complete lift-diagnostic fixture under original no-lift policy; no response verdict is stubbed.',
        'Six deadline/revocation cases reject late strict, late simulation and expired publication; no publisher sink receives a plan.',
        'Initial true-MRO run found missing preferred_recipe/skip_proposal_indices override support. Author added passthrough without changing yield/defer conditions; final fixed override is covered here.'
    ],
    controlled_clock=dict(first_success_after_station_start_sec=first,
        original_phase_duration_sec=deadline, original_selection_reserve_sec=2.,
        measured_duplicate_rebuild_sec=duplicate, measured_simulation_sec=simulation,
        original_simulation_return_sec=first+duplicate+simulation,
        hypothetical_fresh_recheck_costs_sec=[.1,1.,2.],
        candidate_publish_times_sec=[first+2*value+simulation for value in (.1,1.,2.)],
        interpretation='Measured historical duplicate and simulation delays plus explicitly chosen fresh-check costs form deterministic counterexamples; this is not a future latency guarantee.'),
    limitations=[
        'The controlled clock advances only the selected strict-check and simulation durations. Real GEN9 also spent about 0.396239 seconds between the second accepted log and service receipt, plus other unmodeled overhead; therefore the fixture reserve margin is not a runtime claim. Adding that observed overhead still leaves the modeled candidates within the 90-second phase, but the 2-second fresh-cost scenario would no longer retain the full 2-second selection reserve.',
        'Starts from an existing frozen post-registration geometry fixture. Registration, full registered geometry gate, early candidate gates and continuity inputs are test doubles; no new claim about their physical acceptance is made.',
        'Contact RPC, payload transport, MuJoCo HTTP client and final publisher are local test doubles. Original call-chain methods, plan builder, height/margin logic, fresh service adapter, phase validator and MuJoCo gate validator execute.',
        'Ticket validity is a controlled test hook. It tests mandatory hook ordering and late-result rejection, not the entire live identity subsystem.',
        'No ROS service, action, control parameter, temperature query or live HTTP request was issued. No production source was changed by this independent review.',
        'An earlier output directory named gen9_height_three_build_before_adapter actually contains an intermediate AFTER-adapter pass (SHA 6dd2116...). It is not baseline-failure evidence and is deliberately excluded here.',
        'No successful real-world grasp or future trajectory following is proved by this offline review.'
    ],
    historical_evidence={})
for relative in ('gen9_analysis/termination_and_fk_second_view_review.json',
                 'gen9_analysis/current_original_simulation_gate/result.json'):
    path = session/relative
    report['historical_evidence'][str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
out = session/'verification/gen9_height_three_build_independent_review.json'
out.write_text(json.dumps(report, indent=2, ensure_ascii=False)+'\n')
print(json.dumps(dict(path=str(out),sha256=hashlib.sha256(out.read_bytes()).hexdigest(),
                     passed=True,delivery_sha256=delivery_sha),indent=2))
