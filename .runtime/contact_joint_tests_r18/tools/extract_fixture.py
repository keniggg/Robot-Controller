"""Extract two immutable endpoint contracts; retain byte/hash provenance.

This selects existing scalar/vector fields only. It does not replay, synthesize
new evidence or make the historical rejected task successful.
"""
import gzip
import hashlib
import json
from pathlib import Path
import sys


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


attempt, destination = map(Path, sys.argv[1:3])
evidence_path = attempt / 'review_handoff/rejected_contact_evidence.json'
events_path = attempt / 'review_handoff/stage_events.json'
evidence_bytes = evidence_path.read_bytes()
events_bytes = events_path.read_bytes()
evidence = json.loads(evidence_bytes)
source_log = Path(evidence['source_log'])
source_lines = source_log.read_bytes().splitlines()
height = {}
for event in json.loads(events_bytes)['rows']:
    message = event['message']
    if 'contact height retry:' in message:
        row = json.loads(message[message.index('{'):])
        height[row['plan_id']] = row

failure_fields = (
    'success', 'plan_id', 'scope', 'execution_authorized', 'failed_stage',
    'failure_code', 'reason', 'contact_terminal_failure', 'source_sample',
    'epoch_ns', 'model_sha256', 'opening_m',
)
rows = []
model_xml = None
for index in (0, 5):
    extracted = evidence['rows'][index]
    raw_line = source_lines[extracted['line'] - 1]
    assert digest(raw_line) == extracted['raw_line_sha256']
    payload = extracted['payload']
    failure = payload['precheck']
    reference = failure['contact_failure_replay']['reference']
    receipt_path = Path(reference['store_root']) / reference['relative_path']
    blob = receipt_path.read_bytes()
    assert digest(blob) == reference['gzip_sha256']
    raw = gzip.decompress(blob)
    assert digest(raw) == reference['object_sha256']
    receipt = json.loads(raw)
    xml = receipt['model']['xml']
    assert digest(xml.encode()) == receipt['model']['sha256']
    if model_xml is None:
        model_xml = xml
    assert model_xml == xml
    assert receipt['scene']['plan_id'] == payload['plan_id']
    assert receipt['scene']['source_ns'] == payload['source_stamp_ns']
    assert receipt['following_sample'] == failure['source_sample']
    assert receipt['opening_m'] == failure['opening_m']
    search = height[payload['plan_id']]['search']
    rows.append(dict(
        historical_row=index,
        failure={key: failure[key] for key in failure_fields},
        scene=receipt['scene'],
        goal_pose=payload['poses_xyz_xyzw'][2],
        poses=payload['poses_xyz_xyzw'],
        gripper=receipt['config']['evaluated_gripper'],
        planned_opening_m=receipt['config']['gripper']['open_position_m'],
        contact_geometry_evidence=json.loads(payload['contact_geometry_evidence']),
        maximum_translation_m=search['lateral_placement']['maximum_translation_m'],
        translation_evidence_limit_m=search['proposals'][1]['placement']['before']['translation_evidence_limit_m'],
        provenance=dict(receipt_path=str(receipt_path), receipt_gzip_sha256=digest(blob),
            receipt_object_sha256=digest(raw), log_line=extracted['line'],
            log_line_sha256=digest(raw_line)),
    ))
fixture = dict(schema_version=1,
    description='Two rejected r17 contact endpoint contracts. No historical path or execution certificate.',
    original_outcome='FAILED: NEAR_FIELD_NO_REACHABLE_CANDIDATE',
    synthetic_variations_are_tests_only=True,
    model_xml=model_xml, model_sha256=digest(model_xml.encode()), rows=rows,
    provenance=dict(extractor_sha256=digest(Path(__file__).read_bytes()),
        evidence_path=str(evidence_path), evidence_sha256=digest(evidence_bytes),
        events_path=str(events_path), events_sha256=digest(events_bytes),
        source_log=str(source_log),
        selected_failure_fields=list(failure_fields),
        extraction='Exact field selection; numeric source values and model XML unchanged.'))
encoded = (json.dumps(fixture, indent=2, ensure_ascii=False, allow_nan=False)+'\n').encode()
destination.write_bytes(encoded)
assert destination.read_bytes() == encoded
print(json.dumps(dict(fixture=str(destination), bytes=len(encoded), sha256=digest(encoded), rows=len(rows))))
