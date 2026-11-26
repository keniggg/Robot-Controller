#!/usr/bin/env python3
"""Read existing audit/profile files and write an honest root-cause note."""
import json
from pathlib import Path

ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/planner_analysis')
before = json.loads((ROOT/'before_manifest.json').read_text())
pure = json.loads((ROOT/'pure_preparation_profile_before.json').read_text())
source = json.loads((ROOT/'source_validation_profile_before.json').read_text())
audit = json.loads(Path(pure['audit_path']).read_text())
fk = audit['observation_failure_diagnostics']['joint_space_fk_search']['audit']
summary = dict(scope='original supplemental observation planner read-only analysis',
    production_changed=False, source_manifest=before,
    recorded_hint=dict(checked_count=pure['recorded_ik_hint']['checked_count'],
        used_sec=pure['recorded_ik_hint']['used_sec']),
    pure_prequery_seconds=[v['pure_before_queries_sec'] for v in pure['measured_stages']],
    actual_parameter_and_frozen_source_validation_seconds=[v['elapsed_sec'] for v in source['trials']],
    message_import_seconds=source['moveit_first_import_sec'],
    FK_directions=[dict(gap_index=v['gap_index'], phase=v['search_phase'],
        elapsed_sec=v['elapsed_sec'], reason=v.get('reason'),
        failed_gates=[key for key,value in v.get('endpoint_checks',{}).items()
            if isinstance(value,dict) and value.get('ok') is False]) for v in fk['directions']],
    conclusions=[
        'Recorded zero hints do not establish absence of inverse kinematics: zero service queries were attempted.',
        'Repeated pure scheduling work is measurable but too small to explain the original 3.701-second prequery time.',
        'New-process readonly parameter/hash and message-import timings do not reproduce original in-node scheduling or GIL contention.',
        'Recorded FK solver produced numerical endpoints, rejected by unchanged robust support and arrival visibility gates; it is not zero numerical IK.',
        'No evidence yet supports changing coordinate conventions, safety margins, model limits or source age.',
        'Instrument wall and current-thread CPU stage times in the original 3-second budget before claiming a root-cause fix.'],
    execution_authority=False, temperature_queried=False, motion_called=False)
(ROOT/'analysis_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:summary[k] for k in ('production_changed','recorded_hint','pure_prequery_seconds',
    'actual_parameter_and_frozen_source_validation_seconds','message_import_seconds')},indent=2))
