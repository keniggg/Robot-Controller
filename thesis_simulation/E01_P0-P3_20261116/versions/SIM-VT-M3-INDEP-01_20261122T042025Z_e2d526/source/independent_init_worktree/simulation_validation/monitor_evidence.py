"""Bind display explanations to the actual immutable plan provenance."""
import json
from pathlib import Path

from .evidence import reference
from .monitor_contract import observation_decision


def recorded_decision(preparation):
    if preparation is None:
        return observation_decision()
    path = Path(preparation)
    sources = [reference(path)]
    document = json.loads(path.read_text())
    for _ in range(4):
        parent = document.get('source_preparation')
        if not parent: break
        if reference(parent['path']) != parent:
            raise ValueError('display plan provenance changed')
        sources.append(parent); document = json.loads(Path(parent['path']).read_text())
    request = document.get('source_request')
    stamp = document.get('original_source_stamp_ns')
    if not request or stamp is None:
        return observation_decision(source=sources)
    if reference(request['path']) != request:
        raise ValueError('display decision request changed')
    log = Path(request['path']).parent.parent/'observation_preflight.jsonl'
    if not log.is_file(): return observation_decision(source=sources)
    rows = [json.loads(line) for line in log.read_text().splitlines() if line]
    matches = [row for row in rows if row.get('source_stamp_ns') == stamp]
    if len(matches) != 1:
        return observation_decision(source=sources)
    return observation_decision(matches[0], source=dict(preparation=sources, request=request,
                                                        preflight=reference(log)))


def completed_stage_status(task, evaluation, termination):
    """Retain reached stages at finish; never turn full-task blockers into pass."""
    result = dict(task, current_phase='finished', stopped=True, termination=termination,
                  component_passed=evaluation.get('passed') if evaluation else None)
    stages = []
    for entry in task.get('stages', []):
        entry = dict(entry)
        if entry['status'] == 'running':
            entry['status'] = 'completed' if evaluation and evaluation.get('passed') else 'stopped'
        stages.append(entry)
    result['stages'] = stages
    result['summary'] = task['summary']+'；本轮已结束。'
    return result
