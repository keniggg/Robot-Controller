"""Audit and deterministically replay actual MoveGroup action exchanges.

This is recorded transport, not a MoveIt solver or a physics simulation. An
unrecorded request is an error. The archive cannot answer IK or scene services.
"""
import argparse
import base64
from collections import Counter
import gzip
import hashlib
import io
import json
import os
from pathlib import Path
import random

from .catalog import load_catalog, verify_record
from .evidence import checked_path, digest, read_json, reference, write_new


class UnrecordedRequest(RuntimeError):
    pass


def message_bytes(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


class RecordedActionExchange:
    """A single-use ordered byte-exact transcript; no endpoint or fallback."""
    def __init__(self, pairs):
        self.pairs, self.index = pairs, 0

    def consume(self, serialized_goal):
        if self.index >= len(self.pairs):
            raise UnrecordedRequest('MoveGroup transcript exhausted')
        pair = self.pairs[self.index]
        if serialized_goal != pair['goal']['bytes']:
            raise UnrecordedRequest('MoveGroup goal differs from the next recorded request')
        self.index += 1
        return pair['result']['bytes']

    def service(self, *_args, **_kwargs):
        raise UnrecordedRequest('No recorded IK/planning-scene service transcript')


def load_pairs(case, recorded_case):
    from moveit_msgs.msg import MoveGroupActionGoal, MoveGroupActionResult
    classes = {'/move_group/goal':MoveGroupActionGoal, '/move_group/result':MoveGroupActionResult}
    receipt_ref = reference(recorded_case/'recorded_input_evidence.json')
    receipt = read_json(receipt_ref)
    isolation_ref = reference(recorded_case/'isolation_result.json')
    isolation = read_json(isolation_ref)
    original_case = read_json(reference(recorded_case/'case_input.json'))
    if (not isolation['passed'] or receipt['original_bag'] != case['bag_ref']
            or not receipt['bag_sha256_verified'] or original_case.get('case') != case):
        raise ValueError('cached extraction does not bind the accepted closed recording')
    definitions = read_json(receipt['message_definitions'])
    events_path = checked_path(receipt['events'])
    goals, results, duplicates = {}, {}, []
    counts = Counter()
    with gzip.open(events_path,'rt',encoding='utf8') as stream:
        for line in stream:
            event = json.loads(line)
            if event['topic'] not in classes:
                continue
            cls = classes[event['topic']]
            definition = definitions[event['type']+':'+event['md5sum']]
            if cls._type != event['type'] or cls._md5sum != event['md5sum'] or cls._full_text != definition['definition']:
                raise ValueError('MoveGroup retained message definition differs')
            raw = base64.b64decode(event['payload_base64'],validate=True)
            if hashlib.sha256(raw).hexdigest() != event['payload_sha256']:
                raise ValueError('recorded payload digest differs')
            msg = cls().deserialize(raw)
            if msg.header.stamp.to_nsec() != event['header_stamp_ns']:
                raise ValueError('retained header timestamp differs')
            goal = msg.goal_id if event['topic'].endswith('/goal') else msg.status.goal_id
            identity = (goal.id, goal.stamp.to_nsec())
            if not goal.id or identity[1] <= 0:
                raise ValueError('missing actual MoveGroup GoalID')
            row = dict(event, bytes=raw, message=msg)
            target = goals if event['topic'].endswith('/goal') else results
            if identity in target:
                duplicates.append(dict(goal_id=identity[0],stamp_ns=identity[1],topic=event['topic']))
            else:
                target[identity] = row
            counts[event['topic']] += 1
    if counts != Counter({t:receipt['topics'].get(t,0) for t in classes}):
        raise ValueError('extraction inventory differs')
    pairs = [dict(identity=identity,goal=row,result=results[identity])
             for identity,row in sorted(goals.items(),key=lambda item:item[1]['bag_receive_ns'])
             if identity in results]
    issues = dict(duplicate_identities=duplicates,
        goals_without_result=[list(i) for i in goals if i not in results],
        results_without_goal=[list(i) for i in results if i not in goals])
    return pairs, issues, dict(extraction_receipt=receipt_ref,extraction_isolation=isolation_ref,
        events=receipt['events'],message_definitions=receipt['message_definitions'],
        original_bag=receipt['original_bag'],bag_rehashed_this_run=False)


def percentile(values, q):
    values = sorted(values)
    return None if not values else values[round((len(values)-1)*q)]


def replay(pairs, *, seed, delay_ns):
    exchange = RecordedActionExchange(pairs)
    rng = random.Random(seed)
    rows = []
    for pair in pairs:
        raw = exchange.consume(pair['goal']['bytes'])
        jitter = rng.randrange(0,200000001) if delay_ns else 0
        rows.append(dict(goal_id=pair['identity'][0],goal_stamp_ns=pair['identity'][1],
            request_payload_sha256=pair['goal']['payload_sha256'],
            result_payload_sha256=hashlib.sha256(raw).hexdigest(),
            result_header_ns=pair['result']['header_stamp_ns'],
            original_result_receive_ns=pair['result']['bag_receive_ns'],
            delivery_ns=pair['result']['bag_receive_ns']+delay_ns+jitter,
            injected_delay_ns=delay_ns+jitter))
    if exchange.index != len(pairs):
        raise ValueError('unconsumed recorded exchanges')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--case',required=True)
    parser.add_argument('--recorded-batch',type=Path,required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated entry required')
    case = next(c for c in load_catalog(args.catalog)['cases'] if c['id']==args.case)
    verify_record(case)
    pairs, issues, binding = load_pairs(case,args.recorded_batch/args.case)
    rows = []
    for pair in pairs:
        goal, result = pair['goal'], pair['result']
        request, answer = goal['message'].goal.request, result['message'].result
        scene = goal['message'].goal.planning_options.planning_scene_diff
        roundtrip = (result['bag_receive_ns']-goal['bag_receive_ns'])/1e9
        rows.append(dict(goal_id=pair['identity'][0],goal_stamp_ns=pair['identity'][1],
            request_receive_ns=goal['bag_receive_ns'],result_receive_ns=result['bag_receive_ns'],
            request_header_ns=goal['header_stamp_ns'],result_header_ns=result['header_stamp_ns'],
            current_attempt=pair['identity'][1]>=case['record_minimum_stamp_ns'],
            request_payload_sha256=goal['payload_sha256'],result_payload_sha256=result['payload_sha256'],
            motion_plan_request_sha256=hashlib.sha256(message_bytes(request)).hexdigest(),
            allowed_planning_time_sec=request.allowed_planning_time,
            reported_planning_time_sec=answer.planning_time,recorded_roundtrip_sec=roundtrip,
            residual_roundtrip_minus_reported_planning_sec=roundtrip-answer.planning_time,
            residual_is_not_a_network_latency_measurement=True,
            action_status=result['message'].status.status,error_code=answer.error_code.val,
            plan_only=goal['message'].goal.planning_options.plan_only,
            planned_trajectory_points=len(answer.planned_trajectory.joint_trajectory.points),
            requested_scene_is_diff=scene.is_diff,
            requested_scene_object_count=len(scene.world.collision_objects),
            requested_octomap_bytes=len(scene.world.octomap.octomap.data),
            complete_scene_recovered=False))
    baseline = [replay(pairs,seed=20261104,delay_ns=0) for _ in range(2)]
    delayed = [replay(pairs,seed=20261104,delay_ns=5000000000) for _ in range(2)]
    negative = {}
    if pairs:
        changed = type(pairs[0]['goal']['message'])().deserialize(pairs[0]['goal']['bytes'])
        changed.goal.request.allowed_planning_time += .125
        try:
            RecordedActionExchange(pairs).consume(message_bytes(changed))
        except UnrecordedRequest as exc:
            negative['changed_request_rejected'] = str(exc)
        try:
            RecordedActionExchange(pairs).service('/compute_ik')
        except UnrecordedRequest as exc:
            negative['unrecorded_service_rejected'] = str(exc)
    exact = not any(issues.values())
    deterministic = baseline[0] == baseline[1] and delayed[0] == delayed[1]
    preserved = all(a['result_header_ns']==b['result_header_ns'] and
        a['result_payload_sha256']==b['result_payload_sha256'] and
        a['original_result_receive_ns']==b['original_result_receive_ns'] and
        b['delivery_ns']-a['delivery_ns']==b['injected_delay_ns'] for a,b in zip(baseline[0],delayed[0]))
    passed = bool(pairs and exact and deterministic and preserved and len(negative)==2
                  and all(r['recorded_roundtrip_sec']>=0 for r in rows))
    current = [r for r in rows if r['current_attempt']]
    result = dict(schema=1,kind='recorded_movegroup_transport_replay',
        replay_acceptance_passed=passed,case_id=args.case,record_id=case['record_id'],
        input_binding=binding,matched_pairs=len(pairs),current_attempt_pairs=len(current),
        pairing_issues=issues,deterministic=deterministic,timestamps_and_payloads_preserved=preserved,
        baseline_sha256=digest(baseline[0]),delay_sha256=digest(delayed[0]),seed=20261104,
        negative_checks=negative,exchanges=rows,
        current_attempt_error_counts=dict(Counter(str(r['error_code']) for r in current)),
        current_attempt_roundtrip_sec={k:percentile([r['recorded_roundtrip_sec'] for r in current],q)
            for k,q in (('p50',.5),('p95',.95),('maximum',1.))},
        complete_planning_scene=False,ik_service_transcripts_available=False,
        moveit_solver_executed=False,recorded_peer_transport_only=True,
        full_observation_decision_reexecuted=False,task_state_machine_executed=False,
        mujoco_mj_step_executed=False,actual_grasp_success=False)
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    write_new(output/'action_replay.json',dict(baseline=baseline[0],delay=delayed[0]))
    write_new(output/'case_result.json',result)
    print(json.dumps({key:result[key] for key in ('case_id','replay_acceptance_passed',
        'matched_pairs','current_attempt_pairs','pairing_issues','current_attempt_error_counts',
        'current_attempt_roundtrip_sec')},ensure_ascii=False))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
