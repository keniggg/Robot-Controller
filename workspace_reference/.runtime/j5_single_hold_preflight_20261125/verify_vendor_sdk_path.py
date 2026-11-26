"""Replay two official SDK methods with fake transport and a deterministic clock."""
import ast
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
from typing import List, Optional, Union
import sys


def load_methods(source):
    tree = ast.parse(source, filename='official_synria_robot_api.py')
    methods = {'set_robot_state', '_wait_for_joint_target'}
    functions = [member for definition in tree.body if isinstance(definition, ast.ClassDef)
                 for member in definition.body if isinstance(member, ast.FunctionDef)
                 and member.name in methods]
    if len(functions) != len(methods) or {member.name for member in functions} != methods:
        raise ValueError('official SDK methods could not be identified uniquely')
    return compile(ast.Module(body=functions, type_ignores=[]), 'official_synria_robot_api.py', 'exec')


def fake_attempt(methods, write_success, poll_answers):
    events = []
    seconds = 0.0
    answers = iter(poll_answers)

    def clock():
        nonlocal seconds
        seconds += .025
        return seconds

    def write_position(**kwargs):
        events.append('position_write')
        return write_success

    def read_state(kind):
        events.append(kind + '_read')
        return next(answers, None)

    def discard_message(*args, **kwargs):
        return None

    namespace = dict(
        np=SimpleNamespace(ndarray=list), Optional=Optional, Union=Union, List=List,
        time=SimpleNamespace(time=clock),
        logger=SimpleNamespace(error=discard_message, warning=discard_message, debug=discard_message),
    )
    exec(methods, namespace)
    device = SimpleNamespace(
        servo_driver=SimpleNamespace(set_joint_and_gripper=write_position),
        get_robot_state=read_state,
    )
    device._wait_for_joint_target = lambda **kwargs: namespace['_wait_for_joint_target'](device, **kwargs)
    result = namespace['set_robot_state'](
        device, target_joints=[.2] * 6, gripper_value=None, joint_format='rad',
        speed_deg_s=10, tolerance=.01, timeout=.125, wait_for_completion=True)
    return dict(result=result, events=events)


def verify(source):
    methods = load_methods(source)
    arrived = fake_attempt(methods, True, [[.3] * 6, [.3] * 6, [.2] * 6])
    assert arrived == dict(result=True, events=['position_write'] + ['joint_read'] * 3)
    expired = fake_attempt(methods, True, [[.3] * 6] * 10)
    assert expired['result'] is False
    assert expired['events'][0] == 'position_write'
    assert all(event == 'joint_read' for event in expired['events'][1:])
    failed = fake_attempt(methods, False, [])
    assert failed == dict(result=False, events=['position_write'])
    return dict(arrived=arrived, timed_out=expired, write_failed=failed)


if __name__ == '__main__':
    source = Path(sys.argv[1]).read_bytes()
    blob_digest = hashlib.sha1(('blob %d' % len(source)).encode() + b'\0' + source).hexdigest()
    assert blob_digest == '6b4982ec1fedc72a468d850aa369964101cc741c', 'official SDK blob identity differs'
    report = dict(
        sdk_ref='v6.1.0', sdk_git_blob_sha1=blob_digest, source_sha256=hashlib.sha256(source).hexdigest(),
        input_kind='synthetic position feedback and fake transport',
        device_access=False, firmware_hold_tested=False, cases=verify(source),
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
