"""Verify the pure APPEARANCE worker predicates without loading its engine."""
import ast
from pathlib import Path

path = Path(__file__).resolve().parents[1] / 'source/worktree/simulation_validation/research_observation_pilot.py'
worker = ast.parse(path.read_text(encoding='utf-8'))
constraints = {'STEP', 'START_TIME', 'CAMERA', 'APPEARANCE_REFERENCE'}
helpers = {'validate_appearance', 'fresh_first_anchor'}
ns = {}


def need(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def refusal(fn, expected):
    try:
        fn()
    except RuntimeError as error:
        assert str(error) == expected
    else:
        raise AssertionError(f'missing refusal: {expected}')


ns['need'] = need
nodes = [node for node in worker.body if
         isinstance(node, ast.Assign) and node.targets[0].id in constraints or
         isinstance(node, ast.FunctionDef) and node.name in helpers]
exec(compile(ast.Module(body=nodes, type_ignores=[]),str(path),'exec'),ns)
run_id = 'formal_gate_test'
reset = {'reset_monotonic_ns': 1, 'preflight_frame_uid': f'{run_id}:PREFLIGHT:-1'}
timing = ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns','inference_complete_ns',
          'published_ns','received_ns','used_ns','processing_completed_ns')
row = dict(run_id=run_id,sequence_phase='RUN',formal_run_exposure=True,frame_id=0,
           frame_uid=f'{run_id}:RUN:0',phase='initial_observe',camera_id=ns['CAMERA'],camera_numeric_id=0,
           source_step=ns['STEP'],delivery_step=ns['STEP'],source_time_s=ns['START_TIME'],delivery_time_s=ns['START_TIME'],
           consumer_completed=True,detection_scheduled=True,frame_dropped=False,detection_status='qualified_anchor',
           accepted_detector_anchor=True,prediction_valid=True,**dict(zip(timing,range(2,11))))
anchor = ns['fresh_first_anchor']
assert anchor(row,reset,run_id,0) is True
for status in ('no_detection','accepted_mask_quality_failed'):
    rejected = {**row,'detection_status':status,'accepted_detector_anchor':False,'prediction_valid':False}
    assert anchor(rejected,reset,run_id,0) is False
for changes in ({'sequence_phase':'PREFLIGHT'}, {'frame_uid':reset['preflight_frame_uid']}, {'source_step':227},
                {'consumer_completed':False}, {'detection_scheduled':False}):
    refusal(lambda:anchor({**row,**changes},reset,run_id,0),'APPEARANCE_FORMAL_FIRST_FRAME_IDENTITY')
refusal(lambda:anchor({**row,'received_ns':2},reset,run_id,0),'APPEARANCE_FORMAL_FIRST_FRAME_CLOCK')
config_sha, model_sha, renderer_sha, condition = 'conf','model','renderer','B'
reference = dict(config_sha256=config_sha,condition_id=condition,physical_model_sha256=model_sha,
                 visual_model_source_sha256=model_sha,renderer_sha256=renderer_sha,scene_worktop_rgba=[0,0,0,1])
verify = ns['validate_appearance']
verify({'appearance':reference},config_sha,model_sha,renderer_sha,condition)
for changes in ({'scene_worktop_rgba':[0,0,0,0.35]}, {'physical_model_sha256':'other'},{'config_sha256':'other'}):
    refusal(lambda:verify({'appearance':{**reference,**changes}},config_sha,model_sha,renderer_sha,condition),
            'APPEARANCE_FRAME_NOT_BOUND_TO_REFERENCE')
run = next(node for node in worker.body if isinstance(node,ast.FunctionDef) and node.name=="_run")
by_call = {}
for node in ast.walk(run):
    if isinstance(node,ast.Call) and isinstance(node.func,ast.Name):
        by_call.setdefault(node.func.id,[]).append(node.lineno)
assert max(by_call['fresh_first_anchor']) < min(by_call['write_reference']) < min(by_call['step_engine'])
print('PASS pure first formal anchor, frame identity, clocks, appearance and source order')
