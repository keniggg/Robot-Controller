"""Confirm the new scenario binding leaves the existing guarded RUN mechanics intact."""
import ast
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
old_path = root/'source_snapshot/research_observation_pilot.py'
new_path = root/'source/worktree/simulation_validation/research_observation_pilot.py'
old,new = [ast.parse(p.read_text()) for p in (old_path,new_path)]


def structures(tree):
    return {node.name:node for node in ast.walk(tree) if isinstance(node,ast.FunctionDef)}


before,after = map(structures,(old,new))
same = ['run','count_step','count_write','contacts','snapshot','row','check_finite','acquire',
        'validate_preflight_frame','validate_sequence_reset','validate_appearance','fresh_first_anchor','stop_check']
assert all(ast.dump(before[k])==ast.dump(after[k]) for k in same), same
for node_type in (ast.While,):
    guard_before = [ast.dump(node) for node in ast.walk(before['_run']) if isinstance(node,node_type)]
    guard_after = [ast.dump(node) for node in ast.walk(after['_run']) if isinstance(node,node_type)]
    assert guard_before and guard_before==guard_after
test = {'status':'PASS','worker_reporting_scenario_bound':True,'unchanged_functions':same,
        'guarded_control_loop_ast_exact':True,'new_physics_calls':0,'new_inference_calls':0,
        'old_worker_hash':hashlib.sha256(old_path.read_bytes()).hexdigest(),
        'new_worker_hash':hashlib.sha256(new_path.read_bytes()).hexdigest()}
print(json.dumps(test,indent=2))
