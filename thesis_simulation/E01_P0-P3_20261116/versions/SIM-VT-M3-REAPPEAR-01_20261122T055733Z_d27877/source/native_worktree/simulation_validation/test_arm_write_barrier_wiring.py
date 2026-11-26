"""Explicit ARM barrier wiring with Mock owners; no graph, devices or physics."""
import argparse
import ast
import sys
from types import SimpleNamespace as NS

import pytest

from . import a_physics_run, a_physics_worker, production_sensor_graph
from . import test_contact_baseline_wiring as wiring


KEY = 'arm_write_barrier_candidate'
FLAG = '--arm-write-barrier-candidate'


def mentions(node, value=KEY):
    return any(isinstance(part, ast.Constant) and part.value == value
               for part in ast.walk(node))


def evaluate(value, **scope):
    statement = ast.Assign(targets=[ast.Name(id='value', ctx=ast.Store())], value=value)
    return wiring.execute_statement(statement, **scope)['value']


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
@pytest.mark.parametrize('enabled', [False, True])
def test_real_cli_defaults_off_and_only_explicit_flag_enables(module, enabled, monkeypatch):
    parse = argparse.ArgumentParser.parse_args
    captured = []

    class ParsedBeforeAnyStartup(Exception):
        pass

    def stop(parser, *args, **kwargs):
        captured.append(parse(parser, *args, **kwargs))
        raise ParsedBeforeAnyStartup

    monkeypatch.setattr(argparse.ArgumentParser, 'parse_args', stop)
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+([FLAG] if enabled else []))
    with pytest.raises(ParsedBeforeAnyStartup):
        module.main()
    assert getattr(captured[0], KEY) is enabled


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
def test_cli_rejects_unqualified_opt_in_before_reading_any_missing_input(module, monkeypatch):
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+[FLAG])
    with pytest.raises(ValueError, match='(?i)arm.*barrier'):
        module.main()


def test_graph_rejects_unqualified_candidate_before_ros_or_model_start():
    with pytest.raises(ValueError, match='(?i)arm.*barrier'):
        production_sensor_graph.ProductionSensorGraph(None, None, None, None, None,
            arm_write_barrier_candidate=True)


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
@pytest.mark.parametrize('enabled,qualified,execution,clock,passes', [
    (False, False, False, 'wall', True),
    (None, False, False, 'wall', True),  # Legacy Namespace lacks the new field.
    (True, True, True, 'physics', True),
    (True, False, True, 'physics', False),
    (True, True, False, 'physics', False),
    (True, True, True, 'wall', False),
    (1, True, True, 'physics', False),
])
def test_actual_scope_call_keeps_qualified_physical_virtual_boundary(
        module, enabled, qualified, execution, clock, passes):
    from .arm_write_barrier_candidate import validate_scope
    call = next(n for n in ast.walk(wiring.tree(module)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'validate_arm_write_barrier')
    args = NS(closure_phase_qualification='proof' if qualified else None,
              virtual_execution=execution, task_clock=clock)
    if enabled is not None:
        setattr(args, KEY, enabled)
    statement = ast.Expr(value=call)
    values = dict(args=args, validate_arm_write_barrier=validate_scope)
    if passes:
        wiring.execute_statement(statement, **values)
    else:
        with pytest.raises(ValueError):
            wiring.execute_statement(statement, **values)


@pytest.mark.parametrize('enabled', [None, False, True])
def test_launcher_forwards_explicit_choice_and_accepts_old_namespace(enabled):
    block = next(n for n in ast.walk(wiring.tree(a_physics_run)) if isinstance(n, ast.If)
        and mentions(n.test) and mentions(n, FLAG))
    args = NS() if enabled is None else NS(**{KEY: enabled})
    result = wiring.execute_statement(block, args=args, command=[])
    assert result['command'] == ([FLAG] if enabled else [])


@pytest.mark.parametrize('prior,current', [
    (None, None), (None, False), (False, None), (True, True),
    (None, True), (False, True), (True, False), (True, None),
])
def test_batch_cannot_silently_enable_or_drop_candidate(prior, current):
    block = next(n for n in ast.walk(wiring.tree(a_physics_run)) if isinstance(n, ast.If)
        and mentions(n.test) and any(isinstance(p, ast.Raise) for p in n.body))
    old = {} if prior is None else {KEY: prior}
    args = NS() if current is None else NS(**{KEY: current})
    if bool(prior) == bool(current):
        wiring.execute_statement(block, prior=old, args=args)
    else:
        with pytest.raises(ValueError, match='batch must retain '+KEY):
            wiring.execute_statement(block, prior=old, args=args)


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
@pytest.mark.parametrize('enabled', [None, False, True])
def test_run_and_worker_criteria_record_effective_choice(module, enabled):
    calls = [n for n in ast.walk(wiring.tree(module)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'dict'
        and any(k.arg == KEY for k in n.keywords)]
    assert len(calls) == 1
    value = next(k.value for k in calls[0].keywords if k.arg == KEY)
    args = NS() if enabled is None else NS(**{KEY: enabled})
    assert evaluate(value, args=args) is bool(enabled)


@pytest.mark.parametrize('enabled', [None, False, True])
def test_worker_forwards_effective_choice_through_existing_graph_process_options(enabled):
    call = next(n for n in ast.walk(wiring.tree(a_physics_worker)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'GraphProcess')
    value = next(k.value for k in call.keywords if k.arg == KEY)
    args = NS() if enabled is None else NS(**{KEY: enabled})
    assert evaluate(value, args=args) is bool(enabled)


@pytest.mark.parametrize('enabled', [False, True])
def test_graph_forwards_flag_to_actual_virtual_execution_constructor(enabled):
    call = next(n for n in ast.walk(wiring.tree(production_sensor_graph)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'VirtualExecution')
    value = next(k.value for k in call.keywords if k.arg == KEY)
    assert evaluate(value, **{KEY: enabled}) is enabled


@pytest.mark.parametrize('enabled', [False, True])
def test_graph_installs_after_existing_prepare_wrappers_and_restores_first(tmp_path, monkeypatch, enabled):
    from . import arm_write_barrier_candidate as candidate
    calls, restored = [], []
    gateway, execution = object(), object()

    def install(node, executor, output, **scope):
        calls.append((node, executor, output, scope))
        return lambda: restored.append('arm')

    monkeypatch.setattr(candidate, 'install', install)
    graph = NS(output=tmp_path, nodes={'gateway': gateway}, execution=execution,
               arm_write_barrier_restore=None)
    syntax = wiring.tree(production_sensor_graph)
    constructor = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == '__init__')
    block = next(n for n in ast.walk(constructor) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Name) and n.test.id == KEY)
    wiring.execute_statement(block, self=graph, arm_write_barrier_candidate=enabled,
        closure_phase_qualification='proof', virtual_execution=True, task_clock_mode='physics')
    assert calls == ([(gateway, execution, tmp_path/KEY,
        dict(enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics'))]
        if enabled else [])
    prior = next(n for n in ast.walk(constructor) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Name) and n.test.id == 'post_commit_stationary_candidate')
    assert prior.end_lineno < block.lineno
    close = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == 'close')
    restore = next(n for n in ast.walk(close) if isinstance(n, ast.If)
        and mentions(n.test, 'arm_write_barrier_restore'))
    old_restore = next(n for n in ast.walk(close) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Attribute) and n.test.attr == 'post_commit_stationary_restore')
    assert restore.lineno < old_restore.lineno
    enclosing = next(n for n in ast.walk(close) if isinstance(n, ast.Try) and restore in n.finalbody)
    assert any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
        and n.func.attr == 'close' and isinstance(n.func.value, ast.Attribute)
        and n.func.value.attr == 'bus' for s in enclosing.body for n in ast.walk(s))
    wiring.execute_statement(restore, self=graph)
    assert restored == (['arm'] if enabled else [])
    wiring.execute_statement(restore, self=NS())  # Old graph fixture lacks candidate fields.


def test_graph_defaults_off_and_status_supports_old_instance():
    syntax = wiring.tree(production_sensor_graph)
    constructor = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == '__init__')
    defaults = dict(zip([arg.arg for arg in constructor.args.args][-len(constructor.args.defaults):],
                        constructor.args.defaults))
    assert isinstance(defaults[KEY], ast.Constant) and defaults[KEY].value is False
    status = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == 'status')
    call = next(n for n in ast.walk(status) if isinstance(n, ast.Call)
        and any(k.arg == KEY for k in n.keywords))
    value = next(k.value for k in call.keywords if k.arg == KEY)
    assert evaluate(value, self=NS()) is False
    assert evaluate(value, self=NS(**{KEY: True})) is True

