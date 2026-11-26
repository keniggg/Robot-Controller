"""Quiesce opt-in scope and lifecycle wiring; no ROS, services or physics."""
import argparse
import ast
import sys
from types import SimpleNamespace as NS

import pytest

from . import a_physics_run, a_physics_worker, production_sensor_graph
from . import test_contact_baseline_wiring as wiring


KEY = 'quiesce_idle_drain_candidate'
FLAG = '--quiesce-idle-drain-candidate'
RESTORE = 'quiesce_idle_drain_restore'


def mentions(node, value=KEY):
    return any(isinstance(part, ast.Constant) and part.value == value
               for part in ast.walk(node))


def evaluate(value, **scope):
    statement = ast.Assign(targets=[ast.Name(id='value', ctx=ast.Store())], value=value)
    return wiring.execute_statement(statement, **scope)['value']


def function(syntax, name):
    return next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == name)


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
@pytest.mark.parametrize('enabled', [False, True])
def test_real_cli_defaults_off_and_only_explicit_flag_enables(module, enabled, monkeypatch):
    parse = argparse.ArgumentParser.parse_args
    captured = []

    class ParsedBeforeStartup(Exception):
        pass

    def stop(parser, *args, **kwargs):
        captured.append(parse(parser, *args, **kwargs))
        raise ParsedBeforeStartup

    monkeypatch.setattr(argparse.ArgumentParser, 'parse_args', stop)
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+([FLAG] if enabled else []))
    with pytest.raises(ParsedBeforeStartup):
        module.main()
    assert getattr(captured[0], KEY) is enabled


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
def test_unqualified_cli_rejects_before_missing_input_is_read(module, monkeypatch):
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+[FLAG])
    with pytest.raises(ValueError, match='(?i)quiesce'):
        module.main()


def test_graph_rejects_unqualified_before_ros_or_model_start():
    with pytest.raises(ValueError, match='(?i)quiesce'):
        production_sensor_graph.ProductionSensorGraph(None, None, None, None, None,
            quiesce_idle_drain_candidate=True)


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker, production_sensor_graph])
@pytest.mark.parametrize('enabled,qualified,execution,clock,passes', [
    (False, False, False, 'wall', True),
    (True, True, True, 'physics', True),
    (True, False, True, 'physics', False),
    (True, True, False, 'physics', False),
    (True, True, True, 'wall', False),
    (1, True, True, 'physics', False),
])
def test_actual_scope_call_requires_qualified_virtual_physical_clock(
        module, enabled, qualified, execution, clock, passes):
    from .quiesce_idle_drain_candidate import validate_scope
    call = next(n for n in ast.walk(wiring.tree(module)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'validate_quiesce_idle_drain')
    qualification = 'proof' if qualified else None
    scope = dict(validate_quiesce_idle_drain=validate_scope)
    if module is production_sensor_graph:
        scope.update(quiesce_idle_drain_candidate=enabled,
            closure_phase_qualification=qualification,
            virtual_execution=execution, task_clock_mode=clock)
    else:
        scope['args'] = NS(**{KEY: enabled}, closure_phase_qualification=qualification,
            virtual_execution=execution, task_clock=clock)
    if passes:
        wiring.execute_statement(ast.Expr(value=call), **scope)
    else:
        with pytest.raises(ValueError):
            wiring.execute_statement(ast.Expr(value=call), **scope)


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
def test_scope_and_configuration_support_old_namespace(module):
    from .quiesce_idle_drain_candidate import validate_scope
    syntax = wiring.tree(module)
    call = next(n for n in ast.walk(syntax) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'validate_quiesce_idle_drain')
    wiring.execute_statement(ast.Expr(value=call), validate_quiesce_idle_drain=validate_scope,
        args=NS(closure_phase_qualification=None, virtual_execution=False, task_clock='wall'))
    configs = [n for n in ast.walk(syntax) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'dict'
        and any(k.arg == KEY for k in n.keywords)]
    assert len(configs) == 1
    value = next(k.value for k in configs[0].keywords if k.arg == KEY)
    for args, expected in [(NS(), False), (NS(**{KEY: False}), False), (NS(**{KEY: True}), True)]:
        assert evaluate(value, args=args) is expected


@pytest.mark.parametrize('enabled', [None, False, True])
def test_launcher_argv_and_worker_graph_options_keep_explicit_choice(enabled):
    args = NS() if enabled is None else NS(**{KEY: enabled})
    block = next(n for n in ast.walk(wiring.tree(a_physics_run)) if isinstance(n, ast.If)
        and mentions(n.test) and mentions(n, FLAG))
    result = wiring.execute_statement(block, args=args, command=[])
    assert result['command'] == ([FLAG] if enabled else [])
    call = next(n for n in ast.walk(wiring.tree(a_physics_worker)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'GraphProcess')
    assert evaluate(next(k.value for k in call.keywords if k.arg == KEY), args=args) is bool(enabled)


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


@pytest.mark.parametrize('enabled', [False, True])
def test_graph_install_wraps_after_arm_and_does_not_change_execution_constructor(tmp_path, monkeypatch, enabled):
    from . import quiesce_idle_drain_candidate as candidate
    calls, restored = [], []
    gateway = object()

    def install(node, output, **scope):
        calls.append((node, output, scope))
        return lambda: restored.append('quiesce')

    monkeypatch.setattr(candidate, 'install', install)
    graph = NS(output=tmp_path, nodes={'gateway': gateway}, quiesce_idle_drain_restore=None)
    syntax = wiring.tree(production_sensor_graph)
    constructor = function(syntax, '__init__')
    block = next(n for n in ast.walk(constructor) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Name) and n.test.id == KEY)
    wiring.execute_statement(block, self=graph, quiesce_idle_drain_candidate=enabled,
        closure_phase_qualification='proof', virtual_execution=True, task_clock_mode='physics')
    assert calls == ([(gateway, tmp_path/KEY,
        dict(enabled=True, qualified_phase=True, virtual_execution=True, task_clock='physics'))]
        if enabled else [])
    arm = next(n for n in ast.walk(constructor) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Name) and n.test.id == 'arm_write_barrier_candidate')
    assert arm.end_lineno < block.lineno
    execution = next(n for n in ast.walk(constructor) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'VirtualExecution')
    assert KEY not in {k.arg for k in execution.keywords}
    restore = next(n for n in ast.walk(function(syntax, 'close')) if isinstance(n, ast.If)
        and mentions(n.test, RESTORE))
    wiring.execute_statement(restore, self=graph)
    assert restored == (['quiesce'] if enabled else [])


@pytest.mark.parametrize('bus_fails', [False, True])
def test_close_restores_outer_quiesce_before_arm_even_when_bus_close_fails(bus_fails):
    close = function(wiring.tree(production_sensor_graph), 'close')
    quiesce = next(n for n in ast.walk(close) if isinstance(n, ast.If) and mentions(n.test, RESTORE))
    arm = next(n for n in ast.walk(close) if isinstance(n, ast.If)
        and mentions(n.test, 'arm_write_barrier_restore'))
    owner = next(n for n in ast.walk(close) if isinstance(n, ast.Try) and quiesce in n.finalbody)
    assert arm in owner.finalbody and owner.finalbody.index(quiesce) < owner.finalbody.index(arm)
    assert any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
        and n.func.attr == 'close' and isinstance(n.func.value, ast.Attribute)
        and n.func.value.attr == 'bus' for s in owner.body for n in ast.walk(s))
    calls = []

    def bus_close(**kwargs):
        assert kwargs == {'restore': False}
        calls.append('bus')
        if bus_fails:
            raise RuntimeError('original bus close failed')

    graph = NS(bus=NS(close=bus_close),
        quiesce_idle_drain_restore=lambda: calls.append('quiesce'),
        arm_write_barrier_restore=lambda: calls.append('arm'))
    # Execute the actual bus close and two actual restoration statements only.
    statement = ast.Try(body=owner.body, handlers=owner.handlers, orelse=owner.orelse,
                        finalbody=[quiesce, arm])
    if bus_fails:
        with pytest.raises(RuntimeError, match='original bus close failed'):
            wiring.execute_statement(statement, self=graph)
    else:
        wiring.execute_statement(statement, self=graph)
    assert calls == ['bus', 'quiesce', 'arm']
    wiring.execute_statement(quiesce, self=NS())  # Legacy graph has no new restore field.


def test_graph_constructor_record_and_status_keep_default_off():
    syntax = wiring.tree(production_sensor_graph)
    constructor = function(syntax, '__init__')
    defaults = dict(zip([arg.arg for arg in constructor.args.args][-len(constructor.args.defaults):],
                        constructor.args.defaults))
    assert isinstance(defaults[KEY], ast.Constant) and defaults[KEY].value is False
    config = next(n for n in ast.walk(constructor) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'dict'
        and any(k.arg == KEY for k in n.keywords))
    recorded = next(k.value for k in config.keywords if k.arg == KEY)
    for enabled in (False, True):
        assert evaluate(recorded, **{KEY: enabled}) is enabled
    status = next(n for n in ast.walk(function(syntax, 'status')) if isinstance(n, ast.Call)
        and any(k.arg == KEY for k in n.keywords))
    value = next(k.value for k in status.keywords if k.arg == KEY)
    assert evaluate(value, self=NS()) is False
    assert evaluate(value, self=NS(**{KEY: True})) is True
