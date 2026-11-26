"""Actual opt-in CLI and graph wiring; no graph, service or physics starts."""
import argparse
import ast
import sys
from types import SimpleNamespace as NS

import pytest

from . import a_physics_run, a_physics_worker, production_sensor_graph
from . import test_contact_baseline_wiring as wiring


KEY = 'contact_linear_tolerance_candidate'
FLAG = '--contact-linear-tolerance-candidate'


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
@pytest.mark.parametrize('enabled', [False, True])
def test_real_cli_candidate_default_and_explicit_choice(module, enabled, monkeypatch):
    parse = argparse.ArgumentParser.parse_args
    captured = []
    class ParsedWithoutStarting(Exception): pass
    def stop_after_parse(parser, *args, **kwargs):
        captured.append(parse(parser, *args, **kwargs))
        raise ParsedWithoutStarting
    monkeypatch.setattr(argparse.ArgumentParser, 'parse_args', stop_after_parse)
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+([FLAG] if enabled else []))
    with pytest.raises(ParsedWithoutStarting): module.main()
    assert getattr(captured[0], KEY) is enabled


@pytest.mark.parametrize('module', [a_physics_run, a_physics_worker])
def test_cli_rejects_unqualified_flag_before_missing_inputs(module, monkeypatch):
    monkeypatch.setattr(sys, 'argv', wiring.argv(module)+[FLAG])
    with pytest.raises(ValueError, match='contact tolerance candidate'): module.main()


def test_graph_rejects_unqualified_flag_before_ros_import_or_model_read():
    with pytest.raises(ValueError, match='contact tolerance candidate'):
        production_sensor_graph.ProductionSensorGraph(None, None, None, None, None,
            contact_linear_tolerance_candidate=True)


@pytest.mark.parametrize('enabled', [False, True])
def test_launcher_forwards_only_explicit_candidate_choice(enabled):
    guard = next(n for n in ast.walk(wiring.tree(a_physics_run)) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Attribute) and n.test.attr == KEY)
    result = wiring.execute_statement(guard, args=NS(**{KEY: enabled}), command=[])
    assert result['command'] == ([FLAG] if enabled else [])


@pytest.mark.parametrize('prior,current', [(False, True), (True, False), (None, True), (None, False), (True, True)])
def test_existing_batch_cannot_silently_change_candidate(prior, current):
    loop = next(n for n in ast.walk(wiring.tree(a_physics_run)) if isinstance(n, ast.For)
        and isinstance(n.iter, ast.Tuple) and any(isinstance(v, ast.Constant) and v.value == KEY for v in n.iter.elts))
    keys = [v.value for v in loop.iter.elts]
    previous = {k: False for k in keys if k != KEY}
    if prior is not None: previous[KEY] = prior
    args = NS(**{k: current if k == KEY else False for k in keys})
    if bool(prior) != current:
        with pytest.raises(ValueError, match='batch must retain '+KEY):
            wiring.execute_statement(loop, prior=previous, args=args)
    else:
        wiring.execute_statement(loop, prior=previous, args=args)


@pytest.mark.parametrize('enabled', [False, True])
def test_worker_forwards_choice_to_actual_graph_process(enabled):
    graph_call = next(n for n in ast.walk(wiring.tree(a_physics_worker)) if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Name) and n.func.id == 'GraphProcess')
    keyword = next(k for k in graph_call.keywords if k.arg == KEY)
    statement = ast.Assign(targets=[ast.Name(id='forwarded', ctx=ast.Store())], value=keyword.value)
    result = wiring.execute_statement(statement, args=NS(**{KEY: enabled}))
    assert result['forwarded'] is enabled


@pytest.mark.parametrize('enabled', [False, True])
def test_graph_installer_has_no_node_argument_and_restores_after_bus_shutdown(tmp_path, monkeypatch, enabled):
    from . import contact_linear_tolerance_candidate as candidate
    calls, restored = [], []
    def install(output, **scope):
        calls.append((output, scope))
        return lambda: restored.append(output)
    monkeypatch.setattr(candidate, 'install', install)
    graph = NS(output=tmp_path, contact_linear_tolerance_restore=None)
    syntax = wiring.tree(production_sensor_graph)
    constructor = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == '__init__')
    block = next(n for n in ast.walk(constructor) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Name) and n.test.id == KEY)
    wiring.execute_statement(block, self=graph, contact_linear_tolerance_candidate=enabled,
        closure_phase_qualification='explicit-proof', virtual_execution=True, task_clock_mode='physics')
    if not enabled:
        assert not calls and graph.contact_linear_tolerance_restore is None
        return
    assert calls == [(tmp_path/KEY, dict(enabled=True, qualified_phase=True,
        virtual_execution=True, task_clock='physics'))]
    node_loop = next(n for n in ast.walk(constructor) if isinstance(n, ast.For)
        and isinstance(n.iter, ast.Name) and n.iter.id == 'SOURCES')
    closure = next(n for n in ast.walk(constructor) if isinstance(n, ast.ImportFrom)
        and n.module == 'closure_phase_adapter')
    assert node_loop.end_lineno < block.lineno < closure.lineno
    close = next(n for n in ast.walk(syntax) if isinstance(n, ast.FunctionDef) and n.name == 'close')
    restore = next(n for n in ast.walk(close) if isinstance(n, ast.If)
        and isinstance(n.test, ast.Attribute) and n.test.attr == 'contact_linear_tolerance_restore')
    shutdown = next(n for n in ast.walk(close) if isinstance(n, ast.Try) and restore in n.finalbody)
    assert any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'close'
        and isinstance(n.func.value, ast.Attribute) and n.func.value.attr == 'bus'
        for statement in shutdown.body for n in ast.walk(statement))
    wiring.execute_statement(restore, self=graph)
    assert restored == [tmp_path/KEY]
