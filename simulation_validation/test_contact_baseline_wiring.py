"""CLI and isolated graph wiring only; no model, sensor, task or physics starts."""
import argparse
import ast
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

from . import a_physics_run, a_physics_worker, production_sensor_graph


KEY='contact_geometry_baseline_candidate'
FLAG='--contact-geometry-baseline-candidate'


def argv(module):
    values=['entry','--static-scene','missing-scene','--static-zip','missing.zip']
    if module is a_physics_run:
        values+=['--output','missing-output','--source-manifest','missing-manifest',
            '--publication-root','missing-publication','--publication-pointer','missing-pointer']
    else:values+=['--run-id','constructed-run']
    return values


@pytest.mark.parametrize('module',[a_physics_run,a_physics_worker])
@pytest.mark.parametrize('enabled',[False,True])
def test_real_cli_defaults_off_and_requires_explicit_flag(module,enabled,monkeypatch):
    parse=argparse.ArgumentParser.parse_args;captured=[]
    class ParsedWithoutStartingAnything(Exception):pass
    def stop_after_parse(parser,*args,**kwargs):
        result=parse(parser,*args,**kwargs);captured.append(result)
        raise ParsedWithoutStartingAnything
    monkeypatch.setattr(argparse.ArgumentParser,'parse_args',stop_after_parse)
    monkeypatch.setattr(sys,'argv',argv(module)+([FLAG] if enabled else []))
    with pytest.raises(ParsedWithoutStartingAnything):module.main()
    assert getattr(captured[0],KEY) is enabled


@pytest.mark.parametrize('module',[a_physics_run,a_physics_worker])
def test_cli_rejects_unqualified_candidate_before_reading_missing_inputs(module,monkeypatch):
    monkeypatch.setattr(sys,'argv',argv(module)+[FLAG])
    with pytest.raises(ValueError):module.main()


def test_graph_rejects_unqualified_candidate_before_importing_ros_or_loading_a_model():
    with pytest.raises(ValueError):
        production_sensor_graph.ProductionSensorGraph(None,None,None,None,None,
            contact_geometry_baseline_candidate=True)


def tree(module):
    return ast.parse(Path(module.__file__).read_bytes())


def execute_statement(statement,**values):
    """Execute the actual bounded wiring statement with explicit Mock owners."""
    namespace=dict(__name__=__name__,__package__=__package__,**values)
    code=ast.fix_missing_locations(ast.Module(body=[statement],type_ignores=[]))
    exec(compile(code,'<actual isolated wiring>','exec'),namespace)
    return namespace


def named_guard(node):
    return isinstance(node,ast.If) and isinstance(node.test,ast.Name) and node.test.id==KEY


@pytest.mark.parametrize('enabled',[False,True])
def test_actual_launcher_forwarding_is_explicit_and_never_drops_the_flag(enabled):
    guard=next(n for n in ast.walk(tree(a_physics_run)) if isinstance(n,ast.If)
        and isinstance(n.test,ast.Attribute) and n.test.attr==KEY)
    result=execute_statement(guard,args=NS(**{KEY:enabled}),command=[])
    assert result['command']==([FLAG] if enabled else [])


@pytest.mark.parametrize('prior,current',[(False,True),(True,False),(None,True),(None,False),(True,True)])
def test_actual_batch_comparison_retains_the_candidate_choice(prior,current):
    loop=next(n for n in ast.walk(tree(a_physics_run)) if isinstance(n,ast.For)
        and isinstance(n.iter,ast.Tuple) and any(isinstance(v,ast.Constant) and v.value==KEY for v in n.iter.elts))
    keys=[v.value for v in loop.iter.elts];previous={k:False for k in keys if k!=KEY}
    if prior is not None:previous[KEY]=prior
    args=NS(**{k:current if k==KEY else False for k in keys})
    if bool(prior)!=current:
        with pytest.raises(ValueError,match='batch must retain '+KEY):
            execute_statement(loop,prior=previous,args=args)
    else:execute_statement(loop,prior=previous,args=args)


@pytest.mark.parametrize('enabled',[False,True])
def test_actual_graph_block_installs_only_the_gateway_instance_then_restores(tmp_path,monkeypatch,enabled):
    from . import contact_geometry_baseline_candidate as candidate
    calls=[];restored=[];gateway=object()
    def install(node,output,**scope):
        calls.append((node,output,scope))
        return lambda:restored.append(node)
    monkeypatch.setattr(candidate,'install',install)
    graph=NS(nodes={'gateway':gateway},output=tmp_path,contact_geometry_baseline_restore=None)
    syntax=tree(production_sensor_graph)
    constructor=next(n for n in ast.walk(syntax) if isinstance(n,ast.FunctionDef) and n.name=='__init__')
    block=next(n for n in ast.walk(constructor) if named_guard(n))
    execute_statement(block,self=graph,contact_geometry_baseline_candidate=enabled,
        closure_phase_qualification='explicit-proof',virtual_execution=True,task_clock_mode='physics')
    if not enabled:
        assert not calls and graph.contact_geometry_baseline_restore is None
        return
    assert calls==[(gateway,tmp_path/'contact_geometry_baseline_candidate',dict(enabled=True,
        qualified_phase=True,virtual_execution=True,task_clock='physics'))]
    # Install is after all source constructors and before the closure adapter.
    node_loop=next(n for n in ast.walk(constructor) if isinstance(n,ast.For)
        and isinstance(n.iter,ast.Name) and n.iter.id=='SOURCES')
    adapter=next(n for n in ast.walk(constructor) if isinstance(n,ast.ImportFrom)
        and n.module=='closure_phase_adapter')
    assert node_loop.end_lineno<block.lineno<adapter.lineno
    close=next(n for n in ast.walk(syntax) if isinstance(n,ast.FunctionDef) and n.name=='close')
    restore=next(n for n in ast.walk(close) if isinstance(n,ast.If)
        and isinstance(n.test,ast.Attribute) and n.test.attr=='contact_geometry_baseline_restore')
    execute_statement(restore,self=graph)
    assert restored==[gateway]
