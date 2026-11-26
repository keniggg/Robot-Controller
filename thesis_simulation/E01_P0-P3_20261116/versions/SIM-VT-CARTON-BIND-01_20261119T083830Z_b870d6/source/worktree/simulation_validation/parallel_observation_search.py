"""Explicit isolated scheduling of the original six independent directions.

One lossless capture and one original total deadline serve six persistent
sensor-only workers. Each executes the original search with only its disjoint
direction selector changed. No endpoint, path, physical or source-time gate
is replaced. This scheduling contrast is not execution authority.
"""
import ast
from concurrent.futures import ThreadPoolExecutor, as_completed
from functools import wraps
import inspect
import json
import math
import os
from pathlib import Path
import textwrap
import threading
import time

from .evidence import plain, reference, write_new
from .observation_search_capture import write_capture
from .observation_search_process import ObservationSearchProcess, compute_budget


def direction_function(function, rank):
    if type(rank) is not int or not 0 <= rank < 6:
        raise ValueError('one original direction rank in 0..5 required')
    tree=ast.parse(textwrap.dedent(inspect.getsource(function)))
    original=ast.dump(tree,include_attributes=False)
    found=[]
    for node in ast.walk(tree):
        if (isinstance(node,ast.Assign) and len(node.targets)==1
                and isinstance(node.targets[0],ast.Name) and node.targets[0].id=='directions'):
            expected=ast.parse('unique[:max_search_directions]',mode='eval').body
            if ast.dump(node.value,include_attributes=False)!=ast.dump(expected,include_attributes=False):
                raise ValueError('original bounded direction selector changed')
            found.append(node)
    if len(found)!=1:
        raise ValueError('one original bounded direction selector required')
    node=found[0]
    # Restore and compare the whole AST, rather than trusting a text match.
    prior=node.value
    node.value=ast.Subscript(value=prior,slice=ast.Slice(
        lower=ast.Constant(rank),upper=ast.Constant(rank+1)),ctx=ast.Load())
    changed=ast.fix_missing_locations(tree)
    namespace=dict(function.__globals__)
    exec(compile(changed,'<isolated-original-observation-direction>','exec'),namespace)
    result=namespace[function.__name__]
    node.value=prior
    if ast.dump(tree,include_attributes=False)!=original:
        raise ValueError('search changed outside the direction selector')
    result.__defaults__=function.__defaults__
    result.__kwdefaults__=function.__kwdefaults__
    return result


def direction_cpu(budget, rank):
    if (type(budget) is not list or len(budget)!=8 or len(set(budget))!=8
            or any(type(cpu) is not int or cpu<0 for cpu in budget)
            or type(rank) is not int or not 0<=rank<6):
        raise ValueError('parallel directions require an explicit eight-CPU experiment budget')
    # Leave two experiment CPUs outside the pure-compute worker affinities.
    return sorted(budget)[2+rank]


def merge_results(results, arguments):
    """Keep the original rank order, two admitted families and tier cap."""
    from alicia_grasp_modes.reachable_observation_views import generate_reachable_observation_views
    original=inspect.signature(inspect.unwrap(generate_reachable_observation_views))
    bound=original.bind(**arguments);bound.apply_defaults();values=bound.arguments
    count=values['max_search_directions'];limit=values['max_directions']
    if (type(count) is not int or not 1<=count<=6
            or type(limit) is not int or not 1<=limit<=6):
        raise ValueError('original direction count required')
    if sorted(results)!=list(range(count)):
        raise ValueError('missing, duplicate or foreign direction result')
    binding=plain(values['source']['binding'])
    fk=values['fk'];candidates=[];directions=[];families=0;worker_rows=[]
    for rank in range(count):
        proposals,audit=results[rank]
        if not isinstance(audit,dict) or len(proposals)>2:
            raise ValueError('invalid original directional result')
        if audit.get('selected_direction_count',0)>1:
            raise ValueError('worker searched more than one original direction')
        for candidate in proposals:
            q=candidate.get('q',[])
            if (candidate.get('binding')!=binding or candidate.get('model_sha256')!=fk.model_sha256
                    or candidate.get('joint_names')!=list(fk.names)
                    or len(q)!=len(fk.names) or any(type(x) not in (int,float) or not math.isfinite(x) for x in q)
                    or candidate.get('execution_authority') is not False):
                raise ValueError('direction response binding/model/joints changed')
        if proposals and families<limit:
            candidates.extend(proposals);families+=1
        directions.extend(dict(row,parallel_direction_rank=rank) for row in audit.get('directions',[]))
        worker_rows.append(dict(rank=rank,status=audit.get('status'),
            candidates=len(proposals),elapsed_sec=audit.get('elapsed_sec')))
    candidates.sort(key=lambda row:row['joint_max_delta_rad'])
    if len(candidates)>2*limit:
        raise ValueError('original aggregate candidate cap exceeded')
    first=results[0][1]
    statuses={row['status'] for row in worker_rows}
    status=next(iter(statuses)) if len(statuses)==1 else 'budget_exhausted'
    report=dict(first,policy='parallel_original_direction_search_v1',
        source_algorithm_policy=first.get('policy'),directions=directions,
        candidate_count=len(candidates),qualified_direction_count=families,
        selected_direction_count=count,max_qualified_directions=limit,
        worker_directions=worker_rows,
        status=status,
        execution_authority=False,original_gate_changes=False,
        scheduling_contrast=True,source_stamps_modified=False)
    return tuple(candidates),report


class ParallelObservationSearchProcess:
    def __init__(self,output,robot_description,*,pixel_dedup=False):
        if os.environ.get('INTEGRATED_SANDBOX')!='1':
            raise RuntimeError('kernel isolation required')
        budget=json.loads(os.environ['SIMULATION_EXPERIMENT_CPU_BUDGET'])
        cpus=[direction_cpu(budget,rank) for rank in range(6)]
        from alicia_grasp_modes import reachable_observation_views as module
        self.original=module.generate_reachable_observation_views
        self.function=inspect.unwrap(self.original)
        self.output=Path(output);self.output.mkdir();self.model=robot_description
        self.closed=False;self.failure=None;self.counter=0;self.lock=threading.Lock()
        self.workers={};self.executor=ThreadPoolExecutor(max_workers=6)
        write_new(self.output/'configuration.json',dict(
            kind='parallel_original_direction_search',source_function=reference(inspect.getsourcefile(self.function)),
            workers=6,cpus=cpus,parent_total_deadline_max_sec=5.,shared_lossless_capture=True,
            only_search_ast_change='one disjoint original-ranked direction per worker',
            original_direction_iteration_seed_and_endpoint_gates=True,
            source_stamps_modified=False,execution_authority=False,hardware_connected=False))
        pending={self.executor.submit(ObservationSearchProcess,
            self.output/('direction_%02d'%rank),robot_description,
            pixel_dedup=pixel_dedup,direction_rank=rank):rank for rank in range(6)}
        try:
            for future in as_completed(pending):self.workers[pending[future]]=future.result()
        except BaseException:
            # Recover every successfully created owner, including futures
            # completed after the first failure, before closing the pool.
            for future,rank in pending.items():
                try:self.workers[rank]=future.result()
                except BaseException:pass
            self.close();raise

    def search(self,**arguments):
        began=time.monotonic();original_max=arguments.get('max_seconds',5.)
        deadline=began+original_max
        compute_budget(deadline,began,original_max)
        if 'clock' in arguments:raise ValueError('original monotonic clock required')
        if self.closed or self.failure:raise RuntimeError('parallel observation owner unavailable')
        if not self.lock.acquire(blocking=False):raise RuntimeError('parallel observation search already busy')
        try:
            self.counter+=1
            if self.counter>16:raise RuntimeError('finite observation request limit reached')
            root=self.output/('request_%02d'%self.counter);root.mkdir()
            capture=write_capture(root,arguments,None,None,
                robot_description=self.model,function=self.function)
            count=arguments.get('max_search_directions',6)
            if type(count) is not int or not 1<=count<=6:
                raise ValueError('original direction count required')
            compute_budget(deadline,time.monotonic(),original_max)
            futures={self.executor.submit(self.workers[rank].search_captured,
                capture,original_max,deadline):rank for rank in range(count)}
            results={}
            remaining=deadline-time.monotonic()
            if remaining<=0.:raise TimeoutError('original shared observation deadline exhausted')
            for future in as_completed(futures,timeout=remaining):
                results[futures[future]]=future.result()
                if time.monotonic()>deadline:raise TimeoutError('parallel result arrived after original deadline')
            value=merge_results(results,arguments)
            if time.monotonic()>deadline:raise TimeoutError('parallel merge exceeded original deadline')
            write_new(root/'parent_receipt.json',dict(input=capture,
                total_wall_sec=time.monotonic()-began,original_total_budget_sec=original_max,
                direction_ranks=sorted(results),source_stamps_modified=False,execution_authority=False))
            if time.monotonic()>deadline:raise TimeoutError('parallel recording exceeded original deadline')
            return value
        except BaseException as exc:
            self.failure=repr(exc);raise
        finally:self.lock.release()

    def install(self):
        from alicia_grasp_modes import reachable_observation_views as module
        @wraps(self.original)
        def invoke(**arguments):return self.search(**arguments)
        module.generate_reachable_observation_views=invoke
        def restore():
            if module.generate_reachable_observation_views is invoke:
                module.generate_reachable_observation_views=self.original
            self.close()
        return restore

    def close(self):
        if self.closed:return
        self.closed=True
        pending=[self.executor.submit(worker.close) for worker in self.workers.values()]
        errors=[]
        for future in pending:
            try:future.result()
            except BaseException as exc:errors.append(repr(exc))
        self.executor.shutdown(wait=True)
        write_new(self.output/'parent_results.json',dict(requests=self.counter,
            failure=self.failure,shutdown_errors=errors,workers=sorted(self.workers),hardware_connected=False))
