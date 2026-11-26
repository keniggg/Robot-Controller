"""Best-effort component cleanup without losing the physical owner's result.

The caller constructs every world metric and primary termination first. This
helper only closes components and attaches their real summaries/failures; it
does not advance physics, synthesize missing child output, or write files.
"""
from pathlib import Path
import traceback

from .evidence import reference
from .graph_failure_evidence import sealed_graph_result


def _exception(failures, stage, error):
    failures.append(dict(stage=stage, type=type(error).__name__, message=str(error),
                         traceback=''.join(traceback.format_exception(
                             type(error), error, error.__traceback__))))


def _close(component, name, failures):
    if component is None:
        return
    try:
        returned = component.close()
        if returned is not None and returned != 0:
            failures.append(dict(stage=name+'.close', type='NonzeroCleanupResult',
                returncode=returned if isinstance(returned, (int, float, str, bool)) else repr(returned),
                message='component cleanup returned a nonzero result'))
    except BaseException as error:
        _exception(failures, name+'.close', error)


def _camera_metrics(camera, result, failures):
    if camera is None:
        return
    try:
        metrics = getattr(camera, 'metrics', None)
        if metrics is not None:
            if not callable(metrics):
                raise TypeError('camera metrics collector is not callable')
            # Keep the worker's earlier RGB-D record (which can also contain
            # algorithm-specific received-frame fields) intact.
            result['rgbd_final_metrics'] = metrics()
    except BaseException as error:
        _exception(failures, 'camera.metrics', error)


def _fallback_graph_fields(graph, output, failures):
    """Reference only files that actually exist after a summary error."""
    def attribute(name):
        try:
            return getattr(graph, name, None)
        except BaseException as error:
            _exception(failures, 'graph.'+name, error)
            return None

    first_failure = attribute('failure')
    original_task_result = attribute('start_response')
    child_reference = parent_reference = None
    child_missing = None
    try:
        output = Path(output)
        child = output/'production_graph/results.json'
        parent = output/'production_graph_process/parent_results.json'
        child_missing = not child.is_file()
        if not child_missing:
            try:
                child_reference = reference(child)
            except BaseException as error:
                _exception(failures, 'graph.child_reference', error)
        if parent.is_file():
            try:
                parent_reference = reference(parent)
            except BaseException as error:
                _exception(failures, 'graph.parent_reference', error)
    except BaseException as error:
        _exception(failures, 'graph.summary_paths', error)
    return dict(production_graph=child_reference,
        original_task_result=original_task_result,
        production_graph_failure=dict(first_failure=first_failure,
            child_summary_missing=child_missing, parent_result=parent_reference,
            original_task_success_claimed=False, world_summary_is_partial=True,
            summary_collection_failed=True))


def finalize_components(result, output, camera, graph):
    """Close camera and graph independently and return a bounded exit code.

    Camera failure cannot prevent graph cleanup or graph summary collection.
    Original round/termination/step/success evidence is never rewritten.
    Cleanup failure prevents aggregate acceptance without relabelling a
    caller's unknown or independently verified physical component outcome.
    """
    failures = result.setdefault('finalization_failures', [])
    if not isinstance(failures, list):
        prior = failures
        failures = result['finalization_failures'] = []
        failures.append(dict(stage='finalization_failures', type='InvalidFailureList',
            message='caller supplied a non-list finalization failure record', previous=repr(prior)))
    _close(camera, 'camera', failures)
    _camera_metrics(camera, result, failures)
    _close(graph, 'graph', failures)
    if graph is not None:
        try:
            fields, code = sealed_graph_result(graph, output)
            result.update(fields)
            if code != 0:
                failures.append(dict(stage='graph.summary', type='IncompleteGraphSummary',
                    returncode=code, message='original graph summary is failed or incomplete'))
        except BaseException as error:
            _exception(failures, 'graph.summary', error)
            result.update(_fallback_graph_fields(graph, output, failures))
    complete = not failures
    result['finalization_complete'] = complete
    result['finalization_exit_code'] = 0 if complete else 2
    if not complete:
        result['aggregate_acceptance_passed'] = False
    return result['finalization_exit_code']
