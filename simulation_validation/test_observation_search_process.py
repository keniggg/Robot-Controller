"""Constructed deadline contracts; actual worker comparison is recorded separately."""
from functools import wraps
import inspect

import pytest

from simulation_validation.observation_search_process import compute_budget


def test_transfer_and_reply_reserve_remain_inside_original_total_budget():
    assert compute_budget(105.,100.6,5.)==pytest.approx(4.)
    assert compute_budget(105.,103.6,5.)==pytest.approx(1.)


@pytest.mark.parametrize('budget',[True,0.,-1.,5.1,float('nan'),float('inf')])
def test_invalid_source_budget_never_becomes_worker_authority(budget):
    with pytest.raises(ValueError):compute_budget(105.,100.,budget)


@pytest.mark.parametrize('now',[104.6,105.,106.])
def test_consumed_budget_never_starts_computation(now):
    with pytest.raises(TimeoutError):compute_budget(105.,now,5.)


def test_shorter_original_budget_does_not_gain_five_seconds():
    assert compute_budget(101.,100.,1.)==pytest.approx(.6)


def test_transport_wrapper_still_records_original_algorithm_source(tmp_path):
    import json
    from types import SimpleNamespace
    from simulation_validation.observation_search_capture import ObservationSearchCapture
    from simulation_validation.test_observation_search_capture import arguments,MODEL,original
    @wraps(original)
    def transport(**kwargs):return original(**kwargs)
    module=SimpleNamespace(generate_reachable_observation_views=transport)
    observer=ObservationSearchCapture(tmp_path/'capture',MODEL,module=module)
    module.generate_reachable_observation_views(**arguments());observer.close()
    record=json.loads((tmp_path/'capture/call_01/record.json').read_text())
    assert record['source_function']['path']==inspect.getsourcefile(original)
    assert record['execution_authority'] is False
