from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from test_bilateral_unresolved_observation import current, bind, FIELD
from alicia_grasp_modes.bilateral_unresolved_plan import validate_unresolved_first_side_plan
from alicia_grasp_modes.observe_return_remote import ObserveReturnRemoteMixin
from alicia_grasp_modes.observe_return_task import ObserveReturnTask
from test_actuation_bootstrap_measurement_task import bootstrap


def data():
    raw, binding = current()
    gaps = list(bind(raw, binding))
    trigger = dict(binding, measured_missing_sides=deepcopy(gaps), contact_or_motion_authorized=False)
    metadata = dict(phase='observation_prefix', diagnostic_observation_only=False,
        target_epoch=binding['target_epoch'], target_track_id=binding['target_track_id'],
        trigger_evidence=trigger, measured_missing_sides=deepcopy(gaps))
    cfg = dict(unknown_observe_return_session_version=2, unknown_observe_return_max_observations=1)
    report = dict(observe_return=metadata, selected=dict(observation_view=dict(
        observe_return_missing_side_gain=dict(ok=True, depth_uncertainty_m=.003))))
    return raw, binding, metadata, cfg, report


def test_bound_source_precedes_plan_and_keeps_real_source():
    _, binding, meta, cfg, report = data()
    report['snapshot_stamp_ns'] = binding['snapshot_stamp_ns'] + 123456789
    validate_unresolved_first_side_plan(meta, cfg, report=report)
    assert meta['trigger_evidence']['snapshot_stamp_ns'] == binding['snapshot_stamp_ns']


@pytest.mark.parametrize('fault', ['zero_budget','version_one','changed_limit','bad_noise',
    'missing_gain','selected_invalid','changed_source','lost_gap_marker','wrong_phase',
    'active_session','reused_session','changed_point_count'])
def test_plan_rejects_changed_source_budget_noise_or_reused_session(fault):
    _, _, meta, cfg, report = data()
    active = None
    if fault == 'zero_budget': cfg['unknown_observe_return_max_observations'] = 0
    elif fault == 'version_one': cfg['unknown_observe_return_session_version'] = 1
    elif fault == 'changed_limit': cfg['unknown_observe_return_max_observations'] = 2
    elif fault == 'bad_noise': report['selected']['observation_view']['observe_return_missing_side_gain']['depth_uncertainty_m'] = .002
    elif fault == 'missing_gain': report['selected'] = {}
    elif fault == 'selected_invalid': report['selected']['observation_view']['observe_return_missing_side_gain']['ok'] = False
    elif fault == 'changed_source': meta['trigger_evidence']['request_id'] += 1
    elif fault == 'lost_gap_marker': meta['measured_missing_sides'][0].pop(FIELD)
    elif fault == 'wrong_phase': meta['phase'] = 'supplemental_observation'
    elif fault == 'active_session': active = dict(view_index=1)
    elif fault == 'reused_session': meta['session_id'] = 'old'
    elif fault == 'changed_point_count': meta['measured_missing_sides'][0]['positive_measured_points'] += 1
    with pytest.raises(ValueError):
        validate_unresolved_first_side_plan(meta, cfg, report=report, active_session=active)


@pytest.mark.parametrize('version,limit', [(1,3),(2,1),(2,3)])
def test_original_untyped_plan_contract_unchanged(version, limit):
    validate_unresolved_first_side_plan(dict(phase='observation_prefix'),
        dict(unknown_observe_return_session_version=version, unknown_observe_return_max_observations=limit))


@pytest.mark.parametrize('version,limit,session,phase,expected', [
    (2,3,None,'initial_contact',True), (2,2,None,'observation_prefix',True),
    (1,3,None,'initial_contact',False), (2,1,None,'initial_contact',True),
    (2,3,{'view_index':1},'observation_prefix',False), (2,3,None,'observing_contact',False)])
def test_actual_remote_binding_only_initial_budget(version,limit,session,phase,expected):
    raw,binding,_,_,_ = data()
    n = NS(_observe_return_session=session, _observe_return_phase=phase,
        _observe_return_pending_supplement=None, _observe_return_diagnostic_observation_only=False,
        grasp_config=dict(unknown_observe_return_session_version=version,
            unknown_observe_return_max_observations=limit))
    identity = NS(epoch=binding['target_epoch'],track_id=binding['target_track_id'])
    ticket = NS(**{k:binding[k] for k in ('request_id','generation','target_epoch')})
    snapshot=NS(stamp_ns=binding['snapshot_stamp_ns'],target_identity=identity)
    result=ObserveReturnRemoteMixin._bind_initial_unresolved_side_exploration(n,raw,.003,ticket,snapshot)
    assert all((FIELD in row) == expected for row in result)
    if not expected: assert result == raw


def test_actual_bootstrap_rejects_before_any_gateway_or_measurement_publication(bootstrap):
    c=bootstrap
    _,_,meta,cfg,report=data()
    c.node._observe_return_report=lambda _:report
    c.gcfg.update(cfg)
    c.gcfg['unknown_observe_return_max_observations']=0
    assert not c.run()
    assert not any(e[0] in ('prefix','request') for e in c.events)
    assert not c.messages
    assert 'FIRST_SIDE_EXPLORATION_BUDGET_UNAVAILABLE' in c.node._last_state_message


def test_actual_begin_rejects_before_origin_capture():
    _,_,_,cfg,report=data(); cfg['unknown_observe_return_max_observations']=0
    n=NS(_observe_return_report=lambda _:report, _observe_return_session=None)
    with pytest.raises(ValueError, match='BUDGET_UNAVAILABLE'):
        ObserveReturnTask._begin_observe_return(n,object(),cfg)


def test_one_view_proof_does_not_change_config_or_grant_second_view():
    _, _, meta, cfg, report = data()
    before = deepcopy(cfg)
    validate_unresolved_first_side_plan(meta, cfg, report=report)
    assert cfg == before and cfg['unknown_observe_return_max_observations'] == 1
    proof = meta['measured_missing_sides'][0][FIELD]
    assert proof['required_remaining_observations'] == 1
    assert proof['observation_budget']['remaining_observations'] == 1
    assert proof['contact_or_motion_authorized'] is False
    # Execute the original remote budget guard with an exhausted one-view
    # session. Any access to later planning or service attributes would fail.
    n = NS(_observe_return_session=dict(version=2, phase='observing',
        view_index=1, max_observations=1),
        _observe_return_phase='observing_contact',
        _observe_return_diagnostic_observation_only=False)
    assert ObserveReturnRemoteMixin._observe_return_prepare_supplement(n, None, 'failure') is False
