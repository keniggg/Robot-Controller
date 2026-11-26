"""Paired pure-source diagnostics; constructed pixels, no historical replay claim.

Root must bind both archived source files and the unchanged package dependencies
before executing this draft in its isolated test runner. No ROS or physical
simulation is used. The only permitted evidence delta is the unavailable code
when None survives all original earlier checks and the original deadline.
"""
from dataclasses import asdict, replace
import importlib.util
from pathlib import Path

import numpy as np
import pytest


WORKSPACE = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def pair(monkeypatch):
    monkeypatch.syspath_prepend(str(WORKSPACE/'src/alicia_grasp_modes/src'))
    modules = []
    for name, path in (
        ('arrival_none_previous', ROOT/'previous/arrival_dense_identity.py'),
        ('arrival_none_candidate', ROOT/'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py'),
    ):
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(__import__('sys').modules, name, module)
        spec.loader.exec_module(module)
        modules.append(module)
    return modules


@pytest.fixture
def scene():
    shape = (240, 320)
    mask = np.zeros(shape, np.uint8)
    mask[35:190, 55:265] = 1
    image = np.full(shape+(3,), 80, np.uint8)
    return dict(image=image, mask=mask, valid=np.ones(shape, bool))


def run_pair(pair, scene, proposal_factory, *, current=None, source=101,
             require_dense=False, clock_values=(0.,), mutate=None):
    image = scene['image'] if current is None else current
    outcomes, ticks = [], []
    for api in pair:
        original_image = image.copy()
        original_mask, original_valid = scene['mask'].copy(), scene['valid'].copy()
        ref = api.freeze_reference(scene['image'], scene['mask'], scene['valid'], 100)
        proposal = proposal_factory(api, ref)
        if mutate is not None:
            mutate(api)
        calls = []
        def clock():
            index = min(len(calls), len(clock_values)-1)
            value = clock_values[index]
            calls.append(value)
            return value
        evidence = api.evaluate_appearance(ref, image, scene['mask'], scene['valid'], source,
            proposal, deadline_monotonic=1., clock=clock, require_dense=require_dense)
        assert np.array_equal(image, original_image)
        assert np.array_equal(scene['mask'], original_mask)
        assert np.array_equal(scene['valid'], original_valid)
        assert not evidence.motion_authorized and not evidence.metric_geometry_authority
        assert not evidence.reference_refreshed
        outcomes.append(asdict(evidence)); ticks.append(calls)
    assert ticks[0] == ticks[1]
    before, after = outcomes
    assert {k:v for k,v in before.items() if k!='code'} == {k:v for k,v in after.items() if k!='code'}
    return before, after


def dark_to_light(scene):
    return np.full_like(scene['image'], 200)


@pytest.mark.parametrize('require_dense', [False, True])
def test_none_only_changes_rejection_code_after_original_histogram_fallback(pair, scene, require_dense):
    before, after = run_pair(pair, scene, lambda api, ref:None,
        current=dark_to_light(scene), require_dense=require_dense)
    assert before['code']=='HOMOGRAPHY_SOURCE_BINDING_MISMATCH'
    assert after['code']=='HOMOGRAPHY_PROPOSAL_UNAVAILABLE'
    assert not after['appearance_match'] and after['fallback_attempted']
    assert after['metrics']['colour_distance'] > .4
    assert after['metrics']['chroma_distance'] <= .4


@pytest.mark.parametrize('kind', ['wrong_reference','wrong_source','wrong_type'])
def test_existing_non_none_binding_refusals_keep_their_code(pair, scene, kind):
    def proposal(api, ref):
        if kind=='wrong_type':return object()
        return api.HomographyProposal('0'*64 if kind=='wrong_reference' else ref.digest,
            102 if kind=='wrong_source' else 101, np.eye(3))
    before, after = run_pair(pair, scene, proposal, current=dark_to_light(scene))
    assert before==after and after['code']=='HOMOGRAPHY_SOURCE_BINDING_MISMATCH'


@pytest.mark.parametrize('matrix', [np.zeros((3,3)),np.full((3,3),np.nan),np.eye(2)])
def test_invalid_matrix_after_valid_binding_keeps_original_result(pair, scene, matrix):
    before, after = run_pair(pair, scene,
        lambda api,ref:api.HomographyProposal(ref.digest,101,matrix),current=dark_to_light(scene))
    assert before==after and after['code']=='INVALID_HOMOGRAPHY'


def test_histogram_acceptance_keeps_priority_and_ignores_missing_proposal(pair, scene):
    before, after=run_pair(pair,scene,lambda api,ref:None)
    assert before==after and after['appearance_match'] and not after['fallback_attempted']
    assert after['code']=='ORIGINAL_HISTOGRAM_PASS'


def test_shape_refusal_stays_before_missing_proposal(pair, scene, monkeypatch):
    # Explicit branch fixture: not an image-algorithm or historic source replay.
    for api in pair:monkeypatch.setattr(api.cv2,'matchShapes',lambda *args:2.)
    before, after=run_pair(pair,scene,lambda api,ref:None,current=dark_to_light(scene))
    assert before==after and after['code']=='ORIGINAL_SHAPE_MISMATCH'
    assert not after['fallback_attempted']


def test_chroma_refusal_stays_before_missing_proposal(pair, scene):
    red=np.empty_like(scene['image']);red[:]=(0,0,255)
    before,after=run_pair(pair,scene,lambda api,ref:None,current=red)
    assert before==after and after['code']=='CHROMA_MISMATCH'


@pytest.mark.parametrize('clock_values', [(2.,),(0.,2.)])
def test_entry_and_finish_deadline_priorities_and_clock_call_counts_are_unchanged(pair, scene, clock_values):
    before,after=run_pair(pair,scene,lambda api,ref:None,
        current=dark_to_light(scene),clock_values=clock_values)
    assert before==after and after['code']=='DEADLINE_EXCEEDED'


@pytest.mark.parametrize('source', [99,100,True])
def test_invalid_or_old_source_stays_before_proposal_diagnostic(pair, scene, source):
    before,after=run_pair(pair,scene,lambda api,ref:None,
        current=dark_to_light(scene),source=source)
    assert before==after
    assert after['code']==('INVALID_SOURCE_STAMP' if source is True else 'CURRENT_SOURCE_NOT_AFTER_REFERENCE')


def test_missing_proposal_does_not_start_dense_geometry(pair, scene, monkeypatch):
    def unexpected(*args):raise AssertionError('None may not enter dense geometry')
    for api in pair:monkeypatch.setattr(api,'_mask_geometry',unexpected)
    before,after=run_pair(pair,scene,lambda api,ref:None,current=dark_to_light(scene))
    assert before['code']=='HOMOGRAPHY_SOURCE_BINDING_MISMATCH'
    assert after['code']=='HOMOGRAPHY_PROPOSAL_UNAVAILABLE'


def test_real_dense_positive_result_is_unchanged(pair, scene):
    rng=np.random.RandomState(8047)
    scene['image']=np.repeat(rng.randint(16,104,scene['mask'].shape).astype(np.uint8)[...,None],3,axis=2)
    before,after=run_pair(pair,scene,lambda api,ref:api.propose_homography(ref,101,np.eye(3)),require_dense=True)
    assert before==after and after['appearance_match'] and after['code']=='DENSE_TEXTURE_CORROBORATED'


@pytest.mark.parametrize('fault', ['rgb_digest','support_digest'])
def test_invalid_trained_input_proof_retains_earlier_rejection(pair, scene, fault):
    def proposal(api,ref):
        value=api.propose_trained_homography(ref,101,np.eye(3),scene['mask']>0,
            scene['image'],scene['mask'],scene['valid'])
        return replace(value,**{('current_rgb_sha256' if fault=='rgb_digest'
            else 'optimizer_current_support_sha256'):'0'*64})
    before,after=run_pair(pair,scene,proposal,require_dense=True)
    assert before==after and after['code']=='OPTIMIZER_CURRENT_SOURCE_BINDING_MISMATCH'
