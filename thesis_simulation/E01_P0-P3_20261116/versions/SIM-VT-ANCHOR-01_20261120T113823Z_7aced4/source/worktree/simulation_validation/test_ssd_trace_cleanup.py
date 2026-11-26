import json
from pathlib import Path
from types import SimpleNamespace
import pytest

from simulation_validation import ssd_trace_cleanup as adapter
from minimal_experiment_trace import atomic, identity, sha_file, StorageControlChanged


def prepared(tmp_path, monkeypatch):
    root = tmp_path / 'ssd'
    run = root / 'maintenance/minimal_trace_cleanup_ssd_test'
    run.mkdir(parents=True)
    (root / 'grasp_records').mkdir()
    atomic(root / 'maintenance/storage_control.json', dict(state='resumed', archive_policy='local_only'))
    atomic(root / 'grasp_records/archive_config.json', dict(archive_policy='local_only',
        upload_enabled=False, delete_enabled=False))
    source = root / 'result.json';source.write_text('original result: failure\n')
    state = dict(binding=dict(uuid='test-volume', mount_id=7))
    def validate(path, expected):
        if expected != state['binding']:
            raise StorageControlChanged('frozen storage identity changed')
        return state['binding']
    monkeypatch.setattr(adapter, 'select', lambda backend: SimpleNamespace(base=root, validate=validate))
    atomic(run / 'plan.json', dict(schema=1, backend='ssd', root=str(root),
        retention_profile='minimal_trace_local', authorization_text='explicit fixture permission',
        source_tool_sha256=sha_file(adapter.TOOLS/'minimal_experiment_trace.py'),
        adapter_sha256=sha_file(Path(adapter.__file__)), scope_reviewed=True,
        storage_binding=dict(state['binding']), upload_enabled=False, target_free_bytes=1<<62,
        excluded_prefixes=[], text_files=[dict(path='result.json',identity=identity(source.stat()),
        allocated_bytes=source.stat().st_blocks*512,kind='exact_source',remove_original=True)],raw_files=[]))
    return root, run, state


def test_exact_finite_cleanup_retains_verified_original_bytes(tmp_path, monkeypatch):
    root, run, state = prepared(tmp_path, monkeypatch)
    result = adapter.SSDFiniteCleanup(run).run_cleanup()
    assert result['state']=='complete' and result['text_deleted']==1
    assert not (root/'result.json').exists()
    from minimal_experiment_trace import TraceStore
    store=TraceStore(run/'trace.sqlite3',readonly=True)
    try:assert b''.join(store.iter_bytes('result.json'))==b'original result: failure\n'
    finally:store.close()


def test_changed_mount_blocks_before_mutation(tmp_path, monkeypatch):
    root, run, state = prepared(tmp_path, monkeypatch)
    cleanup=adapter.SSDFiniteCleanup(run)
    try:
        state['binding']['mount_id']=8;cleanup.next_integrity_check=0
        with pytest.raises(StorageControlChanged):cleanup.mounted()
        assert (root/'result.json').exists()
    finally:cleanup.store.close()


def test_pause_and_unreviewed_path_fail_closed(tmp_path, monkeypatch):
    root, run, state = prepared(tmp_path, monkeypatch)
    cleanup=adapter.SSDFiniteCleanup(run)
    try:
        with pytest.raises(StorageControlChanged):cleanup.path('grasp_records/archive_config.json')
        atomic(root/'maintenance/storage_control.json',dict(state='paused',archive_policy='local_only'))
        with pytest.raises(StorageControlChanged):cleanup.mounted()
        assert (root/'result.json').exists()
    finally:cleanup.store.close()


def test_missing_review_rejected_before_store_creation(tmp_path, monkeypatch):
    root, run, state = prepared(tmp_path, monkeypatch)
    plan=json.loads((run/'plan.json').read_text());plan['scope_reviewed']=False
    atomic(run/'plan.json',plan)
    with pytest.raises(StorageControlChanged):adapter.SSDFiniteCleanup(run)
    assert not (run/'trace.sqlite3').exists()
