"""Append this fragment to test_remote_only_revision_r3.py (which defines m).

Prepared only; this draft has not been executed. No archive is copied or edited.
The candidate module is loaded before the fixture. Only its own helper/test
source READS use exact pre-change archive bytes, so the sealed r2 release can be
checked by the original native validator without fabricating a newer result.
This is a semantic integration fixture, not deployment/source attestation.
After the new full regression, real prepare/Revision must succeed without it.
"""


@pytest.fixture
def r27_real_archive_constructor(monkeypatch):
    maintenance = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102')
    revision_ref = dict(path=str(maintenance/'remote_only_prepare_r3_final/revision.json'),
        sha256='6ed88ff049fc2ef38da7804244e5838a997973303d3e78f5db4a04db6982e399')
    preservation_ref = dict(path=str(maintenance/'pre_preserved_typed_revision/receipt.json'),
        sha256='9fd2f21a3131b4a8a5425286a53265e9c7eda79038c2c6af6091e8b3b88c5f06')
    real_bytes, real_text = Path.read_bytes, Path.read_text
    real_access, real_load = m.os.access, m.load_source

    def checked(reference):
        raw = real_bytes(Path(reference['path']))
        assert m.hashlib.sha256(raw).hexdigest() == reference['sha256']
        return json.loads(raw)

    data = checked(revision_ref)
    release, assets = checked(data['release']), checked(data['typed_assets'])
    baseline = checked(data['baseline_acceptance'])
    contract = checked(baseline['contract'])
    prior_release = checked(data['baseline_release'])
    prior_run = checked(assets['actual_regression'])
    preservation = checked(preservation_ref)
    assert len(assets['source_sha256']) == 43 and len(assets['current_sha256']) == 18
    assert data['entry']['sha256'] == 'a93dfa4932446ead8f0dfdecef182ec7d84d08f4b551c6ca42ce880e88ddebd3'
    assert release['actual_regression'] != assets['actual_regression']
    assert all(release['source_sha256'][p] == h for p,h in assets['source_sha256'].items())
    assert release['source_sha256'][m.MODE_ENTRY] != prior_run['source_sha256'][m.MODE_ENTRY]

    source_views = {}
    for row in preservation['files']:
        if row['path'] in {str(m.W/m.SELF), str(m.W/m.TEST)}:
            raw = real_bytes(Path(row['backup']))
            assert m.hashlib.sha256(raw).hexdigest() == row['sha256']
            assert row['sha256'] == release['source_sha256'][str(Path(row['path']).relative_to(m.W))]
            source_views[row['path']] = raw
    assert set(source_views) == {str(m.W/m.SELF), str(m.W/m.TEST)}
    corruptions = {}
    current_calls, source_calls, storage_calls = [], [], []

    def read_bytes(path):
        name = str(path)
        if name in corruptions:
            return corruptions[name]
        if name in source_views:
            return source_views[name]
        return real_bytes(path)

    def read_text(path, *args, **kwargs):
        if str(path) == '/proc/sys/kernel/random/boot_id':
            return contract['cold_boot_id']+'\n'
        return real_text(path, *args, **kwargs)

    def access(path, mode, *args, **kwargs):
        # The sandbox mounts the real archive read-only. Storage.validate and
        # policy/configuration checks still run; only that kernel boundary is
        # represented by the already accepted storage identity.
        root = Path(contract['storage']['experiment_root'])
        path = Path(path)
        if (path == root or root in path.parents) and mode == (m.os.W_OK | m.os.X_OK):
            return True
        return real_access(path, mode, *args, **kwargs)

    def mounted_identity(mount, uuid, kind):
        binding = contract['storage']
        assert str(mount) == binding['mount_point']
        assert uuid == binding['filesystem_uuid'] and kind == binding['filesystem_type']
        storage_calls.append(str(mount))
        return {k:binding[k] for k in ('mount_id','device','filesystem_uuid','filesystem_type','mount_point')}

    def instrument_native(module):
        if getattr(module, '_real_archive_spy_installed', False):
            return module
        module._real_archive_spy_installed = True
        original_current, original_sources = module.current_release_evidence, module.source_check

        def current(value):
            event = dict(regression=deepcopy(value['actual_regression']),
                         source_count=len(value['source_sha256']), completed=False)
            current_calls.append(event)
            answer = original_current(value)
            event['completed'] = True
            return answer

        def sources(value):
            source_calls.append(dict(value))
            return original_sources(value)

        monkeypatch.setattr(module, 'current_release_evidence', current)
        monkeypatch.setattr(module, 'source_check', sources)
        return module

    def load_source(relative, sources):
        module = real_load(relative, sources)
        if relative == m.STACK:
            instrument_native(module)
        if relative == m.TYPED:
            original_native = module.native_module

            def native(value):
                return instrument_native(original_native(value))

            monkeypatch.setattr(module, 'native_module', native)
        if relative == 'tools/experiment_storage.py':
            monkeypatch.setattr(module, 'mounted_identity', mounted_identity)
        # full_stack_start imports this normal module separately from load_source.
        storage_module = sys.modules.get('experiment_storage')
        if storage_module is not None:
            monkeypatch.setattr(storage_module, 'mounted_identity', mounted_identity)
        return module

    def corrupt(path):
        path = Path(path)
        corruptions[str(path)] = read_bytes(path)+b'\n'

    monkeypatch.setattr(Path, 'read_bytes', read_bytes)
    monkeypatch.setattr(Path, 'read_text', read_text)
    monkeypatch.setattr(m.os, 'access', access)
    monkeypatch.setattr(m, 'load_source', load_source)
    return types.SimpleNamespace(reference=revision_ref, data=data, release=release,
        assets=assets, contract=contract, prior_release=prior_release, prior_run=prior_run,
        source_views=source_views, current_calls=current_calls, source_calls=source_calls,
        storage_calls=storage_calls, corrupt=corrupt)


def test_real_r26_archive_reproduces_old_failure_and_full_revision_bridge_succeeds(r27_real_archive_constructor):
    f = r27_real_archive_constructor
    typed = m.load_source(m.TYPED, f.release['source_sha256'])
    with pytest.raises(RuntimeError, match='installed source changed:') as refused:
        typed.verify_assets(f.assets)
    assert m.MODE_ENTRY in str(refused.value)
    assert any(call['regression'] == f.assets['actual_regression'] and not call['completed']
               for call in f.current_calls)

    # Actual constructor, actual bridge, real pinned JSON readers and native
    # release/driver validators. No object.__new__, successful stubs or fake run.
    revision = m.Revision(f.reference)
    proof = revision.preserved_typed_evidence
    assert revision.assets == f.assets and revision.sources == f.release['source_sha256']
    assert proof['historical_assets'] == f.data['typed_assets']
    assert proof['historical_regression'] == f.assets['actual_regression']
    assert proof['current_release'] == f.data['release']
    assert proof['current_regression'] == f.release['actual_regression']
    assert proof['current_typed_source_count'] == 43 and proof['current_typed_artifact_count'] == 18
    assert proof['historical_derivation_verified'] is True and proof['current_typed_files_verified'] is True
    assert proof['old_release_claimed_installed_now'] is False and proof['memory_attestation'] is False
    assert proof['physical_grasp_verified'] is False
    assert any(call['regression'] == f.release['actual_regression'] and call['completed']
               for call in f.current_calls)
    assert f.release['source_sha256'] in f.source_calls
    assert f.assets['source_sha256'] in f.source_calls
    assert f.storage_calls

    # This generated header is outside the full source map: its rejection is
    # specifically the preserved typed-artifact check, not the outer full run.
    artifact = m.W/'devel/include/alicia_d_driver/PhysicalReferenceCommand.h'
    assert str(artifact) in f.assets['current_sha256']
    assert str(artifact.relative_to(m.W)) not in f.release['source_sha256']
    f.corrupt(artifact)
    with pytest.raises(RuntimeError, match='preserved typed artifact changed:'):
        revision.verify_preserved_typed_files()


@pytest.mark.parametrize('fault', ['typed_assets','previous_assets','formal_build','old_regression','current_regression'])
def test_real_revision_rejects_corrupted_archive_bytes(r27_real_archive_constructor, fault):
    f = r27_real_archive_constructor
    reference = {
        'typed_assets':f.data['typed_assets'],
        'previous_assets':f.assets['python_source_derivation']['previous_assets'],
        'formal_build':f.assets['formal_build'],
        'old_regression':f.assets['actual_regression'],
        'current_regression':f.release['actual_regression'],
    }[fault]
    f.corrupt(reference['path'])
    with pytest.raises(RuntimeError, match='(bound evidence|reference|pinned evidence) changed:'):
        m.Revision(f.reference)


def test_real_revision_keeps_current_native_source_validation(r27_real_archive_constructor):
    f = r27_real_archive_constructor
    f.corrupt(m.W/m.MODE_ENTRY)
    with pytest.raises(RuntimeError, match='installed source changed:') as refused:
        m.Revision(f.reference)
    assert m.MODE_ENTRY in str(refused.value)
    assert any(call['regression'] == f.release['actual_regression'] and not call['completed']
               for call in f.current_calls)
