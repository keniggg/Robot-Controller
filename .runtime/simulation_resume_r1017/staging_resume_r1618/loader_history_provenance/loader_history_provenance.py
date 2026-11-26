"""Host-review fragment: verify historical bytes against their execution manifest.

Insert this function in the reviewer, whose json/Path/reference/checked_path and
revision_archive_sources remain frozen review dependencies. This module launches
nothing and has no file access at import time. An archive does not qualify new
runtime code or claim that the historical test ran again.
"""


import hashlib
import json
from pathlib import Path


def verify_historical_loader_import(source, manifest_ref, *, reference, checked_path,
                                    revision_archive_sources):
    """Require recorded SHA == expected SHA == own frozen manifest == byte SHA.

    The current file is only one possible byte witness. On a later authorized
    revision, consult the reviewer's explicitly declared archive resolver. That
    resolver has to validate the source transition and exact predecessor SHA;
    arbitrary caller-supplied alternate paths or replacement hashes are absent
    from this interface. Its archive is rehashed here before being accepted.
    """
    if not isinstance(source, dict) or source.get('category') != 'project':
        raise ValueError('historical loader verifier accepts project imports only')
    path = source.get('path')
    expected = source.get('sha256')
    if (not isinstance(path, str) or not path
            or not isinstance(expected, str) or len(expected) != 64
            or any(character not in '0123456789abcdef' for character in expected)
            or source.get('expected_sha256') != expected):
        raise ValueError('historical loader recorded/expected source identity differs')
    original_path = Path(path)
    if not original_path.is_absolute() or original_path.resolve() != original_path:
        raise ValueError('historical loader original import path is not canonical')
    manifest_path = checked_path(manifest_ref)
    manifest_raw = manifest_path.read_bytes()
    if hashlib.sha256(manifest_raw).hexdigest() != manifest_ref['sha256']:
        raise ValueError('historical loader execution manifest changed during read')
    manifest = json.loads(manifest_raw)
    frozen = manifest.get('canonical_source_sha256')
    if not isinstance(frozen, dict) or frozen.get(path) != expected:
        raise ValueError('historical loader import is not frozen by its own execution manifest: ' + path)

    try:
        current = reference(original_path)
    except FileNotFoundError:
        current = None
    if current is not None and current['sha256'] == expected:
        checked_path(current)
        checked_path(manifest_ref)
        return dict(original_import_path=path, execution_manifest=manifest_ref,
            recorded_sha256=expected, expected_sha256=expected,
            verified_bytes=current, archived=False, current_source=current,
            byte_evidence_basis='current file equals exact historical execution SHA',
            original_import_path_changed=False, historical_test_reexecuted=False,
            current_code_equivalence_claimed=False)

    # Never weaken the expected SHA to match the new file. The resolver must
    # return a predecessor archive for this exact execution manifest/path pair.
    archives = revision_archive_sources(manifest_path, reference=reference,
        checked_path=checked_path)
    archive = archives.get(path)
    if archive is None:
        raise ValueError('historical loader bytes changed without a declared exact archive: ' + path)
    archive = Path(archive)
    if (not archive.is_absolute() or archive.resolve(strict=True) != archive
            or archive == original_path):
        raise ValueError('historical loader archive is not a separate canonical byte witness')
    archived = reference(archive)
    if archived['sha256'] != expected:
        raise ValueError('historical loader archive differs from original execution manifest/import SHA: ' + path)
    # Check both the selected archive and the manifest again after resolution;
    # a resolver cannot silently swap the frozen manifest or mutate the witness.
    checked_path(manifest_ref)
    checked_path(archived)
    return dict(original_import_path=path, execution_manifest=manifest_ref,
        recorded_sha256=expected, expected_sha256=expected,
        verified_bytes=archived, archived=True, current_source=current,
        byte_evidence_basis='declared predecessor archive matches exact historical execution SHA',
        original_import_path_changed=False, historical_test_reexecuted=False,
        current_code_equivalence_claimed=False)
