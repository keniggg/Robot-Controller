"""Opt-in exact same-capture NPZ reuse; no sensor, clock or control authority."""
from dataclasses import dataclass
import errno
import hashlib
import inspect
import json
import os
from pathlib import Path
import stat
import zipfile
import zlib

from .evidence import checked_path, reference

MANIFEST_KEY = 'sensor_stream_storage_record'
KIND = 'isolated_sensor_stream_storage_record'
POLICY = 'same_capture_npz_hardlink_v1'
SOURCE_NAMES = ('sensor_stream_storage_policy.py', 'sensor_stream.py', 'live_telemetry.py')
SOURCE_DIRECTORY = Path(__file__).resolve().parent
_TOKEN = object()
_UNSUPPORTED = {errno.EXDEV, errno.EPERM, errno.EACCES, errno.ENOSYS, errno.EMLINK,
                errno.EOPNOTSUPP, getattr(errno, 'ENOTSUP', errno.EOPNOTSUPP)}


def _need(value, message):
    if not value:
        raise ValueError(message)


def _ref(value):
    _need(isinstance(value, dict) and set(value) == {'path', 'sha256'},
          'exact storage path/SHA reference required')
    p = Path(value['path'])
    _need(p.is_absolute() and p.resolve(strict=True) == p and p.is_file(),
          'canonical storage reference required')
    return checked_path(value)


def _stack():
    import numpy as np
    return dict(numpy_version=np.__version__, numpy_module=reference(np.__file__),
        numpy_savez_source=reference(inspect.getsourcefile(inspect.unwrap(np.savez_compressed))),
        zipfile_source=reference(zipfile.__file__), zlib_runtime_version=zlib.ZLIB_RUNTIME_VERSION)


def record_for_current_runtime(storage_binding):
    """Host preparation only: returns data and never selects/installs a policy."""
    return dict(schema=1, kind=KIND, policy=POLICY, hardware_connected=False,
        production_files_modified=False, storage_binding=dict(storage_binding),
        source_files={str(SOURCE_DIRECTORY/n): reference(SOURCE_DIRECTORY/n)['sha256'] for n in SOURCE_NAMES},
        numerical_stack=_stack())


def selected_policy():
    path = os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if path is None:
        return None
    manifest_path = Path(path)
    _need(manifest_path.is_absolute() and manifest_path.resolve(strict=True) == manifest_path,
          'canonical source manifest required')
    _need(manifest_path.stat().st_size <= 16 * 1024**2, 'bounded source manifest required')
    raw = manifest_path.read_bytes(); manifest = json.loads(raw)
    selected = manifest.get(MANIFEST_KEY)
    if selected is None:
        return None
    _need(os.environ.get('INTEGRATED_SANDBOX') == '1', 'storage policy requires kernel isolation')
    host = os.environ.get('INTEGRATED_HOST_NET_NS')
    current = os.readlink('/proc/self/ns/net')
    _need(host and current and current != host, 'private network namespace required')
    record_path = _ref(selected)
    _need(record_path.stat().st_size <= 32768, 'bounded storage record required')
    record = json.loads(record_path.read_bytes())
    _need(set(record) == {'schema','kind','policy','hardware_connected','production_files_modified',
                         'storage_binding','source_files','numerical_stack'}, 'storage record fields differ')
    _need(type(record['schema']) is int and record['schema'] == 1 and record['kind'] == KIND
          and record['policy'] == POLICY and record['hardware_connected'] is False
          and record['production_files_modified'] is False, 'unsupported storage policy')
    source_files = {str(SOURCE_DIRECTORY/n) for n in SOURCE_NAMES}
    _need(set(record['source_files']) == source_files, 'storage implementation allowlist differs')
    canonical = manifest['canonical_source_sha256']
    refs = [selected] + [dict(path=p,sha256=h) for p,h in record['source_files'].items()]
    for ref in refs:
        _need(canonical.get(ref['path']) == ref['sha256'], 'storage source not manifest-bound')
        _ref(ref)
    _need(record['numerical_stack'] == _stack(), 'storage numerical stack differs')
    root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    _need(root.is_absolute() and root.resolve(strict=True) == root, 'canonical actual output required')
    alias = json.loads((root/'storage_alias.json').read_bytes())
    root_stat = root.stat()
    binding = record['storage_binding']
    _need(binding.get('backend') == 'ssd' and binding.get('filesystem_type') == 'ext4'
          and isinstance(binding.get('filesystem_uuid'),str) and binding['filesystem_uuid'],
          'explicit verified SSD/ext4 binding required')
    _need(alias.get('same_physical_output') is True and alias.get('copy_or_fallback') is False
          and alias.get('host_path') == str(root) and alias.get('physical_storage_binding') == binding
          and alias.get('device') == root_stat.st_dev and alias.get('inode') == root_stat.st_ino,
          'actual SSD output alias differs')
    return StoragePolicy(reference(manifest_path), selected, record, root, root_stat.st_dev)


def array_identity(arrays):
    """Order, dtype, shape and every sensor byte; no world/private arrays."""
    return tuple((key, value.dtype.str, tuple(value.shape),
                  bool(value.flags.f_contiguous and not value.flags.c_contiguous),
                  hashlib.sha256(value.tobytes(order='C')).hexdigest()) for key,value in arrays.items())


def metadata_identity(meta):
    return json.dumps({k:v for k,v in meta.items() if k != 'arrays_sha256'},
                      sort_keys=True, separators=(',', ':'), allow_nan=False)


def _identity(s):
    return (s.st_dev, s.st_ino, s.st_mode, s.st_size, s.st_mtime_ns)


def _digest_fd(fd):
    os.lseek(fd, 0, os.SEEK_SET); sha = hashlib.sha256()
    while True:
        chunk = os.read(fd, 1024**2)
        if not chunk:
            return sha.hexdigest()
        sha.update(chunk)


def _canonical_directory(path, root):
    path = Path(path)
    return path.is_absolute() and root in path.parents and path.resolve(strict=True) == path


@dataclass(frozen=True)
class CompletedArchive:
    token: object
    policy_record: str
    path: str
    archive: str
    metadata_file: str
    file_identity: tuple
    metadata_file_identity: tuple
    array_identity: tuple
    metadata_identity: str
    numpy_writer: object
    zip_compressor: object
    zlib_compressor: object


class StoragePolicy:
    def __init__(self, manifest_ref, record_ref, record, root, device):
        self.manifest_ref = dict(manifest_ref); self.record_ref = dict(record_ref)
        self.record = record; self.root = root; self.device = device
        self.alias_ref = reference(root/'storage_alias.json')

    def assert_current(self):
        _ref(self.manifest_ref); _ref(self.record_ref)
        _ref(self.alias_ref)
        for path, sha in self.record['source_files'].items():
            _ref(dict(path=path,sha256=sha))
        _need(self.record['numerical_stack'] == _stack(), 'storage numerical stack changed')

    def completed(self, directory, arrays, meta, loaded):
        """Mint only after the original writer closed and load_packet completed."""
        import numpy as np
        directory = Path(directory)
        if directory.parent.name != 'public_sensor_stream' or not _canonical_directory(directory,self.root):
            return None
        if any(type(value) is not np.ndarray for value in arrays.values()):
            return None
        restored_meta, restored_arrays = loaded
        signature = array_identity(arrays)
        _need(metadata_identity(meta) == metadata_identity(restored_meta)
              and signature == array_identity(restored_arrays), 'saved original packet differs')
        source = directory/'sensor.npz'; info = directory/'sensor.json'
        _need(source.resolve(strict=True) == source and info.resolve(strict=True) == info,
              'original packet contains a symbolic link')
        before = source.stat(); info_before = info.stat()
        _need(before.st_dev == self.device and stat.S_ISREG(before.st_mode)
              and before.st_nlink == 1, 'original archive is not a closed private SSD file')
        # Fixed ZipInfo timestamps make the exact pinned writer deterministic.
        # Unsupported writers retain the original materialization route.
        with zipfile.ZipFile(source) as archive:
            entries = archive.infolist()
            if ([i.filename for i in entries] != [k+'.npy' for k in arrays]
                    or any(i.date_time != (1980,1,1,0,0,0) or i.compress_type != zipfile.ZIP_DEFLATED
                           or i.flag_bits & 1 for i in entries)):
                return None
        original = reference(source); metadata_ref = reference(info)
        _need(original['sha256'] == restored_meta['arrays_sha256'], 'original archive digest differs')
        _need(_identity(before) == _identity(source.stat())
              and _identity(info_before) == _identity(info.stat()), 'original packet changed while sealing')
        return CompletedArchive(_TOKEN, self.record_ref['sha256'], str(source), original['sha256'],
            metadata_ref['sha256'], _identity(before), _identity(info_before), signature,
            metadata_identity(meta), np.savez_compressed, zipfile._get_compressor, zlib.compressobj)

    def try_link(self, directory, arrays, meta, proof):
        """Return (reused, reason, source ref); uncertain inputs never alias."""
        import numpy as np
        directory = Path(directory)
        if proof is None:
            return False, 'no_completed_original', None
        if type(proof) is not CompletedArchive or proof.token is not _TOKEN:
            return False, 'unsupported_proof', None
        source = Path(proof.path); source_dir = source.parent
        if (proof.policy_record != self.record_ref['sha256']
                or directory.parent.name != 'derived_sensor_stream'
                or source_dir.parent.name != 'public_sensor_stream'
                or source_dir.name != directory.name
                or source_dir.parent.parent != directory.parent.parent
                or not _canonical_directory(directory,self.root)):
            return False, 'different_capture_or_path', None
        _need(_canonical_directory(source_dir,self.root), 'sealed source directory changed')
        if (proof.numpy_writer is not np.savez_compressed
                or proof.zip_compressor is not zipfile._get_compressor
                or proof.zlib_compressor is not zlib.compressobj):
            return False, 'unsupported_writer', None
        if any(type(value) is not np.ndarray for value in arrays.values()):
            return False, 'unsupported_array_type', None
        if proof.metadata_identity != metadata_identity(meta) or proof.array_identity != array_identity(arrays):
            return False, 'changed_sensor_packet', None
        self.assert_current()
        destination = directory/'sensor.npz'; metadata_file = source_dir/'sensor.json'
        source_parent_fd = destination_parent_fd = source_fd = None
        linked = False
        def unchanged():
            s = os.fstat(source_fd)
            _need(_identity(s) == proof.file_identity and stat.S_ISREG(s.st_mode), 'source archive identity changed')
            _need(_identity(os.stat(source.name,dir_fd=source_parent_fd,follow_symlinks=False)) == proof.file_identity,
                  'source archive path changed')
            _need(_digest_fd(source_fd) == proof.archive, 'source archive bytes changed')
            _need(_identity(os.stat(metadata_file,follow_symlinks=False)) == proof.metadata_file_identity
                  and reference(metadata_file)['sha256'] == proof.metadata_file, 'source metadata changed')
            return s
        try:
            source_parent_fd = os.open(source_dir,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW)
            destination_parent_fd = os.open(directory,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW)
            source_fd = os.open(source.name,os.O_RDONLY|os.O_NOFOLLOW,dir_fd=source_parent_fd)
            before = unchanged()
            _need(before.st_nlink == 1, 'original archive acquired an unexpected owner link')
            if before.st_dev != self.device or os.fstat(destination_parent_fd).st_dev != self.device:
                return False, 'different_filesystem', None
            try:
                os.link(source.name,destination.name,src_dir_fd=source_parent_fd,
                        dst_dir_fd=destination_parent_fd,follow_symlinks=False)
                linked = True
            except OSError as exc:
                unchanged()
                _need(not destination.exists() and not destination.is_symlink(), 'failed link left destination data')
                if exc.errno in _UNSUPPORTED:
                    return False, 'hardlink_unsupported_%s'%exc.errno, None
                raise
            after = unchanged()
            target = os.stat(destination.name,dir_fd=destination_parent_fd,follow_symlinks=False)
            _need(_identity(target) == proof.file_identity and after.st_nlink == target.st_nlink == 2,
                  'hardlink destination does not name the verified source')
            return True, 'exact_same_capture', dict(path=str(source),sha256=proof.archive)
        except BaseException as original_error:
            if linked:
                # A replacement entry is not ours to remove. Keep it as
                # failure evidence and preserve the original exception.
                try:
                    current = os.stat(destination.name,dir_fd=destination_parent_fd,follow_symlinks=False)
                    if ((current.st_dev,current.st_ino) == proof.file_identity[:2]
                            and stat.S_ISREG(current.st_mode)):
                        os.unlink(destination.name,dir_fd=destination_parent_fd)
                except FileNotFoundError:
                    pass
                except OSError as cleanup_error:
                    original_error.storage_cleanup_error = repr(cleanup_error)
            raise
        finally:
            for fd in (source_fd,destination_parent_fd,source_parent_fd):
                if fd is not None:
                    os.close(fd)

    def verify_readback(self, directory, arrays, meta, proof, loaded):
        """Additional reuse integrity check after the unchanged load_packet call."""
        self.assert_current()
        restored_meta, restored_arrays = loaded
        destination = Path(directory)/'sensor.npz'; source = Path(proof.path)
        _need(metadata_identity(restored_meta) == proof.metadata_identity == metadata_identity(meta)
              and array_identity(restored_arrays) == proof.array_identity == array_identity(arrays),
              'reused destination packet changed')
        _need(reference(source)['sha256'] == reference(destination)['sha256'] == proof.archive,
              'reused source or destination bytes changed during readback')
        _need(_identity(os.stat(source,follow_symlinks=False)) == proof.file_identity
              and _identity(os.stat(destination,follow_symlinks=False)) == proof.file_identity,
              'reused source or destination identity changed during readback')
        source_meta = source.with_name('sensor.json')
        _need(_identity(os.stat(source_meta,follow_symlinks=False)) == proof.metadata_file_identity
              and reference(source_meta)['sha256'] == proof.metadata_file,
              'original metadata changed during destination readback')
