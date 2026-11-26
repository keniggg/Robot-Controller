"""Small evidence contracts shared by the offline validation entry."""
from dataclasses import fields, is_dataclass
import hashlib
import json
from pathlib import Path
from collections.abc import Mapping


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def reference(path):
    path = Path(path).resolve(strict=True)
    return {'path': str(path), 'sha256': sha256_file(path)}


def checked_path(ref):
    if not isinstance(ref, dict) or not {'path', 'sha256'} <= set(ref):
        raise ValueError('source reference requires path and SHA256')
    path = Path(ref['path'])
    if not path.is_absolute() or path.resolve(strict=True) != path:
        raise ValueError('source path must be absolute and canonical')
    if sha256_file(path) != ref['sha256']:
        raise ValueError('source bytes changed: ' + str(path))
    return path


def read_json(ref):
    return json.loads(checked_path(ref).read_bytes())


def plain(value):
    """Preserve numerical values; never round evidence for repeatability."""
    if is_dataclass(value):
        return {field.name: plain(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, Mapping):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if hasattr(value, 'tolist'):
        return plain(value.tolist())
    if hasattr(value, 'item'):
        return plain(value.item())
    return value


def canonical(value):
    return json.dumps(plain(value), ensure_ascii=False, sort_keys=True,
                      separators=(',', ':'), allow_nan=False).encode('utf-8')


def digest(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def write_new(path, value):
    """Only an explicit new result file; caller owns the verified output root."""
    data = (json.dumps(plain(value), ensure_ascii=False, sort_keys=True,
                       indent=2, allow_nan=False) + '\n').encode('utf-8')
    with Path(path).open('xb') as stream:
        stream.write(data)
    if Path(path).read_bytes() != data:
        raise OSError('result readback differs')
    return reference(path)

