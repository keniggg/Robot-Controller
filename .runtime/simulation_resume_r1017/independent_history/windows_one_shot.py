"""Run one hash-bound historical render session in the existing native R5 environment."""

import argparse
import hashlib
from http.client import HTTPSConnection
import json
from pathlib import Path
import re
import sys
from types import ModuleType, SimpleNamespace


HOST = '192.168.26.129'
FORMAL_PORT = 8770
DIAGNOSTIC_PORT = 8771
FRAME_COUNT = 120
FILES = {
    'gpu_wire.py': 'f3dbce43aff4dfe2b7e8474e33634d70e211d92626513b19bffbcb2fa908ac48',
    'render_wire.py': '8738cc49ac93df104d1b7d841eabe30a342ece03f2f16bc5e9a11f101beb62dc',
    'render_state.py': 'bd1676668fe9cdf2c5f1e93dfd9a4cd789f3dcaf6c60411ec1b6721532a08910',
    'windows_render_worker.py': 'c1b6496b3aab727f75c18c6738545fa64d0d268270005ec28b23c736c4c9c847',
}


def load_reviewed_worker(root):
    manifest = json.loads((root / 'reviewed_files.json').read_bytes())
    if manifest != FILES:
        raise ValueError('local R5 review manifest differs from the approved source binding')
    sources = {name: (root / name).read_bytes() for name in FILES}
    for name, raw in sources.items():
        if hashlib.sha256(raw).hexdigest() != FILES[name]:
            raise ValueError(f'approved R5 source differs: {name}')

    # Load the exact checked bytes into a private package so relative imports
    # cannot pick up a different installation or a stale bytecode cache.
    package = ModuleType('_historical_r5')
    package.__path__ = []
    sys.modules[package.__name__] = package
    for name, raw in sources.items():
        path = root / name
        module = ModuleType(f'{package.__name__}.{path.stem}')
        module.__package__ = package.__name__
        module.__file__ = str(path)
        sys.modules[module.__name__] = module
        exec(compile(raw, str(path), 'exec', dont_inherit=True), module.__dict__)
    return sys.modules[f'{package.__name__}.windows_render_worker']


def diagnostic_connection(host, port, **kwargs):
    if host != HOST or port != FORMAL_PORT:
        raise ValueError('unexpected endpoint requested by approved R5 client')
    return HTTPSConnection(HOST, DIAGNOSTIC_PORT, **kwargs)


def check_session(session, expected_id, expected_sha):
    if (session.get('session_id') != expected_id or session.get('input_manifest_sha256') != expected_sha
            or session.get('max_frames') != FRAME_COUNT or session.get('worker_files') != FILES):
        raise ValueError('independent historical discovery binding differs from the handoff')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-id', required=True)
    parser.add_argument('--input-sha256', required=True)
    parser.add_argument('--r5-root', type=Path, required=True)
    parser.add_argument('--access', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True,
                        help='fresh session output path in an existing parent directory')
    args = parser.parse_args()
    if not re.fullmatch(r'render-[0-9a-f]{32}', args.session_id):
        parser.error('invalid historical session ID')
    if not re.fullmatch(r'[0-9a-f]{64}', args.input_sha256):
        parser.error('invalid input manifest SHA256')
    if sys.platform != 'win32':
        parser.error('run this launcher in the existing native Windows R5 interpreter')
    if args.output.exists() or args.output.is_symlink() or not args.output.parent.is_dir():
        parser.error('--output requires a new path within an existing parent directory')

    worker = load_reviewed_worker(args.r5_root.resolve(strict=True))
    # Redirect the connection factory in this worker module only. Client.request
    # still owns TLS pinning, credential use, TCP_NODELAY and frame transport.
    worker.http = SimpleNamespace(client=SimpleNamespace(HTTPSConnection=diagnostic_connection))
    client = worker.Client(worker.loads(args.access.read_bytes()))
    try:
        session = client.request('/session')
        check_session(session, args.session_id, args.input_sha256)
        worker.activation(client, session, args.output, FILES, None)
    finally:
        client.close()

    result = worker.loads((args.output / 'results.json').read_bytes())
    if (result.get('session_id') != args.session_id or result.get('frames') != FRAME_COUNT
            or result.get('failure') is not None or result.get('physical_steps') != 0
            or result.get('blocked_step_attempts') != 0 or result.get('complete_task_trials') != 0):
        raise RuntimeError('historical render did not complete all 120 frames with zero steps')
    print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
