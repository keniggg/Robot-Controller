import json
import hashlib
import os
from pathlib import Path
import socket
import sys
import pytest

ATTEMPTS = []


@pytest.fixture(autouse=True)
def no_external_access(monkeypatch):
    def forbidden(*args, **kwargs):
        ATTEMPTS.append('network_or_shell')
        raise AssertionError('profile tests permit no network, ROS or shell calls')
    for name in ('connect', 'connect_ex', 'bind', 'listen', 'sendto'):
        monkeypatch.setattr(socket.socket, name, forbidden)
    monkeypatch.setattr(socket, 'create_connection', forbidden)
    monkeypatch.setattr(os, 'system', forbidden)


def pytest_sessionfinish(session, exitstatus):
    path = Path(os.environ['PROFILE_BOUNDARY_REPORT'])
    tested = next((module for module in sys.modules.values()
        if (getattr(module, '__file__', '') or '').endswith('/offline_profile_tests/test_request_preparation_profile.py')), None)
    provenance = {}
    if tested is not None:
        for name in ('P', 'base_path', 'mode_path'):
            source = getattr(tested, name)
            provenance[str(source.resolve())] = hashlib.sha256(source.read_bytes()).hexdigest()
    path.write_text(json.dumps(dict(attempts=ATTEMPTS, initialized_ROS=False,
        hardware_access=False, exitstatus=int(exitstatus), tested_files_sha256=provenance,
        load_mechanism='direct pure helper import and exact production method AST compilation'), indent=2)+'\n')
    if ATTEMPTS:
        session.exitstatus = 1
