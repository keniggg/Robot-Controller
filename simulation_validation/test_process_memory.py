import json
import subprocess
import sys

import pytest

from .process_memory import configure, thp_disabled


def test_private_policy_readback_and_exec_inheritance(tmp_path):
    before = thp_disabled()
    default = tmp_path/'default'; default.mkdir()
    configure('default', default)
    assert thp_disabled() == before
    private = tmp_path/'private'; private.mkdir()
    configure('no_thp', private)
    assert thp_disabled() == 1
    result = subprocess.run([sys.executable, '-B', '-s', '-c',
        'from simulation_validation.process_memory import thp_disabled; print(thp_disabled())'],
        capture_output=True, text=True, check=True)
    assert result.stdout.strip() == '1'
    audit = json.loads((private/'process_memory.json').read_bytes())
    assert audit['global_policy_written'] is False
    assert audit['other_processes_modified'] is False


def test_unknown_policy_does_not_mutate_process(tmp_path):
    before = thp_disabled()
    with pytest.raises(ValueError): configure('unreviewed', tmp_path)
    assert thp_disabled() == before
    assert not (tmp_path/'process_memory.json').exists()


def test_host_process_is_refused(tmp_path, monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX', raising=False)
    before = thp_disabled()
    with pytest.raises(RuntimeError): configure('no_thp', tmp_path)
    assert thp_disabled() == before
