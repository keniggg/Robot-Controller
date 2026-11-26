"""Ensure the whole-chain run imports the exact staged implementation."""
import hashlib
import json
import os
from pathlib import Path

from test_remote_modes import module, base
from alicia_grasp_modes import observe_return_visual


def test_staged_production_imports_match_pretest_frozen_hashes():
    expected = json.loads(os.environ['GEN8_REVIEW_EXPECTED_IMPORTS'])
    imported = (observe_return_visual, module, base)
    for item in imported:
        path = str(Path(item.__file__).resolve())
        assert path in expected, path
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest() == expected[path]

