"""Reuse frozen collector utilities; never instantiate their ROS collectors."""
import hashlib
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONTEXT = json.loads((HERE / 'context.json').read_text())


def load(name, filename):
    p = HERE / 'vendor' / filename
    row = next(r for r in CONTEXT['source_provenance'] if r['copied_path'] == str(p))
    if hashlib.sha256(p.read_bytes()).hexdigest() != row['sha256']:
        raise RuntimeError('frozen collector source hash differs: ' + filename)
    spec = importlib.util.spec_from_file_location(name, str(p))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


legacy = load('recorder_frozen_legacy_helpers', 'legacy_capture.py')
upstream = load('recorder_frozen_upstream_helpers', 'upstream_depth.py')
geometry = load('recorder_frozen_bitmap_helpers', 'geometry_helpers.py')
