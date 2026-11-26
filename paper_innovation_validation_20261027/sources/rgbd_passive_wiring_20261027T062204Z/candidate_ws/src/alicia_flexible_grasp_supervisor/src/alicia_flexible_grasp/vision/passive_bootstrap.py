"""Explicit candidate-only recorder loading. Disabled path performs no I/O."""
import importlib.util
from pathlib import Path
import sys


def create_runtime(config, camera_config, ros):
    if config.get('enabled') is not True:
        return None
    root=Path(config['adapter_root']).resolve()
    if not (root/'passive_runtime.py').is_file():
        raise ValueError('explicit isolated passive adapter unavailable')
    sys.path.insert(0,str(root))
    from passive_runtime import PassiveRuntime
    return PassiveRuntime(config,camera_config,ros)
