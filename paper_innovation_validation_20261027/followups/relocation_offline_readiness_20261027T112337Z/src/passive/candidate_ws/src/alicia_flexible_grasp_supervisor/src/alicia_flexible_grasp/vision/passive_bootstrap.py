"""Disabled by default. Enabled branch is exclusively guarded simulation."""
from pathlib import Path

def create_runtime(config,camera_config,ros):
    if config.get('enabled') is not True:return None
    from research_paths import require_simulation,layout
    require_simulation(config)
    code=layout()[0]
    if Path(config['adapter_root']).resolve()!=code:raise ValueError('adapter_root does not match current explicit copy')
    import passive_runtime
    if Path(passive_runtime.__file__).resolve()!=code/'passive_runtime.py':raise ValueError('loaded adapter module belongs to another root')
    return passive_runtime.PassiveRuntime(config,camera_config,ros)
