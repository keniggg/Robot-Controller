"""Load exact mapped frozen sources, verify retained SHA, never guess by basename."""
import importlib.util
from research_paths import frozen_source,load_context
CONTEXT=load_context()

def load(name,identity):
    path=frozen_source(identity)
    spec=importlib.util.spec_from_file_location(name,str(path))
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

legacy=load('recorder_frozen_legacy_helpers','collector_legacy')
upstream=load('recorder_frozen_upstream_helpers','upstream_depth')
geometry=load('recorder_frozen_bitmap_helpers','geometry_bitmap')
