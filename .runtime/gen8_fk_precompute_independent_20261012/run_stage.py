import os,sys
from pathlib import Path
import alicia_grasp_modes
stage=Path.cwd()/'.runtime/gen8_fk_context_precompute_20261012/src/alicia_grasp_modes/src/alicia_grasp_modes'
alicia_grasp_modes.__path__.insert(0,str(stage))
import alicia_grasp_modes.observation_endpoint_precompute as helper
import alicia_grasp_modes.reachable_observation_views as candidate
import hashlib,json
print(json.dumps({m.__name__:{'path':m.__file__,'sha256':hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()} for m in [helper,candidate]}),flush=True)
import pytest
sys.exit(pytest.main(sys.argv[1:]))
