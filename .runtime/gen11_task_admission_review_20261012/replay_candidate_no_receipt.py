"""Replay unchanged sealed wire against candidate; no receipt may be invented.

Reuse the original callback replay verbatim except its expected failure reason:
candidate provenance may now reject earlier, but must still reject every copy.
"""
from pathlib import Path
import alicia_grasp_modes
stage=Path('.runtime/gen11_contact_compute_admission_20261012').resolve()
alicia_grasp_modes.__path__.insert(0,str(stage/'src/alicia_grasp_modes/src/alicia_grasp_modes'))
source=Path(__file__).with_name('replay.py').read_text()
old="assert out['checks'][0]['task']['reason']=='contact source predates measured recovery'"
assert source.count(old)==1
source=source.replace(old,"assert out['checks'] and all(not row['task']['ok'] for row in out['checks'])")
namespace={'__name__':'candidate_original_wire','__file__':str(Path(__file__).with_name('replay.py'))}
exec(compile(source,namespace['__file__'],'exec'),namespace)
namespace['main']()
