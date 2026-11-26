"""Write the complete graph summary using the compact JSON encoder."""
from pathlib import Path

from .evidence import canonical, reference


def write_graph_summary(path, value):
    """Preserve the original JSON data, exclusive creation and readback."""
    raw = canonical(value) + b'\n'
    path = Path(path)
    with path.open('xb') as stream:
        stream.write(raw)
    if path.read_bytes() != raw:
        raise OSError('graph summary readback differs')
    return reference(path)
