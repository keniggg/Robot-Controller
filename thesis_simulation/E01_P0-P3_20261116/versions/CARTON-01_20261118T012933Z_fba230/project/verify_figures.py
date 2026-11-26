"""Verify delivered scientific figures and independent rebuilds."""
import csv
import hashlib
import json
import sys
from pathlib import Path


def sha(path):
    with path.open('rb') as stream:
        h = hashlib.sha256()
        for piece in iter(lambda: stream.read(1024*1024), b''):
            h.update(piece)
    return h.hexdigest()


def main(root):
    primary = root/'figures/carton_delivery'
    secondary = root/'results/carton_figure_delivery_rebuild'
    manifest = json.loads((root/'carton_figure_manifest.json').read_text())
    with (root/'carton_data_lineage.csv').open(newline='') as stream:
        lineage = list(csv.DictReader(stream))
    assert len({t['figure_id'] for t in manifest['figures']}) == 10
    verified_sources = {}
    comparisons = []
    for figure in manifest['figures']:
        out = figure['outputs']
        assert len(out) == 2
        assert {Path(entry['path']).suffix for entry in out} == {'.pdf', '.png'}
        assert any(row['figure_id'] == figure['figure_id'] for row in lineage)
        for entry in out:
            path = Path(entry['path'])
            rebuilt = secondary/path.name
            actual_sha = sha(path)
            if actual_sha != entry['sha256'] or actual_sha != sha(rebuilt):
                raise ValueError(f'figure rebuild mismatch {path}')
            comparisons.append(dict(figure_id=figure['figure_id'],
                delivered=str(path.relative_to(root)), rebuilt=str(rebuilt.relative_to(root)), sha256=actual_sha))
        for entry in figure['inputs']:
            path = entry['path']
            if path not in verified_sources:
                verified_sources[path] = sha(Path(path))
            if verified_sources[path] != entry['sha256']:
                raise ValueError(f'source mismatch {path}')
    assert len(comparisons) == 20
    matches = dict(figure_pairs=len(comparisons), byte_identical=len(comparisons),
        unique_source_file_hashes_verified=len(verified_sources), lineage_rows=len(lineage),
        method='independent saved-data figure runs and recursive SHA256 comparison',
        comparisons=comparisons)
    with (root/'reports/figure_rebuild_validation.json').open('x') as stream:
        json.dump(matches,stream,indent=2,ensure_ascii=False)
    print(json.dumps({k:v for k,v in matches.items() if k!='comparisons'},ensure_ascii=False))


if __name__ == '__main__':
    root=Path(sys.argv[1]).resolve(strict=True)
    from storage_guard import verify
    verify(root)
    main(root)
