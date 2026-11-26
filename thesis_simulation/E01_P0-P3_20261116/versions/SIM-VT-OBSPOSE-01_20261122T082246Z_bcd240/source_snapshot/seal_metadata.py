"""Inventory upstream links without dereferencing borrowed directories into the release."""
import csv
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()

def main():
    aliases = sorted(p for p in ROOT.rglob('*') if p.is_symlink())
    ledger = ROOT / 'audit/readonly_parent_links.csv'
    with ledger.open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['alias', 'link_text', 'link_text_sha256', 'target', 'type', 'target_file_sha256'])
        for src in aliases:
            full = src.resolve(strict=True)
            raw = os.readlink(src)
            is_file = full.is_file()
            assert is_file or full.is_dir()
            writer.writerow([src.relative_to(ROOT), raw, hashlib.sha256(os.fsencode(raw)).hexdigest(),
                             full, 'file' if is_file else 'directory_reference', digest(full) if is_file else ''])
    with (ROOT / 'audit/source_lineage.csv').open(encoding='utf-8-sig', newline='') as f:
        inputs = list(csv.DictReader(f))
    parents = set()
    for row in inputs:
        p = Path(row['source_path'])
        if ROOT.parent in p.parents:
            parents.add(p.relative_to(ROOT.parent).parts[0])
    files = ['README_Windows手动交接.md', 'audit/source_lineage.csv', 'audit/readonly_parent_links.csv',
             'audit/detector_p0_receipt.json', 'audit/stop_decision.json', 'audit/figure_rebuild.json',
             'audit/init/independent_camera_settled/readback.json', 'audit/init/independent_camera_settled/observed_start.json',
             'plans/geometric_selected_pair.json', 'plans/native_selected_linear_bound/continuous_result.json',
             'raw/independent_settled/physically_settled_initial_state.json', 'raw/independent_settled/trajectory.jsonl',
             'raw/independent_settled/settling_result.json', 'configs/geometric_match_protocol.json',
             'figures/figure_manifest.json']
    files += [str(p.relative_to(ROOT)) for sub, pat in (('reports', '*.md'), ('results', '*.csv'), ('results', '*.json'),
             ('source_snapshot', '*.py')) for p in (ROOT / sub).glob(pat)]
    receipt = json.loads((ROOT / 'results/native_preparation_receipt.json').read_text())
    description = dict(task='SIM-VT-OBSPOSE-01', version=ROOT.name, parent_versions=sorted(parents),
                       input_ledger_rows=len(inputs), readonly_aliases=len(aliases), input_root=str(ROOT.parent),
                       scope='new independent preparation with physical settling; frozen endpoints; no formal A/B trial',
                       original_worker=receipt['worker'], physical_source=receipt['physical_source'],
                       decision=json.loads((ROOT/'audit/stop_decision.json').read_text()),
                       upstream_raw_by_reference=True, evidence_sha256={n:digest(ROOT/n) for n in sorted(files)})
    with (ROOT/'experiment_manifest.json').open('x',encoding='utf-8') as f:
        f.write(json.dumps(description, ensure_ascii=False, indent=2)+'\n')
    print('Inventoried', len(aliases), 'aliases and', len(files), 'primary artifacts')

if __name__ == '__main__':
    main()
