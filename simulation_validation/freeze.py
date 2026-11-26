"""Verify the prior read-only production audit and freeze validation sources.

Without --output this only reports hashes. It never updates production sources.
"""
import argparse
import json
from pathlib import Path

from .evidence import read_json, reference, sha256_file, write_new
from .isolation import WORKSPACE, _storage


def freeze(audit):
    value = read_json(reference(audit))
    if Path(value['worktree']).resolve() != WORKSPACE:
        raise ValueError('production audit belongs to a different worktree')
    production = {str((WORKSPACE / path).resolve()): expected
                  for path, expected in value['production_source_sha256'].items()}
    changed = [path for path, expected in production.items() if sha256_file(path)!=expected]
    if changed:
        raise RuntimeError('production changed since read-only audit: '+repr(changed))
    sources = dict(production)
    supplemental = {}
    # Bind any importable files outside the prior deployment inventory too;
    # canonical absolute names are required by the unchanged import auditor.
    for base in (WORKSPACE/'src', WORKSPACE/'tools', WORKSPACE/'devel/lib/python3/dist-packages'):
        for path in sorted(base.rglob('*.py')):
            canonical = str(path.resolve())
            if canonical not in sources:
                supplemental[canonical] = sha256_file(path)
    sources.update(supplemental)
    for path in sorted((WORKSPACE/'simulation_validation').rglob('*.py')):
        sources[str(path.resolve())]=sha256_file(path)
    # Private native dependencies are executable source inputs too. Binding
    # every vendored byte keeps the import audit and experiment reproducible.
    for path in sorted((WORKSPACE/'simulation_validation/_vendor').rglob('*')):
        if path.is_file():sources[str(path.resolve())]=sha256_file(path)
    for path in sorted((WORKSPACE/'simulation_validation').glob('*.html')):
        sources[str(path.resolve())]=sha256_file(path)
    for path in sorted((WORKSPACE/'simulation_validation').rglob('*.cpp')):
        sources[str(path.resolve())]=sha256_file(path)
    for pattern in ('*.hpp','*.h','SOURCES.json'):
        for path in sorted((WORKSPACE/'simulation_validation').rglob(pattern)):
            sources[str(path.resolve())]=sha256_file(path)
    binding = WORKSPACE/'simulation_validation/confirmed_robot_geometry.json'
    if binding.exists():
        sources[str(binding.resolve())]=sha256_file(binding)
    return dict(schema=1,kind='simulation_validation_source_manifest',
        canonical_source_sha256=sources, production_source_count=len(production),
        supplemental_import_source_sha256=supplemental,
        production_audit=reference(audit), production_unchanged=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--production-audit',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    value=freeze(args.production_audit)
    if args.output:
        storage,binding=_storage(args.output,'ssd')
        result=write_new(args.output,value)
        storage.validate(args.output,expected=binding)
        print(json.dumps(dict(manifest=result,sources=len(value['canonical_source_sha256'])),ensure_ascii=False))
    else:
        print(json.dumps(dict(read_only=True,production_unchanged=True,
            production_sources=value['production_source_count'],
            validation_sources=len(value['canonical_source_sha256'])-value['production_source_count'])))


if __name__=='__main__':
    main()
