"""Build a Windows-compatible ZIP and seal the research directory after readback."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from make_windows_handoff import LIST_NAME, file_digest, make
from verify_quality_trajectory_windows import verify_extracted

READBACK = 'results/quality_trajectory_archive_readback.json'
RECEIPT = 'handoff/独立解压核验.json'
EXCLUDED_DIRS = frozenset({'.git','__pycache__','.pytest_cache','cache','pycache','.mypy_cache'})


def sources(root, exclude_handoff):
    for directory, children, files in os.walk(root, followlinks=False):
        parent = Path(directory)
        children[:] = sorted(c for c in children if c not in EXCLUDED_DIRS and
                             not (parent/c).is_symlink() and
                             not (exclude_handoff and parent==root and c=='handoff'))
        for name in sorted(files):
            item = parent/name
            if not item.is_symlink() and item.is_file() and name != 'SHA256SUMS' and item.suffix not in ('.pyc','.pyo'):
                yield item


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as handle:
        json.dump(value,handle,ensure_ascii=False,indent=2,allow_nan=False)
        handle.write('\n')


def compare_figures(root):
    baseline = root/'figures/figure_manifest.json'
    manifest = json.loads(baseline.read_bytes())
    claimed = [baseline]
    for row in manifest['figures']+manifest['screenshots']:
        claimed.extend(root/item['path'] for item in row['artifacts'])
    with tempfile.TemporaryDirectory(prefix='qualitytraj_figures_',dir='/tmp') as fresh:
        fresh_path = Path(fresh)
        env = {**os.environ,'MPLCONFIGDIR':str(fresh_path/'mpl')}
        subprocess.run([sys.executable,'-B',str(root/'source/make_quality_trajectory_figures.py'),
                        '--root',str(root),'--output',str(fresh_path/'figures')],check=True,cwd=root,env=env)
        identities, failures = [], []
        for item in claimed:
            name = item.relative_to(root)
            measured = file_digest(fresh_path/name)
            original = file_digest(item)
            if measured!=original:
                failures.append(name.as_posix())
            identities.append({'path':name.as_posix(),'bytes':original[0],'sha256':original[1],
                               'regenerated_byte_exact':measured==original})
        if failures:
            raise ValueError('Figure reconstruction mismatch: '+', '.join(failures))
    details = {'status':'INDEPENDENT_FIGURE_REBUILD_PASS','artifacts':identities,
               'simulation_or_inference_recomputed':False}
    write_json(root/'audit/figure_rebuild_receipt.json',details)
    return details


def seal(root):
    if not (root/'results/acceptance.json').is_file():
        raise ValueError('Seal requires the finalized experiment acceptance record')
    if not (root/'figures/figure_manifest.json').is_file():
        raise ValueError('Seal requires a finalized figure manifest')
    if any((root/p).exists() for p in (READBACK,RECEIPT,'SHA256SUMS')):
        raise FileExistsError('A release readback or checksum already exists')
    compare_figures(root)
    auditor = root/'source/audit_quality_trajectory_archive.py'
    finished = subprocess.run([sys.executable,'-I','-B',str(auditor),'--root',str(root)],
                              check=True,capture_output=True,cwd=root)
    write_json(root/READBACK,json.loads(finished.stdout))
    includes = sorted(item.relative_to(root).as_posix() for item in sources(root,True))
    recorded = make(root,includes,[])
    zip_path = root/'handoff'/recorded['file']
    extraction = verify_extracted(zip_path,root/'handoff'/LIST_NAME)
    write_json(root/RECEIPT,extraction)
    entire = sorted(item.relative_to(root) for item in sources(root,False))
    with (root/'SHA256SUMS').open('x',encoding='utf-8',newline='\n') as stream:
        for path in entire:
            name = path.as_posix()
            if '\n' in name or '\\' in name:
                raise ValueError('Unsupported filename in checksum list: '+name)
            stream.write(f'{file_digest(root/path)[1]}  {name}\n')
    for line in (root/'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        expected, name = line.split('  ',1)
        if expected != file_digest(root/name)[1]:
            raise ValueError('Release checksum mismatch: '+name)
    return {'status':extraction['status'],'zip':recorded['file'],'zip_bytes':recorded['bytes'],
            'zip_sha256':recorded['sha256'],'zip_payload_files':recorded['verified_payload_files'],
            'root_sha256_files':len(entire)}


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    print(json.dumps(seal(parser.parse_args().root.resolve(strict=True)),ensure_ascii=False,indent=2))
