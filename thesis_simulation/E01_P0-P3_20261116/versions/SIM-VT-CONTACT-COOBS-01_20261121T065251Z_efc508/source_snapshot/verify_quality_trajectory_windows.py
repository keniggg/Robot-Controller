"""Verify the QUALITY-TRAJ-01 Windows ZIP and independently read back extracted evidence."""
import argparse
import csv
import hashlib
import io
import json
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

from make_windows_handoff import LIST_NAME, file_digest, verify


def verify_extracted(zip_path, listing):
    report = verify(zip_path, listing)
    listing_data = listing.read_bytes()
    if (not listing_data.startswith(b'\xef\xbb\xbf')
            or hashlib.sha256(listing_data).hexdigest() != report['manifest_sha256']):
        raise ValueError('Windows listing changed or is missing its UTF-8 BOM')
    with io.StringIO(listing_data.decode('utf-8-sig'), newline='') as stream:
        entries = {r['path']: (int(r['bytes']), r['sha256']) for r in csv.DictReader(stream)}
    expected = set(entries) | {LIST_NAME}
    auditor = Path(__file__).resolve().with_name('audit_quality_trajectory_archive.py')
    if file_digest(auditor) != entries['source/audit_quality_trajectory_archive.py']:
        raise ValueError('Bundled auditor differs from the local trusted readback script')

    runtime = Path(__file__).resolve().with_name('audit_reference_execution.py')
    runtime_receipt = 'audit/runtime_reference_readback.json'
    verify_runtime = f'source/{runtime.name}' in entries
    if verify_runtime and file_digest(runtime) != entries[f'source/{runtime.name}']:
        raise ValueError('Bundled runtime auditor differs from the local readback script')

    with tempfile.TemporaryDirectory(prefix='qualitytraj01_extract_') as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(zip_path) as archive:
            if set(archive.namelist()) != expected or len(archive.infolist()) != len(expected):
                raise ValueError('ZIP membership changed before independent extraction')
            for name in sorted(expected):
                target = root.joinpath(*name.split('/'))
                target.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(name) as source, target.open('xb') as destination:
                    shutil.copyfileobj(source, destination)
        extracted = {f.relative_to(root).as_posix() for f in root.rglob('*') if f.is_file()}
        if extracted != expected or (root / LIST_NAME).read_bytes() != listing_data:
            raise ValueError('Extracted listing or file membership differs')
        for name, identity in entries.items():
            if file_digest(root / name) != identity:
                raise ValueError('Extracted byte count or SHA-256 differs: ' + name)
        if file_digest(zip_path) != (report['bytes'], report['sha256']):
            raise ValueError('ZIP changed during verification')

        cmd = [sys.executable, '-I', '-B', str(auditor), '--root', str(root)]
        reality = json.loads(subprocess.run(cmd, cwd=root, check=True, capture_output=True).stdout)
        recorded = json.loads((root / 'results/quality_trajectory_archive_readback.json').read_bytes())
        if reality != recorded or reality['status'] != 'QUALITY_TRAJECTORY_ARCHIVE_READBACK_PASS':
            raise ValueError('Independent ZIP readback differs from the recorded evidence audit')
        if verify_runtime:
            command = [sys.executable, '-I', '-B', str(runtime), '--root', str(root)]
            executed = json.loads(subprocess.run(command, cwd=root, check=True, capture_output=True).stdout)
            if (executed.get('status') != 'NATIVE_TO_EXECUTION_ARCHIVE_READBACK_COMPLETE'
                    or executed != json.loads((root/runtime_receipt).read_bytes())):
                raise ValueError('Runtime execution under extracted root differs from recorded receipts')
        return {
            'status': 'INDEPENDENT_EXTRACTION_AND_READBACK_PASS',
            'zip_name': zip_path.name,
            'zip_bytes': report['bytes'],
            'zip_sha256': report['sha256'],
            'embedded_file_listing_sha256': report['manifest_sha256'],
            'payload_files_verified': len(entries),
            'zip_members_including_listing': len(extracted),
            'utf8_bom': True,
            'readback_matches_archived_evidence': True,
            'runtime_reference_readback_matched': verify_runtime,
            'archive_readback': reality,
        }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip', type=Path)
    parser.add_argument('listing', type=Path)
    args = parser.parse_args()
    print(json.dumps(verify_extracted(args.zip, args.listing), ensure_ascii=False, indent=2))
