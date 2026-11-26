"""Verify independently extracted handoff files and run two portable data-only audits."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

from make_windows_handoff import LIST_NAME, file_digest, verify


def audit_member(root, script, *args):
    cmd = [sys.executable, '-B', script, *args]
    process = subprocess.run(cmd, cwd=root, check=True, capture_output=True)
    return json.loads(process.stdout)


def inspect(zip_path, listing):
    packed = verify(zip_path, listing)
    with tempfile.TemporaryDirectory(prefix='control_handoff_extract_') as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(zip_path) as archive:
            for member in archive.infolist():
                path = root.joinpath(*member.filename.split('/'))
                path.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(member, 'r') as decompressed, path.open('xb') as materialized:
                    shutil.copyfileobj(decompressed, materialized)
        extracted_listing = root / LIST_NAME
        assert extracted_listing.read_bytes() == listing.read_bytes()
        data = list(csv.DictReader(extracted_listing.read_text(encoding='utf-8-sig').splitlines()))
        extracted = {p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}
        assert extracted == {row['path'] for row in data} | {LIST_NAME}
        for row in data:
            assert file_digest(root / row['path']) == (int(row['bytes']), row['sha256']), row['path']
        trace = audit_member(root, 'source/audit_saved_hold_trace.py',
            '--run', 'raw/hold', '--source', 'evidence/settled_snapshot.json')
        fcl = audit_member(root, 'source/audit_control_handoff_fcl.py', '--root', '.')
        assert trace['status'] == 'SEALED_TRACE_READBACK_PASS'
        assert fcl['audit_status'] == 'PASS'
        assert trace['fcl_query_count'] == fcl['native_static_triangle_fcl_query_count']
        return {'status': 'INDEPENDENT_EXTRACTION_PASS', 'zip': zip_path.name, 'bytes': zip_path.stat().st_size,
            'sha256': packed['sha256'], 'archive_members': len(extracted), 'manifest_payload_count': len(data),
            'zip_csv_sha256': packed['manifest_sha256'], 'windows_csv_utf8_bom': listing.read_bytes()[:3] == b'\xef\xbb\xbf',
            'original_version_reads_for_postextract_audits': 0, 'physical_runs': 0,
            'trace_audit': {'status': trace['status'], 'rows': trace['actual_trace_rows'], 'new_physical_steps': trace['new_physical_steps']},
            'native_fcl_archive_audit': {'status': fcl['audit_status'], 'queries': fcl['native_static_triangle_fcl_query_count']}}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip', type=Path)
    parser.add_argument('csv', type=Path)
    args = parser.parse_args()
    print(json.dumps(inspect(args.zip, args.csv), ensure_ascii=False, indent=2))
