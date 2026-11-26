"""Verify members, extract to a distinct directory, and independently recompute the run."""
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


def verify_extracted(zip_path, listing):
    report = verify(zip_path, listing)
    with tempfile.TemporaryDirectory(prefix='pilot02_extract_') as tmp:
        root = Path(tmp)
        with zipfile.ZipFile(zip_path) as archive:
            for info in archive.infolist():
                local = root.joinpath(*info.filename.split('/'))
                local.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(info) as source, local.open('xb') as target:
                    shutil.copyfileobj(source, target)
        raw_listing = (root/LIST_NAME).read_bytes()
        if raw_listing != listing.read_bytes() or not raw_listing.startswith(b'\xef\xbb\xbf'):
            raise ValueError('The embedded and accompanying Windows listings must match with a UTF-8 BOM')
        with (root/LIST_NAME).open(encoding='utf-8-sig', newline='') as stream:
            entries = {r['path']:(int(r['bytes']),r['sha256']) for r in csv.DictReader(stream)}
        materialized = {p.relative_to(root).as_posix() for p in root.rglob('*') if p.is_file()}
        if materialized != (set(entries) | {LIST_NAME}):
            raise ValueError('Extracted manifest membership differs')
        for name, expected in entries.items():
            if file_digest(root/name) != expected:
                raise ValueError('Readback hash differs: '+name)
        manifest = json.loads((root/'manifest.json').read_bytes())
        cmd = [sys.executable,'-B','source/audit_pilot02_run.py',
               '--root','.', '--attempt', manifest['primary_attempt']]
        replay = json.loads(subprocess.run(cmd,cwd=root,check=True,capture_output=True).stdout)
        archived = root/'results/pilot02_archive_independent_readback.json'
        if replay != json.loads(archived.read_bytes()):
            raise ValueError('The extracted archive could not independently reproduce its physical/visual audit')
        vision = replay['run_vision']
        return {'status':'INDEPENDENT_EXTRACTION_AND_READBACK_PASS','zip_name':zip_path.name,
            'zip_bytes':report['bytes'],'zip_sha256':report['sha256'],'embedded_file_listing_sha256':report['manifest_sha256'],
            'payload_files_verified':len(entries),'zip_members_including_listing':len(materialized),'utf8_bom':True,
            'original_integration_steps_verified':replay['physics_steps'],'control_writes_verified':replay['control_writes'],
            'physical_new_steps_during_audit':0,'inference_during_audit':0,
            'online_frames_verified':vision['run_frames'],'online_detector_calls_verified':vision['scheduled_yolo'],
            'online_qualified_anchors_verified':vision['anchors'],'matches_authoritative_archive_readback':True}


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('zip',type=Path)
    p.add_argument('listing',type=Path)
    args = p.parse_args()
    print(json.dumps(verify_extracted(args.zip,args.listing),ensure_ascii=False,indent=2))
