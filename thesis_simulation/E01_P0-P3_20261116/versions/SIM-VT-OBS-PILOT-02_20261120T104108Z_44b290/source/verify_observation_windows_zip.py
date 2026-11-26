"""Read back each materialized Windows member and recompute archived observations."""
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


def unpack_and_verify(zip_path, listing):
    zipped=verify(zip_path,listing)
    with tempfile.TemporaryDirectory(prefix='obs_pilot_unpacked_') as scratch:
        extract=Path(scratch)
        with zipfile.ZipFile(zip_path) as archive:
            for member in archive.infolist():
                target=extract.joinpath(*member.filename.split('/'))
                target.parent.mkdir(parents=True,exist_ok=True)
                with archive.open(member) as source,target.open('xb') as f:
                    shutil.copyfileobj(source,f)
        internal=extract/LIST_NAME
        if internal.read_bytes()!=listing.read_bytes() or internal.read_bytes()[:3]!=b'\xef\xbb\xbf':
            raise ValueError('Windows manifest bytes differ')
        entries={}
        with internal.open(encoding='utf-8-sig',newline='') as handle:
            for item in csv.DictReader(handle):
                entries[item['path']]=(int(item['bytes']),item['sha256'])
        materialized={p.relative_to(extract).as_posix() for p in extract.rglob('*') if p.is_file()}
        if materialized!=set(entries)|{LIST_NAME}:
            raise ValueError('Missing or extra extracted files')
        for path,expected in entries.items():
            if file_digest(extract/path)!=expected:
                raise ValueError('Independent extracted bytes differ: '+path)
        output={'status':'INDEPENDENT_EXTRACTION_PASS','zip':zip_path.name,'bytes':zipped['bytes'],
            'sha256':zipped['sha256'],'payload_members':len(entries),'all_archive_members':len(materialized),
            'windows_csv_utf8_bom':True,'physical_trials_reexecuted':0,'inference_reexecuted':0}
        if (extract/'raw/physical/observation_result.json').is_file():
            # The archive's basename is restored so relocated absolute evidence IDs
            # still bind to the packaged version.
            stage=extract.parent/(extract.name+'_audit')
            stage.mkdir()
            root=stage/zip_path.stem.split('Windows_手动交接_',1)[1]
            extract.rename(root)
            try:
                cmd=[sys.executable,'-B','source/audit_observation_archive.py','--root','.']
                runtime=subprocess.run(cmd,cwd=root,check=True,capture_output=True)
                audit=json.loads(runtime.stdout)
                output['archive_recompute']={k:audit[k] for k in (
                    'status','trace_rows','archive_original_frames','frames_with_detector_anchor','tracking_rows')}
            finally:
                root.rename(extract)
                stage.rmdir()
        return output


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip',type=Path)
    parser.add_argument('csv',type=Path)
    args=parser.parse_args()
    print(json.dumps(unpack_and_verify(args.zip,args.csv),ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
