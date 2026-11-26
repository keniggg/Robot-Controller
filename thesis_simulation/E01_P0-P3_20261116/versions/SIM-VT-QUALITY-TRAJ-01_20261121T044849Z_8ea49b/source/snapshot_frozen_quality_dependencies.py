"""Copy hash-pinned TRACK-01 and QUALITY-02 rule/configuration bytes for Windows inspection."""
import argparse
import hashlib
import json
from pathlib import Path

KEYS = ('tracker','tracker_config','quality','quality_config')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def snapshot(root):
    config_path = root/'configs/observation_vision.json'
    source = config_path.read_bytes()
    dependencies = json.loads(source)['dependencies']
    target = root/'source_snapshot/frozen_quality'
    selected = {}
    for key in KEYS:
        record = dependencies[key]
        archived = Path(record['path']).resolve(strict=True)
        raw = archived.read_bytes()
        if sha(raw) != record['sha256']:
            raise ValueError(f'Dependency no longer matches frozen configuration: {key}')
        selected[key] = (record, target/archived.name, raw)
    target.mkdir()
    manifest = {}
    for key,(record, archive_path, raw) in selected.items():
        with archive_path.open('xb') as stream:
            stream.write(raw)
        checksum = sha(archive_path.read_bytes())
        if checksum != record['sha256']:
            raise ValueError(f'Copied bytes do not match frozen configuration: {key}')
        manifest[key] = {'source_archived_path':record['path'],
                         'path':archive_path.relative_to(root).as_posix(),
                         'sha256':checksum,'bytes':len(raw)}
    result = {'status':'READONLY_DEPENDENCY_BYTE_IDENTITY_PASS',
              'bound_to':{'path':config_path.relative_to(root).as_posix(),'sha256':sha(source)},
              'algorithm_source_modified':False,'files':manifest}
    with (target/'provenance.json').open('x',encoding='utf-8') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2)
        stream.write('\n')
    return result


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    print(json.dumps(snapshot(parser.parse_args().root.resolve(strict=True)),ensure_ascii=False,indent=2))
