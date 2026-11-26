"""Test-only substitute release inventory; never valid for production."""
import json
from pathlib import Path
from persistent_ledger.store import need,sha

def check_release_fixture(ctx):
    manifest=Path(ctx['fixture_manifest'])
    raw=manifest.read_bytes()
    need(sha(raw)==ctx['bundle_hash'],'RELEASE_MANIFEST_CHANGED')
    for name,digest in json.loads(raw).items():
        need(sha((manifest.parent/name).read_bytes())==digest,'RELEASE_MEMBER_CHANGED:'+name)
