"""Read-only final identity gate. Default checks live Ubuntu inputs; --packaged requires only the complete extracted packet."""
import argparse
import json
from common import *
from tool_identity import inspect

ROOT_PINS={
    'SOURCE_FREEZE_FINAL.json':'4e836edd985dbc77cb811c607feceee469ee2a04b2cebea109b635903c519dda',
    'BUILD_TOOLCHAIN_IDENTITY.json':'01ff5afebeb5378c91327718f27e3dd63777ecfd6362dc10d88566f29f8843c4',
    'ISOLATION_FINAL_CHECK.json':'1c0f2ec1473d8962ea7035ba1a37f2a3e7e0fa5cbc91a3bcc8aa46ae958fb58a',
}
def check(packaged=False):
    src,tool,iso=[json.loads(frozen(R/k,h)) for k,h in ROOT_PINS.items()]
    require(len(src['rows'])==54 and digest(canonical(src['canonical_source_recipe']))==src['source_recipe_sha256'],'SOURCE_FREEZE')
    covered=set()
    for row in src['rows']:
        rel=row['packaged_path'];pin=row['parent_and_current_sha256'];size=row['parent_and_current_size']
        if (rel,pin) not in covered:
            frozen(R/rel,pin,size,row['role']);covered.add((rel,pin))
        if not packaged:frozen(row['original_path'],pin,size,row['role'])
    require(len(covered)==34,'SOURCE_ALIASES')
    require(digest(canonical(tool['identity']))==tool['identity_sha256'],'TOOLCHAIN_RECIPE')
    require(iso['current_probe']['version']==323 and iso['current_probe']['runtime_elf_mask']==255,'PROBE_VERSION')
    frozen(R/iso['raw_receipt'],iso['raw_receipt_sha256'])
    if not packaged:
        e=read_parent('build_isolation/environment_identity.json')['identity']
        n=inspect(e)
        for name,a in tool['identity']['audit_tools_this_host'].items():frozen(a['path'],a['sha256'],a['bytes'],'audit:'+name)
    else:n=None
    return {'result':'PASS','scope':'package readback' if packaged else 'Ubuntu live files and archived no-model probe',
            'source_rows':54,'distinct_source_bytes':34,'live_tool_records':n,'real_model_calls':0}
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--packaged',action='store_true')
    try:print(json.dumps(check(p.parse_args().packaged)))
    except (ValueError,OSError) as e:
        print(json.dumps({'result':'BLOCKED','reason':str(e)}));raise SystemExit(2)
