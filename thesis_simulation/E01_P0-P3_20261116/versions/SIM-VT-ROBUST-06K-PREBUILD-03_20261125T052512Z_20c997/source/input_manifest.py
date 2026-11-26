"""Rehash only concrete inputs consumed this round and resolve subsystem inventories."""
import json,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def main():
    names=['source/consumed_inputs.json','counter_integration/consumed_inputs.json','requalification_orchestrator/consumed_inputs.json','persistent_ledger/input_manifest.json']
    used={}
    def record(path,pin,scope):
        f=Path(path).resolve(strict=True)
        actual=h(f)
        if actual!=pin:raise ValueError('CHANGED_INPUT:'+str(f))
        row=used.setdefault(str(f),{'path':str(f),'sha256':actual,'bytes':f.stat().st_size,'consumers':[]})
        row['consumers'].append(scope)
    for n in names:
        x=read(ROOT/n)
        if isinstance(x,dict):x=x.get('files',x.get('inputs'))
        for row in x:record(row.get('source') or row['path'],row['sha256'],n)
    t=read(ROOT/'source/previous/BUILD_TOOLCHAIN_IDENTITY.json')['identity']
    for k,r in t['toolchain'].items():record(r['realpath'],r['sha256'],'host_toolchain/'+k)
    for k in ['gdb','readelf','nm','objdump']:
        r=t['audit_tools_this_host'][k];record(r['path'],r['sha256'],'native_debugger_and_ELF/'+k)
    for r in t['linked_runtime_objects']:
        if r['guest_path'].endswith(('/libmujoco.so.3.2.3','/libc.so.6','/ld-linux-x86-64.so.2')):
            record(r['host_path'],r['sha256'],'SDK_and_executable_maps')
    doc={'identity':'06K-PREBUILD-03/inputs/v1','unique_paths':len(used),'files':list(used.values()),'mismatches':[],
         'inherited_frozen_source_registrations':54,'full_source_rescan':False,'archive_search':False}
    (ROOT/'PREBUILD03_INPUT_MANIFEST.json').open('x').write(json.dumps(doc,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
