"""Read production ET_REL as bytes and audit metadata. Test faults use inert local fixtures only."""
import argparse,csv,hashlib,json,re,subprocess
from pathlib import Path
D=Path(__file__).resolve().parent;ROOT=D.parent
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def check(ok,why):
 if not ok:raise ValueError(why)
def run(*args):return subprocess.check_output(args,text=True)
def write_csv(path,items):
 with path.open('x',newline='') as f:
    w=csv.DictWriter(f,fieldnames=items[0].keys());w.writeheader();w.writerows(items)
def parse_reloc(elf):
 rows=[];announced=0;sec=None
 for ln in run('readelf','-rW',str(elf)).splitlines():
    h=re.match(r"Relocation section '([^']+)'.* contains (\d+) entr",ln)
    if h:sec=h[1];announced+=int(h[2]);continue
    m=re.match(r'\s*([0-9a-f]+)\s+([0-9a-f]+)\s+(R_\S+)\s+(.+)',ln)
    if m:rows.append(dict(section=sec,offset=m[1],info=m[2],type=m[3],symbol_and_addend=m[4].strip()))
 check(announced==len(rows) and rows,'RELOCATION_COUNT')
 return rows
def compare_reloc(x,y):check(x==y,'RELOCATION_MAP_CHANGED')
def compare_file(file,expected,reason):check(sha(file)==expected,reason)
def audit():
 rows=json.loads((ROOT/'counter_integration/consumed_inputs.json').read_bytes())
 e=next(r for r in rows if r['path'].endswith('strict_prospective_worker.o'));p=Path(e['path'])
 compare_file(p,e['sha256'],'REAL_ET_REL_PIN')
 hdr=run('readelf','-hW',str(p));check(bool(re.search(r'Type:\s+REL\s',hdr)),'NOT_REL')
 symbols=[]
 for ln in run('readelf','-Ws',str(p)).splitlines():
    m=re.match(r'\s*(\d+):\s*([\da-f]+)\s+(\d+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s*(.*)',ln)
    if m:symbols.append(dict(zip(('index','value','size','type','binding','visibility','section','name'),m.groups())))
 write_csv(D/'ELF_SYMBOL_AUDIT.csv',symbols)
 rel=parse_reloc(p);write_csv(D/'RELOCATION_AUDIT.csv',rel)
 asm=run('objdump','-drw',str(p));(D/'strict_ET_REL_disassembly.txt').write_text(asm)
 grant='k06_verified_parent_build_grant_and_live_counter'
 grants=[r for r in rel if grant in r['symbol_and_addend'] and r['section']=='.rela.text'];check(len(grants)==1,'GRANT_RELOCATIONS')
 check(any(s['binding']=='GLOBAL' and s['section']=='UND' and s['name']==grant for s in symbols),'UNDEFINED_GRANT')
 check('cmp    $0x1,%eax' in asm,'STRICT_RET')
 syms=run('nm','-Du',str(p)) if False else run('readelf','-dW',str(p))
 indirect=[s.strip() for s in asm.splitlines() if re.search(r'\bcallq?\s+\*',s)]
 prod=dict(sha256=e['sha256'],type='ET_REL',symbol_rows=len(symbols),all_relocations=len(rel),rela_text=sum(q['section']=='.rela.text' for q in rel),
      grant_relocations=grants,indirect_calls=indirect,dynamic_table=syms,positive_executable_generated=False,production_loaded=False,
      frozen_source_ref=next(x['path'] for x in rows if x['path'].endswith('strict_worker/build_only_worker.c')))
 (D/'readback.json').write_text(json.dumps(prod,indent=2)+'\n')
 return prod
def faults():
 f=D/'fixture';f.mkdir(exist_ok=False)
 cc='/usr/bin/x86_64-linux-gnu-gcc-9'
 # Two inert DSOs differ in a constant. No production DSO is modified or loaded.
 for i in (1,2):
    src=f/('marker%d.c'%i)
    src.write_text('const int audit_marker[] = {'+str(i)+', 0};\n')
    run(cc,'-nostdlib','-shared','-fPIC',str(src),'-o',str(f/('libmarker%d.so'%i)))
    objsrc=f/('ptr%d.c'%i);objsrc.write_text('extern const int audit_marker[]; const int * const audit_slot = &audit_marker[%d];\n'%(i-1))
    run(cc,'-c',str(objsrc),'-o',str(f/('ptr%d.o'%i)))
 profile=json.loads((ROOT/'counter_integration/profile.json').read_bytes());cases=[]
 checks=[(28,'runtime_library_replacement','MAPPED_DSO_DIGEST_CHANGED',lambda:compare_file(f/'libmarker2.so',sha(f/'libmarker1.so'),'MAPPED_DSO_DIGEST_CHANGED'),
      dict(expected_dso=sha(f/'libmarker1.so'),presented_dso=sha(f/'libmarker2.so'))),
     (29,'executable_replacement','FIXTURE_ELF_MISMATCH',lambda:compare_file(f/'libmarker1.so',profile['fixture_sha256'],'FIXTURE_ELF_MISMATCH'),
      dict(expected_elf=profile['fixture_sha256'],presented_elf=sha(f/'libmarker1.so'))),
     (30,'relocation_drift','RELOCATION_MAP_CHANGED',lambda:compare_reloc(parse_reloc(f/'ptr1.o'),parse_reloc(f/'ptr2.o')),
      dict(expected_relocations=parse_reloc(f/'ptr1.o'),presented_relocations=parse_reloc(f/'ptr2.o')))]
 for n,name,want,fn,identity in checks:
    reason=''
    try:fn()
    except ValueError as exc:reason=str(exc)
    file=f/('%02d.json'%n)
    row=dict(scope='inert fixture, pre-dispatch artifact identity binding; no dynamic model load',input=identity,reason=reason,permitted=False)
    file.write_text(json.dumps(row,indent=2)+'\n')
    cases.append(dict(id=n,name=name,expected={'reason':want},observed=row,raw=str(file.relative_to(ROOT)),**{'pass':reason==want}))
 (f/'cases.json').write_text(json.dumps(cases,indent=2)+'\n')
if __name__=='__main__':audit();faults()
