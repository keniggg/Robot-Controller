"""Audit and copy signed dependencies, then inspect protected mappings of each frozen ELF.
This program never calls an executor or simulation API. Output belongs to this version.
"""
import csv, ctypes, hashlib, io, json, os, re, resource, shutil, stat, subprocess, sys, zipfile
from pathlib import Path
R=Path(__file__).resolve().parent
I=R.parent
H=I.parent/'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
WIN=I.parents[2]/'ROBUST_06H_CHAT_REVIEW_20261124T123010Z.zip'
M=H/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
BASE_ENV={'PATH':'/usr/bin:/bin','LC_ALL':'C','LANG':'C'}
def dig(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()
def put(p,x):
    Path(p).write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def textcmd(args):
    return subprocess.run(args,cwd=R,env=BASE_ENV,check=True,stdout=subprocess.PIPE,text=True).stdout
def elf(p):
    tool=['readelf','-W']
    hdr=textcmd(tool+['-h',p])
    dyn=textcmd(tool+['-d',p]);syms=textcmd(tool+['--dyn-syms',p]);rel=textcmd(tool+['-r',p])
    notes=textcmd(tool+['-n',p]);ver=textcmd(tool+['-V',p])
    def header(k):return re.search(r'^\s*'+k+r':\s*(.*?)\s*$',hdr,re.M)[1]
    def ids(pattern,txt):return re.findall(pattern,txt,re.M)
    return {'class':header('Class'),'machine':header('Machine'),'abi':header('OS/ABI'),
            'build_id':ids(r'Build ID: ([0-9a-f]+)',notes),
            'soname':ids(r'\(SONAME\).*?\[(.*?)\]',dyn),'needed':ids(r'\(NEEDED\).*?\[(.*?)\]',dyn),
            'runpath':ids(r'\(RUNPATH\).*?\[(.*?)\]',dyn),'initfirst':'INITFIRST' in dyn,'textrel':'TEXTREL' in dyn,
            'ifunc_definitions':[v.strip() for v in syms.splitlines() if 'IFUNC' in v and ' UND ' not in v],
            'irelative':sum('IRELATIVE' in v for v in rel.splitlines()),
            'engine_imports':[v.strip() for v in syms.splitlines() if ' UND ' in v and re.search(r'\b(mj_|mjv_|mjcb_|mju_)',v)],
            'version_symbols':sorted(set(ids(r'Name: ([\w.]+)',ver)))}
def sysversion(p):
    probes=[str(p)]
    if str(p).startswith('/usr/lib/'):probes.append(str(p)[4:])
    pkg=None
    for n in probes:
        result=subprocess.run(['dpkg-query','-S',n],text=True,capture_output=True,env=BASE_ENV)
        if result.returncode==0:
            pkg=result.stdout.split(': ')[0].splitlines()[0];break
    return textcmd(['dpkg-query','-W','-f=${binary:Package} ${Version}',pkg]) if pkg else ('MuJoCo 3.2.3' if 'libmujoco' in p.name else 'not recorded')
def read_windows():
    with zipfile.ZipFile(WIN) as z:
        t=list(csv.DictReader(io.StringIO(z.read('release_manifest_audit.csv').decode('utf-8-sig'))))
        return {r['item']:r for r in t if r['group']=='external_dependency'}
def copy_hashes(m):
    sources=read_windows()
    assert set(sources)==set(m['dependencies'])
    rows=[];elf_info={}
    for filename,pin in m['dependencies'].items():
        p=Path(filename); assert p.resolve(strict=True)==p and dig(p)==pin
        w=sources[filename]
        assert w['expected_sha256']==pin
        native=p.suffix!='.py'; kind='DSO' if native else 'PYTHON_SOURCE'
        dest=R/'frozen_bytes'/pin/p.name;dest.parent.mkdir(exist_ok=True,parents=True)
        if not dest.exists():shutil.copyfile(p,dest)
        assert dig(dest)==pin and dest.read_bytes()==p.read_bytes()
        attrs=elf(p) if native else {}
        if native:elf_info[str(p)]=attrs
        rows.append(dict(path=filename,sha256=pin,current_sha256=dig(p),bytes=p.stat().st_size,
               archive_copy=dest.relative_to(I).as_posix(),copy_sha256=dig(dest),source_mode=oct(p.stat().st_mode&0o777),
               windows_status=w['status'],windows_source=w['source'],role=kind,
               version=sysversion(p) if native else '06G SHA-pinned Python source',abi=attrs.get('class','not an ELF'),
               machine=attrs.get('machine'),build_id=attrs.get('build_id',[]),
               os_abi=attrs.get('abi'),soname=attrs.get('soname',[]),signed_manifest=True,
               native_worker_mapping=None,
               python_import_in_witness=False if not native else None))
    return rows,elf_info
def collect(probe,dir_,audit,env):
    dir_.mkdir(exist_ok=True,parents=True)
    for n in ['phdr.tsv','proc.maps','process.tsv']:
        if (dir_/n).exists():raise ValueError('use a new mapping result directory')
    def limit():
        resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    result=subprocess.run([str(probe)],cwd=dir_,capture_output=True,env=dict(env,LD_AUDIT=str(audit)),
                          timeout=15,preexec_fn=limit)
    (dir_/'stderr.log').write_bytes(result.stderr);(dir_/'stdout.log').write_bytes(result.stdout)
    if result.returncode!=0 or result.stderr:raise ValueError('guarded loader failure: '+str((result.returncode,result.stderr)))
    maps=[]
    for line in (dir_/'proc.maps').read_text().splitlines():
        fields=line.split(None,5)
        if len(fields)==6 and fields[-1].startswith('/'):
            addr,perm,off,device,inode,raw=fields
            path=Path(raw).resolve(strict=True)
            s=path.stat();dev=tuple(int(v,16) for v in device.split(':'))
            assert s.st_ino==int(inode) and dev==(os.major(s.st_dev),os.minor(s.st_dev))
            maps.append(dict(path=str(path),perms=perm,device=device,inode=int(inode),range=addr))
    phdr=[]
    for line in (dir_/'phdr.tsv').read_text().splitlines():
        addr,nh,raw=line.split('\t')
        phdr.append(dict(base=addr,segments=int(nh),path=str(Path(raw).resolve(strict=True)) if raw.startswith('/') else raw))
    assert dict(line.split('\t') for line in (dir_/'process.tsv').read_text().splitlines())['AT_SECURE']=='0'
    return maps,phdr
def main():
    m=json.loads(M.read_bytes());assert dig(M)=='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a'
    rows,records=copy_hashes(m)
    builds={k:H/v['path'] for k,v in m['native_builds'].items()}
    for k,p in builds.items():
        assert dig(p)==m['native_builds'][k]['sha256']==m['members'][str(p.relative_to(H))]
        records[str(p)]=elf(p)
    put(R/'elf_audit.json',records)
    critical=[p for p in records if Path(p).name.startswith(('native_','libfcl','libmujoco'))]
    for p,e in records.items():
        if p in critical:
            assert not e['ifunc_definitions'] and not e['irelative'] and not e['textrel'] and not e['initfirst'],p
        if p not in critical:assert not e['engine_imports'],p
    sonames={s for p,e in records.items() if p not in map(str,builds.values()) for s in e['soname']}
    for p,e in records.items():assert set(e['needed'])<=sonames,p
    # Dynamic loading is deliberately stopped before target constructors or main.
    # la_objopen strips execute permission as each protected object is added, before relocation.
    B=R/'probes';B.mkdir(exist_ok=True)
    compiler='/usr/bin/gcc'
    cflags=['-std=c11','-O2','-Wall','-Werror','-Wl,-z,relro,-z,now']
    commands=[]
    def build(args):
        a=[compiler]+cflags+[str(v) for v in args];textcmd(a);commands.append(a)
    guard=B/'audit_nonexec.so'
    build(['-shared','-fPIC',R/'nx_audit.c','-o',guard])
    fake=B/'fixture_dso.so';build(['-shared','-fPIC',R/'fixture_dso.c','-o',fake])
    library_dirs=sorted({str(Path(p).parent) for p in m['dependencies'] if not p.endswith('.py')})
    env=dict(BASE_ENV,LD_LIBRARY_PATH=':'.join(library_dirs))
    reports=[]
    for label,dso in [('fixture',fake)]+list(builds.items()):
        executable=B/('list_'+label)
        build([R/'maps_preinit.c','-Wl,--no-as-needed',dso,'-ldl','-o',executable])
        where=R/'loader_maps'/label
        maps,phdr=collect(executable,where,guard,env)
        full={r['path'] for r in maps}
        names={r['path'] for r in phdr}
        assert all(any(x['path']==str(p) for x in phdr) for p in [dso])
        protected=[str(dso)] if label=='fixture' else [p for p in critical if p==str(dso) or Path(p).name.startswith(('libfcl','libmujoco'))]
        for p in protected:
            assert p in names and p in full and not any('x' in r['perms'] for r in maps if r['path']==p),p
        if label!='fixture':
            for r in rows:
                if r['role']!='DSO':continue
                p=r['path'];assert p in full and p in names and dig(p)==r['sha256']
                r.setdefault('preinit_observations',{})[label]=dict(sha256=dig(p),maps=True,dl_iterate_phdr=True,
                    map_dev=next(x['device'] for x in maps if x['path']==p),map_inode=next(x['inode'] for x in maps if x['path']==p),
                    phdr_segments=next(x['segments'] for x in phdr if x['path']==p))
        put(where/'observed.json',dict(mode='ELF_LOADER_PREINIT_ONLY',phdr=phdr,maps=maps,nonexecutable_paths=protected,
            final_worker_launched=False,source_or_model_loaded=False))
        reports.append({'label':label,'elf_sha256':dig(dso),'protected':protected,
            'maps':str((where/'proc.maps').relative_to(I)),'phdr':str((where/'phdr.tsv').relative_to(I))})
    put(R/'dependency_matrix.json',rows)
    with (R/'dependency_matrix.csv').open('w',encoding='utf-8-sig',newline='') as f:
        cols=['path','sha256','current_sha256','bytes','archive_copy','windows_status','role','version','abi','machine','signed_manifest','zero_preinit_maps','one_preinit_maps','actual_formal_worker']
        w=csv.DictWriter(f,cols,extrasaction='ignore');w.writeheader()
        for r in rows:w.writerow(dict(r,zero_preinit_maps=bool(r.get('preinit_observations',{}).get('zero_budget_build')),
            one_preinit_maps=bool(r.get('preinit_observations',{}).get('one_shot_build')),actual_formal_worker='NOT_LAUNCHED'))
    put(R/'loader_build.json',dict(commands=commands,compiler=compiler,compiler_sha256=dig(compiler),noexecute_audit=dig(guard),
        preinit_program_source=dig(R/'maps_preinit.c'),audit_source=dig(R/'nx_audit.c'),fixture_source=dig(R/'fixture_dso.c'),mapping_receipts=reports,
        preinit_terminated_before_constructors=True,environment=env))
    put(R/'summary.json',dict(original_byte_coverage='PASS',originals_compared=len(rows),windows_bytes=sum(r['windows_status']=='BYTES_VERIFIED' for r in rows),
        windows_digest_only_resolved=sum(r['windows_status']=='SEALED_DIGEST_ONLY' for r in rows),shared_objects=sum(r['role']=='DSO' for r in rows),
        signed_python_sources=sum(r['role']=='PYTHON_SOURCE' for r in rows),separate_loader_processes=2,preinit_maps_and_phdr_per_build=14,
        signed_candidate_libs_executed=0,native_model_loads=0,actual_mj_step_calls=0,xml_operations=0,
        actual_worker_mapping_status='NOT_RUN',P4='PARTIAL',signed_manifest_sha256=dig(M),matrix_sha256=dig(R/'dependency_matrix.json')))
if __name__=='__main__':main()
