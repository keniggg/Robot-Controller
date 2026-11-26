"""Independent parent-side file, CPU and process readback. No model API."""
import hashlib,json,os,platform,re,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
P2=ROOT/'source/previous'
REQ='06K-ba3d6e-build-01'
XML='c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c'
RECIPE='d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32'
SDK='78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
TOOL='cf69e14cf386f9bc74ee5d7b34eda40efff12b413bdcb6f2185cd37031da6b99'
FP={'mantissa':53,'round_nearest':1,'ftz':0,'daz':0}
def must(ok,reason):
    if not ok:raise ValueError(reason)
def canonical(x):return json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def sha(data):return hashlib.sha256(data).hexdigest()
def filehash(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def cpu():
    fields=dict((s.partition(':')[0].strip(),s.partition(':')[2].strip()) for s in Path('/proc/cpuinfo').read_text().split('\n\n')[0].splitlines())
    return {k:fields[k] for k in ('vendor_id','cpu family','model','model name','stepping','microcode','flags')}
def pid_identity(pid):
    p=Path('/proc')/str(int(pid))
    # stat field 22, after the closing parenthesis (comm can contain spaces).
    start=int((p/'stat').read_text().rsplit(')',1)[1].split()[19])
    return {'host_pid':int(pid),'start_ticks':start,'pid_ns_inode':(p/'ns/pid').stat().st_ino,
            'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            'exe_sha256':filehash(p/'exe')}
def base_environment(override=None):
    paths=dict(override or {})
    tool=json.loads((P2/'BUILD_TOOLCHAIN_IDENTITY.json').read_bytes())
    ident=tool['identity'];must(sha(canonical(ident))==TOOL,'TOOLCHAIN_IDENTITY')
    sdk=next(r for r in ident['linked_runtime_objects'] if 'libmujoco' in r['guest_path'])
    files={'xml':P2/'freeze_env/inputs/model.xml','recipe':ROOT/'source/recipe.canonical','sdk':Path(sdk['host_path'])}
    for role,want in [('xml',XML),('recipe',RECIPE),('sdk',SDK)]:
        must(filehash(paths.get(role,files[role]))==want,role.upper()+'_IDENTITY')
    for role,rec in ident['toolchain'].items():
        must(filehash(rec['realpath'])==rec['sha256'],'TOOLCHAIN_IDENTITY:'+role)
    actual=cpu()
    must(actual==ident['cpu'] and platform.machine()==ident['architecture'] and platform.release()==ident['kernel'],'CPU_IDENTITY')
    fp_path=ROOT/'build/fp_probe'
    pin=json.loads((ROOT/'build/fp_build.json').read_bytes())
    must(filehash(fp_path)==pin['elf_sha256'],'FP_PROBE_IDENTITY')
    fp=json.loads(subprocess.check_output([str(fp_path)],env={'LC_ALL':'C'}))
    must(fp==FP,'FLOAT_ENVIRONMENT')
    return {'xml':XML,'recipe':RECIPE,'sdk':SDK,'toolchain':TOOL,'cpu':sha(canonical(actual)),'float':fp}
def maps(pid):
    found=[]; base=Path('/proc')/str(pid)
    for s in (base/'maps').read_text().splitlines():
        parts=s.split(maxsplit=5)
        if len(parts)<6 or 'x' not in parts[1]:continue
        name=parts[5]
        if name in ('[vdso]','[vsyscall]'):continue
        must(name.startswith('/') and not name.endswith(' (deleted)'),'UNKNOWN_EXECUTABLE_MAPPING')
        p=base/'root'/name[1:];st=p.stat()
        major,minor=(int(x,16) for x in parts[3].split(':'))
        must((os.major(st.st_dev),os.minor(st.st_dev),st.st_ino)==(major,minor,int(parts[4])),'MAPPING_FILE_REPLACED')
        found.append({'path':name,'sha256':filehash(p),'inode':st.st_ino,'dev':parts[3]})
    return sorted(found,key=lambda x:x['path'])
