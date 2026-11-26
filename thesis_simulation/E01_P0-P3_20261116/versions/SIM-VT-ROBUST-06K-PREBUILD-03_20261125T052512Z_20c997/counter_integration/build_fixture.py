"""Compile and inspect a no-model fixture. Produces no MuJoCo-linked executable."""
import hashlib,json,re,subprocess
from pathlib import Path
D=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def run(*args):return subprocess.check_output(args,text=True)
def main():
 b=D/'build';b.mkdir(exist_ok=False)
 cc='/usr/bin/x86_64-linux-gnu-gcc-9'
 flags=['-std=c11','-fno-inline','-fno-omit-frame-pointer','-g','-O0','-fno-pie','-Wall','-Wextra','-Werror']
 objs=[]
 for base in ['register_fixture','fixture_gate']:
    o=b/(base+'.o');run(cc,*flags,'-c',str(D/(base+'.c')),'-o',str(o));objs.append(str(o))
 elf=b/'register_fixture'
 run(cc,'-no-pie',*objs,'-Wl,-z,now','-Wl,-z,relro','-o',str(elf))
 imports=run('nm','-Du',str(elf))
 needed=run('readelf','-dW',str(elf))
 assert not any(k in imports+needed for k in ('mj_','libmujoco','dlopen','dlsym'))
 sym=run('nm','-S',str(elf));asm=run('objdump','-dw','--disassemble=observed_range',str(elf))
 sites={}
 for key,name in [('ready','prepared_wait'),('final_check','final_wait'),('begin','compile_begin'),('end','compile_end'),('step_body','count_body'),('main_data','primary')]:
    r=re.search(r'^([0-9a-f]+) ([0-9a-f]+) \w '+name+'$',sym,re.M)
    sites[key]=int(r[1],16)
    if key=='step_body':sites['step_end']=sites[key]+int(r[2],16)
 for key,name in [('alloc','allocate_tmp'),('step','count_body'),('free','delete_tmp')]:
    r=re.findall(r'^\s*([0-9a-f]+):[^\n]*\bcallq?\s+[0-9a-f]+ <'+name+r'>\s*\n\s*([0-9a-f]+):',asm,re.M);assert len(r)==1
    sites[key+'_call'],sites[key+'_return']=(int(x,16) for x in r[0])
 profile={'fixture_sha256':sha(elf),'fixture_src':{p.name:sha(p) for p in D.glob('*.c')},'sites':sites,'needed':needed,'imports':imports,'compiler_sha256':sha(cc),'flags':flags}
 (D/'profile.json').write_text(json.dumps(profile,indent=2)+'\n')
 (b/'calls.asm').write_text(asm+run('objdump','-dw','--disassemble=k06_verified_parent_build_grant_and_live_counter',str(elf))+run('objdump','-dw','--disassemble=main',str(elf)))
if __name__=='__main__':main()
