"""Map only the locally built inert marker in a no-model process and check its true mapped bytes."""
import json,os,select,subprocess,sys
from pathlib import Path
D=Path(__file__).resolve().parent;ROOT=D.parent
sys.path.insert(0,str(ROOT/'parent_supervisor'))
from identity import maps
from audit_link import compare_file,sha

def main():
 f=D/'fixture'
 # Earlier constant-only DSOs had no executable segment. Use explicit inert function fixtures here.
 area=f/'runtime';area.mkdir(exist_ok=False)
 for i in (1,2):
    src=area/('marker%d.c'%i);src.write_text('int read_test_marker(void){return %d;}\n'%i)
    subprocess.run(['/usr/bin/x86_64-linux-gnu-gcc-9','-shared','-nostdlib','-fPIC',str(src),'-o',str(area/('libmarker%d.so'%i))],check=True)
 expected=area/'libmarker1.so';replacement=area/'libmarker2.so'
 before=sha(replacement)
 # Only the small previously built constant-only image of this study is accepted by the child.
 child_code="""import ctypes,sys,os,hashlib
from pathlib import Path
f=Path(sys.argv[1])
assert f.name=='libmarker2.so' and hashlib.sha256(f.read_bytes()).hexdigest()==sys.argv[2]
h=ctypes.CDLL(str(f),mode=os.RTLD_NOW|os.RTLD_LOCAL)
print(os.getpid(),flush=True)
sys.stdin.readline()
"""
 args=['/usr/bin/bwrap','--die-with-parent','--unshare-net','--unshare-pid','--ro-bind','/','/','--proc','/proc','--dev','/dev',
       '--','/usr/bin/python3','-I','-B','-c',child_code,str(replacement),before]
 env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8'}
 with subprocess.Popen(args,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True) as proc:
    try:
       assert select.select([proc.stdout],[],[],4)[0]
       inner=int(proc.stdout.readline());q=[proc.pid];located=None
       while q:
          pid=q.pop();p=Path('/proc')/str(pid);q.extend(map(int,(p/'task'/str(pid)/'children').read_text().split()))
          if int(next(line for line in (p/'status').read_text().splitlines() if line.startswith('NSpid:')).split()[-1])!=inner:continue
          entries=maps(pid);match=[r for r in entries if r['path']==str(replacement)]
          if match:located=(pid,match,entries)
       assert located is not None
       host,matched,all_maps=located
       assert matched[0]['sha256']==before and len(matched)==1
       reason=''
       try:compare_file(Path('/proc')/str(host)/'root'/matched[0]['path'][1:],sha(expected),'MAPPED_DSO_DIGEST_CHANGED')
       except ValueError as err:reason=str(err)
       assert reason=='MAPPED_DSO_DIGEST_CHANGED'
       receipt={'case':28,'reason':reason,'expected_sha256':sha(expected),'supplied_sha256':before,'actual_mapped':matched,'pid_namespace':inner,
          'host_pid':host,'all_exec_mappings':all_maps,'new_real_sdk_loads':0,'model_calls':0,'production_file_changes':0}
    finally:proc.stdin.close()
    assert proc.wait(timeout=4)==0
 (f/'28_actual_runtime.json').write_text(json.dumps(receipt,indent=2)+'\n')
if __name__=='__main__':main()
