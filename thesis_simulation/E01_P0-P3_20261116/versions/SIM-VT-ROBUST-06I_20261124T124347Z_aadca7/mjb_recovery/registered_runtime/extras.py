"""Read production runtime copy as files only, and inspect optional thesis Git blobs as bytes."""
import csv, gzip, hashlib, io, json, os, subprocess, sys
from contextlib import ExitStack
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'repaired'))
import scan_engine as s
s.D=D
P=D.parents[3]
def main():
    runtime=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3')
    assert runtime.is_dir()
    with ExitStack() as stack:
        rec=s.Recorder(stack)
        for base,dirs,files in os.walk(runtime,followlinks=False,onerror=lambda err:rec.error(err.filename,err)):
            p=Path(base);rec.directories.writerow([str(p)])
            for n in files:
                f=p/n
                if not f.is_file():continue
                if f.is_symlink():rec.links.writerow([str(f),str(f.resolve()),'symlink'])
                rec.entry(None,-1,str(f),f.stat().st_size,lambda:f.open('rb'),True,0,f.stat().st_mode)
        cmd=['git','--no-optional-locks','-C',str(P)]
        listing=subprocess.check_output(cmd+['cat-file','--batch-all-objects','--batch-check=%(objectname) %(objecttype) %(objectsize)']).decode().splitlines()
        with (D/'git_objects.csv').open('w',newline='') as f:
            tab=csv.writer(f);tab.writerow(['object_id','object_type','size','full_sha256','has_mjb_magic'])
            for line in listing:
                oid,kind,size=line.split()
                body=subprocess.check_output(cmd+['cat-file',kind,oid]); h=hashlib.sha256(body).hexdigest()
                if h==s.EXPECT:rec.save_match(f'{P}!git:{oid}',lambda:io.BytesIO(body))
                tab.writerow([oid,kind,len(body),h,body.startswith(s.HEADER[:4])])
        s.write(D/'receipt.json',dict(runtime_root=str(runtime),runtime_counters=dict(rec.count),git_root=str(P),git_objects=len(listing),git_head=subprocess.check_output(cmd+['rev-parse','HEAD']).decode().strip(),mjb_candidates=rec.candidates,exact_matches=rec.match,exceptions=rec.err))
        print('runtime files',rec.count['loose_files'],'Git objects',len(listing),'runtime matches',len(rec.match),'errors',len(rec.err))
if __name__=='__main__':main()
