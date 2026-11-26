"""Optional targeted Windows supplement. Reads explicitly named local subdirectories/files only.
All source evidence is opened read-only. Will not load a model, sign a ticket or extract a ZIP into its source tree.
"""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile
import zipfile
import zlib

TARGET='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
PRIOR_SHA='048dc0063b7362c3151b4b7ed05d17958c15d5c448ceb49f49ed17cebe19695d'
PRIOR=Path(__file__).resolve().parent/'historical/mjb_search_receipt.json'
MAGIC=bytes.fromhex('31d40000080000004e000000020000007e010000')
BLOCK=1024*1024
MAX_MEMBER=2*1024**3
MAX_ARCHIVE_READ=32*1024**3
MAX_DEPTH=8
OPAQUE=('.7z','.rar','.wim','.cab','.tar','.gz','.tgz','.bz2','.xz','.vhd','.vhdx','.vmdk','.bak','.iso')

def utc():return datetime.datetime.now(datetime.timezone.utc).isoformat()

def sha256(data):return hashlib.sha256(data).hexdigest()

def scan(roots, covered, target):
    out={'started_utc':utc(),'roots':[str(r) for r in roots],'target_sha256':target,'loose_hashed':0,
         'archive_members_hashed':0,'new_archives_opened':0,'historical_archives_reused':[],
         'new_nested_member_bytes':0,'matches':[],'similar_candidates':[],'incomplete':[]}
    def gap(p,why):out['incomplete'].append({'path':str(p),'reason':str(why)})
    def process(stream, label, size, depth, member_name=None):
        member=member_name is not None
        if member and (size>MAX_MEMBER or size+out['new_nested_member_bytes']>MAX_ARCHIVE_READ):
            gap(label,'declared archive member exceeds remaining read budget');return
        prefix=stream.read(min(BLOCK,max(size,1)))
        name=(member_name if member else label).lower()
        is_archive=name.endswith(('.zip','.npz')) or prefix.startswith((b'PK\x03\x04',b'PK\x05\x06',b'PK\x07\x08'))
        copy=tempfile.TemporaryFile() if is_archive and member else None
        try:
            d=hashlib.sha256();n=0;data=prefix
            while data:
                n+=len(data)
                if n>size or (member and (n>MAX_MEMBER or n+out['new_nested_member_bytes']>MAX_ARCHIVE_READ)):
                    gap(label,'actual bytes exceed declared size or budget');return
                d.update(data)
                if copy is not None:copy.write(data)
                data=stream.read(BLOCK)
            if n!=size:
                gap(label,'short read');return
            digest=d.hexdigest();out['archive_members_hashed' if member else 'loose_hashed']+=1
            if member:out['new_nested_member_bytes']+=n
            item={'path':label,'bytes':n,'sha256':digest}
            if digest==target:out['matches'].append(item)
            elif name.endswith('.mjb') or prefix[:len(MAGIC)]==MAGIC:out['similar_candidates'].append(item)
            if is_archive:
                if digest in covered:
                    out['historical_archives_reused'].append(dict(item,prior=covered[digest]));return
                if depth>=MAX_DEPTH:
                    gap(label,'nesting budget');return
                buf=copy if copy is not None else stream
                buf.seek(0)
                with zipfile.ZipFile(buf) as z:
                    out['new_archives_opened']+=1
                    for k,entry in enumerate(z.infolist()):
                        if entry.is_dir():continue
                        ref=label+'!'+entry.filename+'[#'+str(k)+']'
                        try:
                            with z.open(entry) as f:process(f,ref,entry.file_size,depth+1,entry.filename)
                        except (OSError,EOFError,ValueError,zipfile.BadZipFile,RuntimeError,zlib.error) as e:gap(ref,e)
            elif (name.endswith(OPAQUE) or prefix.startswith((b'7z\xbc\xaf\x27\x1c',b'Rar!',b'\x1f\x8b',b'BZh',b'\xfd7zXZ\x00',b'MSCF')) or prefix[257:262]==b'ustar'):
                gap(label,'opaque container hashed as a whole; inner payload not inspected')
        finally:
            if copy is not None:copy.close()
    def indirect(s):
        return stat.S_ISLNK(s.st_mode) or bool(getattr(s,'st_file_attributes',0)&(0x400|0x1000|0x40000|0x400000))
    def visit(p):
        try:
            s=p.lstat()
            if indirect(s):gap(p,'link, reparse point or offline/recall placeholder; no hydration');return
            if stat.S_ISDIR(s.st_mode):
                for child in sorted(p.iterdir()):visit(child)
            elif stat.S_ISREG(s.st_mode):
                with p.open('rb') as f:process(f,str(p),s.st_size,0)
            else:gap(p,'not a regular file/directory');return
            t=p.lstat()
            if (s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns)!=(t.st_dev,t.st_ino,t.st_size,t.st_mtime_ns):gap(p,'source changed during review; repeat confirmation required')
        except (OSError,EOFError,ValueError,zipfile.BadZipFile,RuntimeError,zlib.error) as e:gap(p,e)
    for root in roots:visit(root)
    out['status']='MATCH_REQUIRES_SOURCE_CONFIRMATION' if out['matches'] else 'PARTIAL' if out['incomplete'] else 'NO_MATCH_IN_ENCODED_SCOPE'
    out['finished_utc']=utc()
    out['coverage_limit']='Raw regular-file bytes and new ZIP/NPZ member bytes including nested ZIP; prior exact hashes retain the old named-ZIP depth scope. External/cloud, arbitrary embedded payloads and opaque or flagged entries are outside the negative finding.'
    return out

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,action='append',required=True,help='Exact project directory or file, repeatable. Never a drive root.')
    parser.add_argument('--output',type=Path,required=True,help='New result file outside all input roots')
    args=parser.parse_args()
    if os.name!='nt':parser.error('This supplemental command is for the Windows host.')
    roots=[r.absolute() for r in args.root];output=args.output.absolute()
    for r in roots:
        if r==Path(r.anchor) or r==Path.home() or output==r or r in output.parents:parser.error('Choose bounded source roots and a separate output file.')
        if any(q!=r and q in r.parents for q in roots):parser.error('Overlapping source roots.')
        for anc in r.parents:
            if anc.exists() and getattr(anc.lstat(),'st_file_attributes',0)&0x400:parser.error('An ancestor is a reparse point; verify a physically local root.')
    if len(set(roots))!=len(roots) or output.exists():parser.error('Duplicate root or existing receipt.')
    raw=PRIOR.read_bytes()
    if sha256(raw)!=PRIOR_SHA:parser.error('Pinned historical search receipt mismatch.')
    old=json.loads(raw);assert old['mjb_sha256']==TARGET
    out=scan(roots,{r['sha256']:r['path'] for r in old['scanned']},TARGET)
    out['prior_receipt_sha256']=PRIOR_SHA
    out['scope_owner']='Windows locally available, explicitly selected supplemental roots'
    with output.open('x',encoding='utf-8') as f:json.dump(out,f,ensure_ascii=False,indent=2)
    print(out['status'],len(out['matches']),len(out['incomplete']))
if __name__=='__main__':main()
