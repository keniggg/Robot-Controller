"""Fingerprint existing bytes and read archive member prefixes. No simulator, XML parser or model library."""
import ast,bz2,csv,gzip,hashlib,io,json,lzma,os,shutil,stat,struct,subprocess,sys,tarfile,tempfile,time,zipfile
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
from datetime import datetime,timezone
I=Path(__file__).resolve().parents[2]; V=I.parent; SSD=V.parents[1]
D=I/'mjb_recovery/resumed'; P=I/'mjb_provenance'
EXPECT='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
HEADER=struct.pack('<5i',54321,8,78,2,382)
PREFIXES=('SIM-VT-ROBUST-06-PREP_',)+tuple('SIM-VT-ROBUST-06'+s+'_' for s in 'ABCDEFGH')
def utc():return datetime.now(timezone.utc).isoformat()
def digest(f):
    h=hashlib.sha256()
    for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def hashfile(p):
    with p.open('rb') as s:return digest(s)
def write(p,obj):p.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def kind(buf,name):
    if buf[:4] in (b'PK\x03\x04',b'PK\x05\x06',b'PK\x07\x08'):return 'ZIP'
    if buf.startswith(b'\x1f\x8b'):return 'GZIP'
    if buf[:3]==b'BZh':return 'BZIP2'
    if buf[:6]==b'\xfd7zXZ\x00':return 'XZ'
    if len(buf)>=263 and buf[257:262]==b'ustar':return 'TAR'
    return ''
def partname(p):return str(p).rsplit('!',1)[-1].split('/')[-1].lower()
def near(n):return n.endswith('.mjb') or 'frozen_stop_bench' in n or ('.mjb.' in n)
def classify(h,n,entire):
    if h.startswith(HEADER):return 'FROZEN_FORMAT_HEADER'
    if h.startswith(HEADER[:4]):return 'MJB_MAGIC_OTHER_LAYOUT'
    if near(n):return 'MJB_NAME'
    if entire:return 'FOCUS_FULL_DIGEST'
    return ''
def nphead(head):
    if not head.startswith(b'\x93NUMPY') or len(head)<12:return None
    version=head[6];hlen=struct.unpack_from('<H' if version==1 else '<I',head,8)[0]
    pos=(10 if version==1 else 12)+hlen
    if pos+20>len(head):return None
    return (pos,head[pos:pos+20])
class Recorder:
    def __init__(self,stack):
        self.seen={};self.count=Counter();self.hashes=Counter();self.err=[];self.candidates=[];self.match=[];self.countmembers=Counter()
        self.files=self.csv(stack,'files.csv.gz',['loose_path','size','mode','header_hex','decision','full_sha256'])
        self.members=self.csv(stack,'members.csv.gz',['container_canonical_path','entry_ordinal','member','size','header_hex','decision','full_sha256'])
        self.archives=self.csv(stack,'archives.csv.gz',['physical_or_virtual_archive','sha256','format','canonical_first_occurrence','entries_at_this_level','alias'])
        self.links=self.csv(stack,'links.csv.gz',['path','target','status'])
        self.directories=self.csv(stack,'directories.csv.gz',['searched_directory'])
    def csv(self,stack,name,fields):
        s=stack.enter_context(gzip.open(D/name,'wt',encoding='utf-8',newline='',compresslevel=2));w=csv.writer(s);w.writerow(fields);return w
    def error(self,path,e):
        self.err.append([str(path),str(e)])
    def save_match(self,v,op,offset=0):
        with op() as old:
            if offset:old.read(offset)
            dest=I/'inputs/frozen_stop_bench.mjb'
            if not dest.exists():
                with dest.open('xb') as f:shutil.copyfileobj(old,f,1<<20)
        with op() as old,dest.open('rb') as new:
            if offset:old.read(offset)
            while True:
                a,b=old.read(1<<20),new.read(1<<20)
                if a!=b:raise ValueError('source and copy differ')
                if not a:break
        assert hashfile(dest)==EXPECT
        self.match.append(dict(source=v,offset=offset,sha256=EXPECT,bytes=dest.stat().st_size,extracted_at=utc(),comparison='byte_for_byte_equal',source_access='read-only handles',destination=str(dest)))
    def archive(self,v,f,typ,h,focus,depth):
        if h in self.seen:
            prev,count,k=self.seen[h];self.archives.writerow([v,h,k,prev,count,'identical_container_sha256'])
            self.count['duplicate_archives']+=1;return
        if depth>16:raise ValueError('nested archive depth exceeds 16')
        self.count['unique_'+typ]+=1;num=0
        if typ=='ZIP':
            with zipfile.ZipFile(f) as z:
                infos=z.infolist()
                num=len(infos);self.seen[h]=(v,num,typ)
                for i,info in enumerate(infos):
                    self.count['zip_members']+=1
                    if info.is_dir():
                        self.members.writerow([v,i,info.filename,0,'','directory','']);continue
                    try:self.entry(v,i,info.filename,info.file_size,lambda:z.open(info),focus,depth)
                    except Exception as e:self.error(v+'!'+info.filename,e)
        elif typ=='TAR':
            with tarfile.open(fileobj=f,mode='r:') as t:
                for i,info in enumerate(t):
                    num+=1
                    if info.isfile():
                        self.entry(v,i,info.name,info.size,lambda:t.extractfile(info),focus,depth)
                    else:self.members.writerow([v,i,info.name,info.size,'','tar_special_or_dir',''])
        else:
            cls={'GZIP':gzip.GzipFile,'BZIP2':bz2.BZ2File,'XZ':lzma.LZMAFile}[typ]
            import contextlib
            def reader():
                f.seek(0);return cls(fileobj=f,mode='rb') if typ=='GZIP' else cls(f,mode='rb')
            inner=v.rsplit('/',1)[-1].rsplit('!',1)[-1].rsplit('.',1)[0]
            self.entry(v,0,inner,-1,reader,focus,depth);num=1
        self.seen[h]=(v,num,typ)
        self.archives.writerow([v,h,typ,v,num,''])
    def entry(self,parent,ordinal,name,size,op,focus,depth,mode=0):
        v=(parent+'!'+name) if parent else name
        n=partname(name)
        with op() as f:buf=f.read(512)
        typ=kind(buf,name);reason=classify(buf,n,focus)
        h='';entries=[]
        if typ or reason:
            if typ and parent:
                with op() as src,tempfile.SpooledTemporaryFile(max_size=4<<20,mode='w+b',dir=D) as temp:
                    d=hashlib.sha256()
                    for b in iter(lambda:src.read(1<<20),b''):d.update(b);temp.write(b)
                    h=d.hexdigest()
                    temp.seek(0);self.archive(v,temp,typ,h,focus,depth+1)
            else:
                with op() as src:h=digest(src)
                if typ:
                    with op() as src:self.archive(v,src,typ,h,focus,depth+1)
            self.count['full_sha256_objects']+=1
            if h==EXPECT:self.save_match(v,op)
        if typ:reason=(reason+'+' if reason else '')+typ
        if not reason:reason='EXCLUDED_BY_HEADER'
        a=nphead(buf)
        if a and a[1][:4]==HEADER[:4]:
            with op() as f:f.read(a[0]);hh=digest(f)
            self.candidates.append(dict(path=v,reason='NPY_PAYLOAD_MJB_HEADER',offset=a[0],sha256=hh))
            if hh==EXPECT:self.save_match(v,op,a[0])
        if buf[:4]==HEADER[:4] or near(n):
            self.candidates.append(dict(path=v,bytes=size,reason=reason,sha256=h,header_hex=buf[:20].hex()))
        if parent:
            self.members.writerow([parent,ordinal,name,size,buf[:20].hex(),reason,h]);self.count['regular_member_valid_reads']+=1
            self.countmembers[reason]+=1
        else:self.files.writerow([name,size,oct(mode),buf[:20].hex(),reason,h]);self.count['loose_files']+=1
def main():
    rootlist=[SSD]
    extras=D/'extra_roots.json'
    if extras.exists():rootlist+=list(map(Path,json.loads(extras.read_bytes())['search_roots']))
    start=utc()
    with ExitStack() as stack:
        r=Recorder(stack)
        for root in rootlist:
            for base,dirs,files in os.walk(root,followlinks=False,onerror=lambda e:r.error(getattr(e,'filename',root),e)):
                p=Path(base);r.directories.writerow([base])
                dirs[:]=sorted((d for d in dirs if (p/d)!=I), key=lambda x:(not x.startswith(PREFIXES), x))
                for d in list(dirs):
                    x=p/d
                    if x.is_symlink():r.links.writerow([str(x),str(x.resolve()),'directory_link_recorded']);dirs.remove(d)
                focus=any(s.startswith(PREFIXES) for s in p.parts) or p==SSD
                for fn in sorted(files):
                    f=p/fn
                    try:
                        if f.is_symlink():
                            target=f.resolve();r.links.writerow([str(f),str(target),'target_in_scope' if any(k in target.parents for k in rootlist) else 'external_not_followed'])
                            if not any(k in target.parents for k in rootlist):continue
                        st=f.stat()
                        if not stat.S_ISREG(st.st_mode):continue
                        r.entry(None,-1,str(f),st.st_size,lambda:f.open('rb'),focus,0,st.st_mode)
                    except Exception as e:r.error(str(f),e)
        write(D/'exceptions.json',r.err);write(D/'candidates.json',r.candidates);write(D/'matches.json',r.match)
        write(D/'scan_receipt.json',dict(status='RECOVERED' if r.match else 'MISSING_IN_SEARCHED_SCOPE',target_sha256=EXPECT,
            exact_matches=len(r.match),exact_candidates=r.match,header_matches=sum(c.get('header_hex','').startswith(HEADER[:4].hex()) for c in r.candidates),
            named_or_magic_candidates=len(r.candidates),same_name_candidates=[c for c in r.candidates if partname(c['path'])=='frozen_stop_bench.mjb'],
            exceptions=len(r.err),counters=dict(r.count),member_class_counts=dict(r.countmembers),start=start,end=utc(),roots=[str(p) for p in rootlist],
            focus_prefixes=PREFIXES,header=HEADER.hex(),format='Every regular file and archive member gets up to 512 initial bytes; all focus loose files/members, all archives, all plausible MJB files get bytewise SHA-256. ZIP (incl NPZ), TAR and GZIP/BZIP2/XZ examined by content. Container aliases mapped by complete SHA. NPY payload checked when header fits prefix.',
            zero_model_api_calls=0,directories='directories.csv.gz',loose_paths='files.csv.gz',archive_entries='members.csv.gz',archives='archives.csv.gz',
            scope_limit='Other arbitrary embedded buffers, non-standard/unknown containers and external/unmounted stores are not established.'))
        print(json.dumps(dict(r.count),ensure_ascii=False),len(r.err),len(r.match),flush=True)
if __name__=='__main__':main()
