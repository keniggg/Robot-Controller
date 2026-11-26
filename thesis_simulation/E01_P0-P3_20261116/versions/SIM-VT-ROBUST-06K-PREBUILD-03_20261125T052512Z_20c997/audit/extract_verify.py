"""Extract the Windows handoff (including long paths) and verify before running anything."""
import argparse,hashlib,os,re,shutil,stat,unicodedata,zipfile
from pathlib import Path,PureWindowsPath

def extended(path):
    s=os.path.abspath(os.fspath(path))
    if os.name!='nt' or s.startswith('\\\\?\\'):return Path(s)
    return Path('\\\\?\\UNC\\'+s[2:] if s.startswith('\\\\') else '\\\\?\\'+s)
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1048576),b''):h.update(chunk)
    return h.hexdigest()

def extract(archive,destination,expected):
    archive=extended(archive);destination=extended(destination)
    if not re.fullmatch('[0-9a-f]{64}',expected) or digest(archive)!=expected:raise ValueError('ZIP_DIGEST')
    with zipfile.ZipFile(archive) as z:
        infos=z.infolist(); seen=set()
        for entry in infos:
            n=entry.filename
            parts=n.split('/')
            if (not n or '\\' in n or any(not p or p in ('.','..') or p.endswith((' ','.')) or
                PureWindowsPath(p).is_reserved() or any(ord(c)<32 or c in '<>:"|?*' for c in p) for p in parts)
                or stat.S_ISLNK(entry.external_attr>>16)):raise ValueError('INVALID_MEMBER')
            folded=unicodedata.normalize('NFC',n).casefold()
            if folded in seen:raise ValueError('DUPLICATE_MEMBER')
            seen.add(folded)
        members={}
        for line in z.read('PACKAGE_SHA256SUMS').decode('utf8').splitlines():
            m=re.fullmatch(r'([0-9a-f]{64})  (.+)',line)
            if not m or m[2] in members:raise ValueError('MEMBER_MANIFEST')
            members[m[2]]=m[1]
        if set(z.namelist())!=set(members)|{'PACKAGE_SHA256SUMS'}:raise ValueError('MEMBER_SET')
        destination.mkdir(parents=True,exist_ok=False)
        for i in infos:
            p=destination/i.filename;p.parent.mkdir(exist_ok=True,parents=True)
            with z.open(i) as src,p.open('xb') as dest:
                shutil.copyfileobj(src,dest)
            if i.filename in members and digest(p)!=members[i.filename]:raise ValueError('BAD_OUTPUT:'+i.filename)
    return len(members)
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip',type=Path);parser.add_argument('new_folder',type=Path);parser.add_argument('sha256')
    args=parser.parse_args()
    print('Verified files:',extract(args.zip,args.new_folder,args.sha256))
