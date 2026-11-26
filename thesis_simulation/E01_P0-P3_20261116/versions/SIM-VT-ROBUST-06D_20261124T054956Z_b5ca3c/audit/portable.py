"""Stage sealed source bytes for the Windows readback. Archive creation is local only."""
from io06d import *
import shutil
def main():
    out=ROOT/'audit/portable_inputs'
    c=V/names['C']
    full=next((c/'handoff').glob('Windows_*.zip'))
    assert sha(full)=='d70d9ff7bda3cf0cd78100c837f3b3cf8a03e68559e8af6ee3bcbd2788ab64de'
    files={full:sha(full),c/'handoff/双包独立解压回执.json':sha(c/'handoff/双包独立解压回执.json')}
    policy=get(ROOT/'settling_criteria/policy.json')
    files.update({Path(p):h for p,h in policy['origin_files'].items()})
    for name,h in get(ROOT/'thesis_draft/evidence_sources.json').items():
        p=V/name
        if p.is_file() and p.stat().st_size<=15_000_000 and name.split('/')[0]!=ROOT.name:files[p]=h
    copies=[]
    for src,expect in files.items():
        assert src.is_file() and not src.is_symlink() and sha(src)==expect,(src,expect)
        target=out/src.relative_to(V)
        target.parent.mkdir(exist_ok=True,parents=True)
        with src.open('rb') as a,target.open('xb') as b:shutil.copyfileobj(a,b)
        assert sha(target)==expect
        copies.append(dict(source=str(src),member=target.relative_to(ROOT).as_posix(),sha256=expect,bytes=target.stat().st_size))
    table('audit/portable_inputs.csv',copies)
if __name__=='__main__': main()
