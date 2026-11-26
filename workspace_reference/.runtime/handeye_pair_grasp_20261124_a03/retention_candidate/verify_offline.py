"""Exercise the real archive entry on a /tmp copy of a closed board station."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

from archive_closed_bag import digest, verify


HERE = Path(__file__).resolve().parent
MAINT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
A = MAINT/'gen36_fault_pose_board_first_20261124_a02_s05_j1'
B = MAINT/'gen36_fault_pose_board_first_20261124_a02_s06_j5'
EXPECTED = 'c68e2f08337af6ed91401f7bc7c5d241192699a5ac0b27d26188afd6eb2af309'


def file_sha(path):
    sha=hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda:f.read(1024*1024),b''):
            sha.update(data)
    return sha.hexdigest()


def cli(left,right,codec,confirm=True):
    args=[sys.executable,'-sB',str(HERE/'archive_closed_bag.py'),str(left),str(right),'--codec',codec]
    if confirm:args+=['--predecessor-readers-finished']
    return subprocess.run(args,text=True,capture_output=True)


def main():
    work=Path(tempfile.mkdtemp(prefix='fixed-board-closed-bag-',dir='/tmp'))
    a,b=work/A.name,work/B.name
    evidence={}
    for source,target in ((A,a),(B,b)):
        target.mkdir()
        for name in ('terminal.json','archive_writer_summary.json'):
            shutil.copyfile(source/name,target/name)
    # SanStand / SSD originals are never written by this test.
    shutil.copyfile(A/'evidence.bag',a/'evidence.bag')
    src=a/'evidence.bag'
    before=(src.stat(),file_sha(src))
    assert before[1]==EXPECTED==file_sha(A/'evidence.bag')
    rejects={}
    res=cli(a,b,'zstd6',False)
    assert res.returncode==1 and 'confirm' in res.stderr
    rejects['unreleased']=res.stderr.strip()
    term=(b/'terminal.json').read_bytes()
    (b/'terminal.json').write_text('{}')
    res=cli(a,b,'zstd6')
    assert res.returncode==1 and 'lacks complete' in res.stderr
    rejects['unsealed_successor']=res.stderr.strip()
    (b/'terminal.json').write_bytes(term)
    for codec in ['zstd3','zstd6','bz2']:
        tic=time.monotonic()
        res=cli(a,b,codec)
        assert res.returncode==0, (res.returncode,res.stderr)
        r=json.loads(res.stdout)
        elapsed=time.monotonic()-tic
        assert r['original_sha256']==r['restored_sha256']==EXPECTED
        arc=Path(r['archive'])
        assert json.loads(Path(str(arc)+'.verified.json').read_text())==r
        assert r['stored_sha256']==file_sha(arc)
        assert src.stat().st_ino==before[0].st_ino and src.stat().st_mtime_ns==before[0].st_mtime_ns
        r.update(process_wall_sec=elapsed,ratio=r['stored_size']/r['original_size'])
        evidence[codec]=r
        print(codec, 'compressed',r['stored_size'],'sec',round(r['compression_sec'],3),
              'verify',round(r['readback_verification_sec'],3),'total',round(elapsed,3),flush=True)
        res=cli(a,b,codec)
        assert res.returncode==1 and 'already exists' in res.stderr
        rejects[codec+'_no_overwrite']=res.stderr.strip()
        for damage in ('truncated','trailing','wrong_source_sha'):
            friend=work/('damaged-'+codec)
            data=arc.read_bytes()
            if damage=='truncated': data=data[:-8]
            elif damage=='trailing': data+=b'X'
            friend.write_bytes(data)
            try:
                verify(friend,codec,EXPECTED if damage!='wrong_source_sha' else '0'*64,r['original_size'])
            except (OSError,ValueError,EOFError) as exc:
                rejects[codec+'_'+damage]=str(exc)
            else:
                raise AssertionError('Failed to detect '+codec+' '+damage)
            friend.unlink()
    assert file_sha(src)==EXPECTED and file_sha(A/'evidence.bag')==EXPECTED
    assert not list(a.glob('.archive-*')) and not list(a.glob('.receipt-*'))
    summary=dict(source=str(A), actual_next_closed_station=str(B),
        release_simulated_in_tmp=True, tmp_outputs=str(work),cli_exit_codes=dict(success=0,expected_rejections=1),
        receipts=evidence, rejected_cases=rejects, source_sha256_unchanged=EXPECTED,
        scripts_sha256={p.name:digest(p.read_bytes()) for p in
                        [HERE/'archive_closed_bag.py',HERE/'zstd_stream.py',Path(__file__)]})
    with (HERE/('offline_benchmark_'+work.name.rsplit('-',1)[-1]+'.json')).open('x') as out:
        json.dump(summary,out,indent=2,ensure_ascii=False)
    print('offline checks passed',work)


if __name__=='__main__':
    main()
