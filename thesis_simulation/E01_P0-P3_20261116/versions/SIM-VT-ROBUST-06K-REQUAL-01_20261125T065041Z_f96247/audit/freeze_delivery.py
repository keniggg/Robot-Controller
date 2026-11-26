"""Freeze finalized technical files once, excluding self-referential archive receipts."""
from pathlib import Path
import hashlib,json
root=Path(__file__).resolve().parents[1]
hfiles={'handoff/seal.py','handoff/verify_extracted.py','handoff/README.md'}
required=('certificates/qualification_matrix.json','certificates/certificate_requalification_matrix.csv','certificates/reader_results/summary.json',
          'reports/技术总报告.md','reports/第一阶段研究工作映射.md','checks/static_04/results.json','audit/counters_before_archive.json')
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda:f.read(1<<20),b''):h.update(data)
    return h.hexdigest()
if __name__=='__main__':
    assert all((root/p).is_file() for p in required)
    members=[]
    for p in root.rglob('*'):
        n=p.relative_to(root).as_posix()
        if n=='SHA256SUMS' or (n.startswith('handoff/') and n not in hfiles):continue
        if p.is_symlink():raise ValueError('unexpected link '+n)
        if '__pycache__' in p.parts:raise ValueError('unsealed bytecode cache '+n)
        if p.is_file():members.append((n,digest(p)))
    assert hfiles <= {n for n,_ in members}
    text=''.join(h+'  '+n+'\n' for n,h in sorted(members))
    with (root/'SHA256SUMS').open('x',encoding='utf-8') as f:f.write(text)
    print(len(members),digest(root/'SHA256SUMS'))
