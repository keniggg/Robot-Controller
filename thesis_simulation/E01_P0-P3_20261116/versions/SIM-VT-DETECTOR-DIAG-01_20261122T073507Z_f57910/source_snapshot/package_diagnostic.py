"""Write and independently extract and verify a full Windows package and a compact review."""
import json, tempfile, zipfile
from pathlib import Path
from make_windows_handoff import member,list_bytes,file_digest,verify,make,paths,LIST_NAME
from verify_diagnostic import verify as verify_science

D=Path(__file__).resolve().parents[1]
OUT=D/'handoff'
def save(p,v):
    with p.open('x',encoding='utf-8') as f:
        json.dump(v,f,indent=2,ensure_ascii=False);f.write('\n')
def independent(bundle,listing,sources):
    receipt=verify(bundle,listing,sources)
    with tempfile.TemporaryDirectory(dir=OUT) as tmp:
        dst=Path(tmp)
        with zipfile.ZipFile(bundle) as z:z.extractall(dst)
        assert (dst/LIST_NAME).read_bytes()==listing.read_bytes()
        for name,path in sources.items():assert file_digest(dst/name)==file_digest(path),name
        receipt['scientific_recount']=verify_science(dst)
        assert receipt['scientific_recount']==verify_science(D)
    receipt['independent_extraction']='PASS'
    return receipt
def main():
    assert not any(OUT.iterdir())
    selection=[p.name for p in D.iterdir() if p.name not in ('handoff','SHA256SUMS')]
    skip=['results/diagnostics/runtime']
    sources=paths(D,selection,skip)
    meta=make(D,selection,skip)
    full=independent(OUT/meta['file'],OUT/LIST_NAME,sources)
    names=[n for n in sources if (
        n.startswith(('reports/','configs/','figures/thesis_png/','figures/numerical_sources/','results/visibility/'))
        or n in ('anchor_age_timeline.csv','frame_manifest.csv','detector_stage_audit.csv','contact_q2_pixel_audit.csv',
                 'latency_audit.csv','detection_score_vs_visibility.csv','audit/inputs.csv','audit/input_gate.json','audit/detector_environment.json',
                 'audit/detector_prediction_seal.json','results/mechanisms_by_frame.csv','results/diagnostic_readback.json',
                 'results/q2/offline_composition.csv','results/q2/offline_decomposition.csv','results/q2/appearance_summary.json',
                 'results/diagnostics/timing.csv','results/timing_and_history.json','source_snapshot/verify_diagnostic.py',
                 'README_Windows手动交接.md','experiment_manifest.json','figures/figure_manifest.json')
        or n.startswith('source_snapshot/') and n.endswith('.py')
        or n in ['results/q2/%04d_V1.npz'%i for i in (303,304,975,1411)])]
    chosen={n:sources[n] for n in names}
    listing=OUT/'CHAT_REVIEW_文件清单.csv'
    bundle=OUT/('CHAT_REVIEW_'+D.name+'.zip')
    entries=[]
    with zipfile.ZipFile(bundle,'x') as z:
        for n,p in chosen.items():
            length,digest=file_digest(p)
            entries.append(dict(path=n,bytes=length,sha256=digest));z.writestr(member(n),p.read_bytes())
        listing.write_bytes(list_bytes(entries));z.writestr(member(LIST_NAME),listing.read_bytes())
    assert bundle.stat().st_size<=5000000
    small=independent(bundle,listing,chosen)
    (OUT/(bundle.name+'.sha256')).write_text(small['sha256']+'  '+bundle.name+'\n')
    save(OUT/'双包独立解压回执.json',dict(verified_on='Ubuntu SSD',full=full,chat_review=small))
    checked=[*sources.values(),*(p for p in OUT.iterdir() if p.is_file())]
    with (D/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p in sorted(checked): f.write(file_digest(p)[1]+'  '+p.relative_to(D).as_posix()+'\n')
    for line in (D/'SHA256SUMS').read_text().splitlines():
        digest,n=line.split('  ',1)
        assert file_digest(D/n)[1]==digest,n
    print(json.dumps(dict(full=full['bytes'],chat=small['bytes'],checked=len(checked),full_sha256=full['sha256'],chat_sha256=small['sha256'])))
if __name__=='__main__':main()
