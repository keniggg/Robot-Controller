"""Build the two local handoff packages and audit each in its own clean extraction."""
import csv, hashlib, json, tempfile, zipfile
from pathlib import Path
from make_windows_handoff import LIST_NAME,paths,make,verify,file_digest,member,list_bytes
from verify_release import stats

D=Path(__file__).resolve().parents[1]; OUT=D/'handoff'
def save_json(path, data):
    with path.open('x',encoding='utf-8') as f:f.write(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
def extract_check(path,manifest,sources):
    receipt=verify(path,manifest,sources)
    with tempfile.TemporaryDirectory(dir=OUT) as name:
        target=Path(name)
        with zipfile.ZipFile(path) as z:z.extractall(target)
        assert (target/LIST_NAME).read_bytes()==manifest.read_bytes()
        for key,source in sources.items():assert file_digest(target/key)==file_digest(source),key
        report=stats(target)
        assert report==stats(D)
    return {**receipt,'extracted_payload_byte_readback':'PASS','scientific_readback':report}
def small_member(name):
    path=Path(name)
    if name.startswith(('reports/','figures/thesis_png/','figures/numerical_sources/')):return True
    if name in ('README_Windows手动交接.md','experiment_manifest.json','figures/figure_manifest.json','audit/source_lineage.csv','audit/stop_decision.json','audit/figure_rebuild.json'):return True
    if name in {'audit/readonly_parent_links.csv','audit/detector_p0_receipt.json',
                'plans/geometric_selected_pair.json','plans/native_selected_linear_bound/continuous_result.json',
                'raw/independent_settled/trajectory.jsonl','raw/independent_settled/settling_result.json',
                'raw/independent_settled/physically_settled_initial_state.json',
                'audit/init/independent_camera_settled/readback.json','audit/init/independent_camera_settled/observed_start.json'}:
        return True
    if name.startswith('configs/') and path.suffix=='.json' and len(path.parts)==2:return True
    if name.startswith('results/') and len(path.parts)==2 and path.suffix in {'.csv','.json'}:return True
    if name.startswith('source_snapshot/') and len(path.parts)==2 and path.suffix=='.py':return True
    return False
def main():
    assert not list(OUT.iterdir()),'handoff already populated'
    ignore=['audit/plot_cache','audit/detector_runtime']
    with (D/'audit/readonly_parent_links.csv').open(encoding='utf-8-sig',newline='') as f:
        registered={row['alias'] for row in csv.DictReader(f)}
    assert registered=={p.relative_to(D).as_posix() for p in D.rglob('*') if p.is_symlink()}
    ignore.extend(sorted(registered))
    include=[p.name for p in D.iterdir() if p.name not in ['handoff','SHA256SUMS']]
    sources=paths(D,include,ignore)
    chosen={k:v for k,v in sources.items() if small_member(k)}
    small_path=OUT/('CHAT_REVIEW_'+D.name+'.zip')
    manifest=OUT/'CHAT_REVIEW_文件清单.csv'
    records=[]
    with zipfile.ZipFile(small_path,'x') as z:
        for n,p in chosen.items():
            length,sha=file_digest(p);records.append(dict(path=n,bytes=length,sha256=sha));z.writestr(member(n),p.read_bytes())
        listing=list_bytes(records);z.writestr(member(LIST_NAME),listing)
    assert small_path.stat().st_size<=5_000_000
    manifest.write_bytes(listing)
    small=extract_check(small_path,manifest,chosen)
    (OUT/(small_path.name+'.sha256')).write_text(small['sha256']+'  '+small_path.name+'\n')
    metadata=make(D,include,ignore)
    full=extract_check(OUT/metadata['file'],OUT/LIST_NAME,sources)
    save_json(OUT/'双包独立解压回执.json',{'environment':'Ubuntu SSD independent temporary directories, local Windows-compatible handoff', 'full':full,'chat_review':small})
    files=[*sources.values(),*(p for p in OUT.iterdir() if p.is_file())]
    total=D/'SHA256SUMS'
    with total.open('x',encoding='utf-8') as f:
        for p in sorted(files):f.write(file_digest(p)[1]+'  '+str(p.relative_to(D))+'\n')
    for line in total.read_text().splitlines():
        digest,n=line.split('  ',1);assert file_digest(D/n)[1]==digest,n
    print(json.dumps(dict(payload_files=len(sources),checksummed_files=len(files),full_bytes=full['bytes'],small_bytes=small['bytes'],full_sha256=full['sha256'],small_sha256=small['sha256'])))
if __name__=='__main__':main()
