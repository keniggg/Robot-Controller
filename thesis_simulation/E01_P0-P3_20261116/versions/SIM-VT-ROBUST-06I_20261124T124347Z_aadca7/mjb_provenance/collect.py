"""Read-only provenance and targeted external backup/index checks. No model APIs."""
import csv, hashlib, json, os, re, sys, zipfile
from datetime import datetime, timezone
from pathlib import Path
I=Path(__file__).resolve().parents[1]
V=I.parent
U=Path('/home/zhuyupei')
SSD=U/'ssd_data'
OUT=I/'mjb_provenance'
E='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
A=next(V.glob('SIM-VT-ROBUST-06A_*'))
H=next(V.glob('SIM-VT-ROBUST-06H_*'))
P=next(V.glob('SIM-VT-ROBUST-06-PREP_*'))
B=next(V.glob('SIM-VT-ROBUST-06B_*'))
def digest(p):
    d=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):d.update(b)
    return d.hexdigest()
def put(name,o):
    (OUT/name).write_text(json.dumps(o,ensure_ascii=False,indent=2)+'\n')
def identity(p):
    return dict(path=str(p),sha256=digest(p),size=p.stat().st_size,mode=oct(p.stat().st_mode & 0o7777),access='opened_read_only')
def stamp():return datetime.now(timezone.utc).isoformat()
def resource(p,k,role):
    return dict(**identity(p),field_or_line=k,role=role)
def main():
    expected=H/'atomic_preflight/qualification_receipt.json'
    exp=json.loads(expected.read_bytes())
    assert exp['mjb_sha256']==E and exp['mjb_file_required']=='inputs/frozen_stop_bench.mjb'
    src=A/'controller_integration/native_port.py'
    lines=src.read_text().splitlines()
    idx=[i+1 for i,s in enumerate(lines) if 'mj.mj_saveModel(m,None,buf)' in s]
    assert len(idx)==1
    results=[]
    for p in sorted(A.glob('controller_integration/static_*/result.json')):
        if json.loads(p.read_bytes()).get('compiled_mjb_sha256')==E:
            results.append(resource(p,'compiled_mjb_sha256','stored_digest_only'))
    assert len(results)==4 and any(r['sha256']==exp['archived_mjb_digest_source_sha256'] for r in results)
    binary=Path(exp['actual_library_path'] if 'actual_library_path' in exp else next(value for value in exp.values() if isinstance(value,str) and value.endswith('/libmujoco.so.3.2.3')))
    assert digest(binary)==exp['actual_library_sha256']
    engine=B/'native_discrete_model/upstream_3.2.3/src/engine/engine_io.c'
    files=[resource(src,f'SimulationSink.__init__.compiled_hash; mj_saveModel line {idx[0]}','historical_in_memory_digest'),resource(engine,'line 298, 687, 739-755','binary_header_definition'),resource(binary,'frozen_runtime_binary','historical_library_identity'),resource(expected,'mjb_sha256, mjb_file_required, archived_mjb_digest_source_sha256','release_requirement_and_historical_ref'),resource(P/'models/stop_bench/model.xml','static source bytes only','underlying_XML_source'),resource(P/'models/stop_bench/scene_contract.json','asset_sha256','scene_contract'),*results]
    put('evidence.json',dict(target_path=exp['mjb_file_required'],target_sha256=E,sources=files,reason='The archived function writes the serialized model into an in-memory uint8 array and returns the SHA256. Four results carry the digest. These records do not establish historical disk persistence or deletion.',sha_only_records=len(results),time=stamp()))
    ix=[]
    expathed=[]
    miss=[]
    home_roots=[U/'Desktop',U/'Documents',U/'Downloads',U/'Library',U/'.local/share/Trash/files',U/'.codex/attachments']
    record_roots=[SSD/'实验记录/Robot-Controller/maintenance',SSD/'实验记录/Robot-Controller/文档']
    mount=[Path('/mnt'),Path('/media/zhuyupei')]
    backups=[SSD/'backup',SSD/'backups',SSD/'备份',SSD/'大论文/backup',SSD/'大论文/backups',SSD/'大论文/备份',U/'backup',U/'backups',U/'备份']
    def targeted(n):
        s=n.casefold()
        return 'frozen_stop_bench' in s or '.mjb' in s or ('robust' in s and ('06' in s or 'backup' in s))
    for p in home_roots+record_roots+mount+backups:
        info=dict(path=str(p),exists=p.exists(),searched_directories=0,names_inspected=0,matched=[],exceptions=[])
        ix.append(info)
        if not p.is_dir():continue
        # Only case-relevant backup/handoff names are retained; do not open personal documents.
        for d,ds,fs in os.walk(p,followlinks=False,onerror=lambda e:info['exceptions'].append(str(e))):
            info['searched_directories']+=1
            if p in mount or p.name=='maintenance' and Path(d)==p:
                ds[:]=[s for s in ds if targeted(s) or '备份' in s or 'backup' in s.casefold()]
            info['names_inspected']+=len(fs)
            for f in fs:
                if targeted(f):info['matched'].append(str(Path(d)/f))
    for x in ix:
        for path in x['matched']:
            p=Path(path)
            if p.is_file():expathed.append(identity(p))
            else:miss.append(path)
    put('backup_locations.json',dict(time=stamp(),method='Targeted filename and backup index searches outside thesis SSD; no model or ELF loaded.',locations=ix,candidate_files=expathed,unreadable=miss,off_guest='No off-guest Windows filesystem was exposed under /mnt or /media/zhuyupei at verification time. Off-machine storage cannot be ruled out.'))
    print('provenance sources',len(files),'backup candidates',len(expathed),'targets',len(ix))
if __name__=='__main__':main()
