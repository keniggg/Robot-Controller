"""Verify bytes and signatures only. ZIP contents and binaries never execute."""
import csv, hashlib, json, shutil, struct, subprocess, zipfile
from pathlib import Path, PurePosixPath
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
ROOT=Path(__file__).resolve().parents[1]
V=ROOT.parent
H=V/'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
WIN=V.parent.parent/'ROBUST_06H_CHAT_REVIEW_20261124T123010Z.zip'
MJB='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
MANIFEST='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a'
PIN='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08'
def require(v,name):
    if not v: raise ValueError(name)
def digest_stream(s):
    h=hashlib.sha256()
    for b in iter(lambda:s.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def sha(p):
    with Path(p).open('rb') as f:return digest_stream(f)
def read(p):return json.loads(Path(p).read_bytes())
def put(p,v):Path(p).write_text(json.dumps(v,indent=2,allow_nan=False,ensure_ascii=False)+'\n')
def csvout(p,header,rows):
    with Path(p).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)
def table(b):
    rows=[line.split('  ',1) for line in b.decode('utf-8-sig').splitlines()]
    for v,n in rows:require(len(v)==64 and not PurePosixPath(n).is_absolute() and '..' not in PurePosixPath(n).parts,n)
    require(len(rows)==len({n for _,n in rows}),'unique paths');return {n:v for v,n in rows}
def signature(base):
    mp=base/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    kp=base/'trust_anchor/release_candidate.pub';sp=base/'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json'
    require(sha(mp)==MANIFEST and sha(kp)==PIN,'identity')
    e=read(sp);claim={'manifest_sha256':MANIFEST,'domain':'SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1','purpose':'RELEASE_EVIDENCE_ONLY'}
    require(e['claim']==claim,'key purpose');Ed25519PublicKey.from_public_bytes(kp.read_bytes()).verify(bytes.fromhex(e['signature_hex']),json.dumps(claim,sort_keys=True,separators=(',',':')).encode())
    return read(mp)
def main():
    m=signature(H); members=m['members'];deps=m['dependencies']
    require(len(members)==76 and len(deps)==19,'counts')
    require(m['model_import']['expected_sha256']==MJB and not m['effective_budget'],'model scope')
    require(all(sha(H/n)==v for n,v in members.items()),'release members')
    require(all(sha(p)==v for p,v in deps.items()),'live dependency bytes')
    idx=table((H/'SHA256SUMS').read_bytes())
    require(all(sha(H/p)==v for p,v in idx.items()),'full SSD inventory')
    refs=[('H_FULL',next((H/'handoff').glob('*WINDOWS_HANDOFF.zip')),'e37f1e261382d2261f52b9d959a122f3fbdf36eae65222efbf43ce86a969087c'),
          ('H_CHAT',next((H/'handoff').glob('*CHAT_REVIEW.zip')),'999d99d3928d5c9d582a13dcbb801951c06c40556a4294b982da1e5ec47956e6'),
          ('WINDOWS_AUDIT',WIN,'dd0794c8fa7bc9569d8275966ab6e0b1f132f24d92d1698da9ab919ff2af56bb')]
    summaries=[];rows=[]
    for tag,p,digest in refs:
        require(sha(p)==digest,tag)
        with zipfile.ZipFile(p) as z:
            names=set(z.namelist());require(len(names)==len(z.infolist()),'duplicate')
            outer=table(z.read('PACKAGE_SHA256SUMS'));require(names==set(outer)|{'PACKAGE_SHA256SUMS'},'outer coverage')
            inner=table(z.read('SHA256SUMS'));n_matched=0
            for n in sorted(names):
                with z.open(n) as s:h=digest_stream(s)
                if n in outer:require(outer[n]==h,n)
                if n in inner:require(inner[n]==h,n)
                rel=n[9:] if tag=='WINDOWS_AUDIT' and n.startswith('evidence/') else (n if tag!='WINDOWS_AUDIT' and n!='PACKAGE_SHA256SUMS' else None)
                if rel:
                    require((H/rel).is_file() and sha(H/rel)==h,rel);n_matched+=1
                rows.append((tag,n,z.getinfo(n).file_size,h,rel or '',n in outer,n in inner))
            if tag=='WINDOWS_AUDIT':
                require(set(inner)<=names,'Windows inner');win_verify=json.loads(z.read('technical_verification.json'));require(win_verify['authority']=='UNBOUND' and win_verify['compiler_step_lower_bound']==2,'Windows disposition')
            summaries.append(dict(label=tag,path=str(p),sha256=digest,bytes=p.stat().st_size,entries=len(names),outer_checked=len(outer),inner_present_checked=len(set(inner)&names),match_to_parent_files=n_matched))
    csvout(ROOT/'audit/parent_zip_members.csv',['archive','member','bytes','sha256','parent_relpath','outer_checked','inner_checked'],rows)
    # Keep an individually verifiable, portable copy of the entire signed member set.
    keep=set(members)|{'release_candidate/RELEASE_CANDIDATE_MANIFEST.json','trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json','trust_anchor/EXTERNAL_RELEASE_REVIEW.json','atomic_preflight/qualification_receipt.json','admission/decision.json','inputs/06G_decision.json','atomic_preflight/one_shot_static/state108.csv','atomic_preflight/one_shot_static/fcl85.csv','fault_injection/handshake/qualified_cases.json','final_deadline/FINAL_DEADLINE_GATE.json'}
    for n in keep:
        dest=ROOT/'inputs/06H'/n;dest.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(H/n,dest);require(sha(dest)==sha(H/n),n)
    shutil.copyfile(WIN,ROOT/'inputs'/WIN.name)
    put(ROOT/'audit/windows_technical_record.json',win_verify)
    contract=read(H/'atomic_preflight/qualification_receipt.json')
    require(contract['exact_count_from_global_entry_instrumentation'] is None and contract['primary_state_mj_step_calls']==0,'historical counts')
    put(ROOT/'audit/input_identity.json',dict(status='PASS',parents=summaries,release_sha256=MANIFEST,release_signed_members=len(members),release_signed_dependencies=len(deps),live_dependency_file_hash_matches=len(deps),parent_disk_inventory=len(idx),windows_dependency_file_matches=win_verify['dependency_bytes_verified'],release_key_sha256=PIN,production_authority='UNBOUND',expected_mjb_sha256=MJB,native_builds=m['native_builds'],identities=m['identities'],theoretical_proof=m['terminal_proof'],prefix_counts=m['prefix_counts'],historical_06H={'all_contexts_steps_lower_bound':2,'exact_count':None,'primary_steps':0,'formal_trials':0},copied_06H_members=len(keep),evidence_archives_executed=0))
if __name__=='__main__':main()
