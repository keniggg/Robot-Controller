"""Check one of fourteen artifact bindings against an independently supplied manifest pin. Data only."""
import argparse,hashlib,json,re
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda:f.read(1024*1024),b''):h.update(data)
    return h.hexdigest()
def strict(pairs):
    if len(pairs)!=len(dict(pairs)):raise ValueError("DUPLICATE_KEY")
    return dict(pairs)
def check(folder,claim_path,trusted_hash,item_id,build):
    raw=claim_path.read_bytes()
    if not re.fullmatch('[0-9a-f]{64}',trusted_hash) or hashlib.sha256(raw).hexdigest()!=trusted_hash:
        raise ValueError('CLAIM_PIN')
    claim=json.loads(raw,object_pairs_hook=strict)
    if not build or claim['build_id']!=build or claim['scope']!='REAL_POST_BUILD_EVIDENCE' or claim['schema']!='06K/rebinding/v1' or type(claim['item_id']) is not int or claim['item_id']!=item_id:
        raise ValueError('NEW_BUILD_OR_CASE_BINDING')
    contracts=json.loads((ROOT/'certificates/binding_contracts.json').read_text(encoding='utf-8'))
    row=next(r for r in contracts if r['id']==item_id)
    if claim['historical_sha256']!=row['historical_sha256'] or digest(ROOT/row['historical_file'])!=row['historical_sha256']:
        raise ValueError('HISTORICAL_REFERENCE_CHANGED')
    if set(claim['artifacts'])!=set(row['new_artifact_roles']):raise ValueError('MISSING_OR_EXTRA_ROLE')
    trusted_root=folder.resolve()
    for name,ref in claim['artifacts'].items():
        rel=Path(ref['path'])
        if rel.is_absolute() or '..' in rel.parts:raise ValueError('ARTIFACT_PATH')
        p=trusted_root/rel
        if p.resolve()!=p or not p.is_file() or p.stat().st_size<=0 or ref['build_id']!=build or digest(p)!=ref['sha256']:
            raise ValueError('ARTIFACT_BYTES_OR_BUILD:'+name)
    return {'status':'BYTES_BOUND_FOR_TECHNICAL_REVIEW','item_id':item_id,'build_id':build,
            'proof_accepted':False,'motion_allowed':False,'requires':row['validation_owner']}
if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--folder',type=Path,required=True)
    a.add_argument('--claim',type=Path,required=True);a.add_argument('--expected-claim-sha256',required=True)
    a.add_argument('--new-build-id',required=True);a.add_argument('--item',type=int,choices=range(1,15),required=True)
    args=a.parse_args()
    try:r=check(args.folder,args.claim,args.expected_claim_sha256,args.item,args.new_build_id)
    except (ValueError,OSError,TypeError,IndexError,KeyError) as exc:r={'status':'BLOCKED','reason':str(exc)}
    print(json.dumps(r));raise SystemExit(0 if r['status']=='BYTES_BOUND_FOR_TECHNICAL_REVIEW' else 3)
