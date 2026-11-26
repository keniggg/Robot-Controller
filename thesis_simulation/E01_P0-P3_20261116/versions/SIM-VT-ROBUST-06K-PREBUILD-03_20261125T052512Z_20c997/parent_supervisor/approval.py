"""Receipt inspection and strictly disjoint software-fixture credentials."""
import json,sys
from pathlib import Path
from identity import ROOT,REQ,XML,RECIPE,SDK,canonical,sha,must
sys.path.insert(0,str(ROOT/'source/approval'))
from integration import inspect

FIXTURE_DOMAIN='PREBUILD03/NO_MODEL_ONLY/1'
def formal(receipt=None,trust=None,pin=None):
    try:
        obj=inspect(receipt,trust,pin)
        return {'review_status':obj['review_status'],'request_id':obj['request_id'],
                'execution':'DENY','effective_budget':0,'external_claim':obj['independently_reviewable_claim'],
                'receipt_sha256':obj['received_receipt_sha256'],'trust_state':obj['production_authority']}
    except (ValueError,TypeError,KeyError,OSError,RecursionError) as exc:
        return {'review_status':'REJECTED','reason':str(exc),'request_id':REQ,'execution':'DENY','effective_budget':0}
def fixture_check(envelope,public_key,measured,trial,nonce):
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    from cryptography.exceptions import InvalidSignature
    c=envelope['claim']
    must(c['domain']==FIXTURE_DOMAIN,'FIXTURE_DOMAIN')
    try:Ed25519PublicKey.from_public_bytes(public_key).verify(bytes.fromhex(envelope['signature']),canonical(c))
    except (InvalidSignature,ValueError):raise ValueError('FIXTURE_SIGNATURE')
    must(c['request_id']==REQ,'REQUEST_ID')
    must(c['trial_id']==trial and c['nonce']==nonce,'FIXTURE_TICKET_BINDING')
    for k in ('xml','recipe','sdk','toolchain','cpu','float'):
        must(c['identity'][k]==measured[k],{'cpu':'CPU_IDENTITY','float':'FLOAT_ENVIRONMENT'}.get(k,k.upper()+'_IDENTITY'))
    must(c['limits']=={'fixture_build':1,'fixture_edge':1,'production':0},'FIXTURE_BUDGET')
    return sha(canonical(c))
