"""Portable offline review. Usage: python recheck_public_evidence.py <normal_public_recheck>
Python 3 + cryptography. Reads only JSON/JSONL/SQLite evidence, never contacts a service.
"""
import argparse,hashlib,json,sqlite3
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

TEST='TEST_SIGNING/PREBUILD04/WITNESS/v1';LOCAL='PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1';ZERO='0'*64
def canonical(obj):return json.dumps(obj,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode('utf8')
def sha(x):return hashlib.sha256(x).hexdigest()
def read(p):return json.loads(p.read_bytes())
def must(ok,why):
    if not ok: raise ValueError(why)
def key(pin,domain):
    raw=bytes.fromhex(pin['public_key_hex'])
    must(pin['domain']==domain and len(raw)==32 and sha(raw)==pin['key_fingerprint'],'PIN')
    return Ed25519PublicKey.from_public_bytes(raw)
def dbrows(path,sql,params):
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as db:return db.execute(sql,params).fetchall()
def verify(folder):
    pin=read(folder/'client/service_public_pin.json');observer=read(folder/'public_local_observer.json')
    cred=key(pin,TEST);local_key=key(observer,LOCAL)
    exchange_path=folder/'client/public_exchanges.jsonl'
    exchanges=[json.loads(line) for line in exchange_path.read_text(encoding='utf8').splitlines()]
    binding=exchanges[0]['request']['binding'];bh=sha(canonical(binding))
    report=[];seen=set();previous=None;reservation=None;prior_mono=-1
    must([e['op'] for e in exchanges[:2]]==['challenge','reserve'],'FIRST_OPERATIONS')
    for idx,x in enumerate(exchanges,1):
        req=x['request'];r=x['response'];op=x['op'];k={'challenge':'CHALLENGE','reserve':'RESERVATION','confirm':'HEAD'}[op]
        must(x['ordinal']==idx and x['request_mono_ns']>=prior_mono and x['received_mono_ns']>=x['request_mono_ns'],'ORDER')
        prior_mono=x['received_mono_ns']
        must(req['binding']==binding and r['binding_digest']==bh and r['kind']==k,'REQUEST_ASSOCIATION')
        must(all(r[f]==pin[f] for f in ('domain','service_id','ledger_id','key_fingerprint')),'WITNESS_SOURCE')
        must(x['request_utc_ns']<=r['issued_utc_ns']<=x['received_utc_ns']<r['expires_utc_ns'] and
             r['expires_utc_ns']-r['issued_utc_ns']<=pin['max_age_ns'],'FRESH_AT_ARCHIVED_RECEIPT')
        unsigned={f:v for f,v in r.items() if f!='signature'}
        cred.verify(bytes.fromhex(r['signature']),canonical(unsigned))
        must(r['client_challenge']==req['client_challenge'],'CLIENT_CHALLENGE')
        if k!='RESERVATION':
            must(req['client_challenge'] not in seen,'SESSION_CHALLENGE_REUSE');seen.add(req['client_challenge'])
        if k=='CHALLENGE':
            must(previous is None and r['sequence']==0 and r['current_event_hash']==ZERO,'INITIAL_HEAD')
            floor=req.get('floor',{'seq':0,'tip':ZERO});must(floor['seq']==0 and floor['tip']==ZERO and not r.get('proof',[]),'FRESH_FIXTURE_FLOOR')
            previous=r
        elif k=='RESERVATION':
            must(reservation is None and all(r[f]==v for f,v in binding.items()),'RESERVATION_IDENTITY')
            must(r['sequence']==previous['sequence']+1 and r['previous_event_hash']==previous['current_event_hash'],'RESERVATION_PREVIOUS')
            must(req['challenge']==previous['challenge']==r['challenge'] and req['client_challenge']==previous['client_challenge'],'SERVER_CHALLENGE')
            must(r['external_boot_epoch']==previous['external_boot_epoch'] and r['consumed_build_budget']==1 and r['consumed_step_budget']==0,'SCOPE')
            must(r['current_event_hash']==sha(canonical({f:v for f,v in unsigned.items() if f!='current_event_hash'})),'RESERVATION_HASH')
            reservation=r
        else:
            must(reservation and req['reservation_hash']==r['reservation_hash']==reservation['current_event_hash'],'HEAD_ASSOCIATION')
            must(r['external_boot_epoch']==reservation['external_boot_epoch'],'HEAD_EPOCH')
            must(r['reservation_sequence']==r['sequence']==reservation['sequence'] and r['current_event_hash']==reservation['current_event_hash']
                 and r['proof']==[],'SINGLE_RESERVATION_CHAIN')
        report.append({'ordinal':idx,'kind':k,'signature_verified':True,'request_associated':True,'valid_at_recorded_receipt':True,
            'signed_response_sha256':sha(canonical(r)),'client_challenge':req['client_challenge']})
    must(reservation==read(folder/'external_reservation.json'),'RESERVATION_COPY')
    durable=dbrows(folder/'external/witness.sqlite','SELECT receipt from reservations order by seq',[])
    must(len(durable)==1 and json.loads(durable[0][0])==reservation,'WITNESS_DB')
    events=[json.loads(row[0]) for row in dbrows(folder/'witness/witness.sqlite','SELECT receipt FROM events WHERE trial=? ORDER BY seq',[binding['trial_id']])]
    kinds=['REQUEST','BUDGET_RESERVED','PREPARED','PARENT_ACK','FINAL_CHECK','GRANT','COUNTER_ARMED','STEP_ENTRY','STEP_RETURN','COMPLETED','EXIT']
    must([e['kind'] for e in events]==kinds,'LOCAL_EVENT_SET')
    local_files=sorted((folder/'ledger').glob('*/*.committed.json'));intents=sorted((folder/'ledger').glob('*/*.intent.json'))
    must(len(local_files)==len(intents)==len(events),'LOCAL_FILE_COUNT')
    prior=ZERO;detail=[]
    for idx,(event,file,intent_file) in enumerate(zip(events,local_files,intents),1):
        intent=read(intent_file);a=event['payload']['external_binding']
        must(all(event[k]==binding[k] for k in ('request_id','trial_id','nonce')) and a['binding']==binding,'LOCAL_REQUEST')
        must(a['reservation_hash']==reservation['current_event_hash'] and a['reservation_sequence']==reservation['sequence'] and
             a['external_boot_epoch']==reservation['external_boot_epoch'] and a['service_id']==pin['service_id'] and
             a['service_key_fingerprint']==pin['key_fingerprint'] and a['external_challenge']==reservation['challenge'],'LOCAL_WITNESS_BINDING')
        must(event==read(file) and (intent['previous'],intent['kind'],intent['payload'])==(prior,event['kind'],event['payload']),'LOCAL_COMMIT')
        must(event['domain']==LOCAL and event['public_key_hex']==observer['public_key_hex'] and event['observer_identity']==observer['observer_identity'] and
             event['previous_event_hash']==prior and event['sequence']==idx,'LOCAL_CHAIN')
        h=sha(canonical({k:v for k,v in event.items() if k not in ('current_event_hash','observer_signature')}))
        must(h==event['current_event_hash'],'LOCAL_HASH')
        local_key.verify(bytes.fromhex(event['observer_signature']),LOCAL.encode()+b'\x00'+bytes.fromhex(h))
        prior=h;detail.append(dict(sequence=idx,kind=event['kind'],hash=h,signature_verified=True,matched_intent=True,matched_commit=True))
    must(events[7]['payload']['reservation_id']==events[8]['payload']['reservation_id'],'TEMPORARY_RETURN')
    capture=read(folder/'observed.json')
    must(capture['off_guest_status']=='UNBOUND' and capture['formal_budget']==0 and capture['actual_sdk_steps']==0 and capture['verified_child_proofs']==2,'NO_MODEL')
    return dict(result='PASS_INDEPENDENT_OFFLINE_SIGNATURE_CHECK_FOR_SOFTWARE_FIXTURE',public_service_pin_sha256=sha((folder/'client/service_public_pin.json').read_bytes()),
      service_public_key_fingerprint=pin['key_fingerprint'],local_observer_fingerprint=observer['key_fingerprint'],external_events=report,local_events=detail,
      counts={'challenge':1,'reservation':1,'heads':len(report)-2,'local_signatures':len(detail)},binding=binding,
      current_effective_budget=0,off_guest='UNBOUND',freshness='checked using captured per-exchange wall clock, within this single same-host software test')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--save',type=Path)
    args=p.parse_args();r=verify(args.folder)
    if args.save:
        with args.save.open('x',encoding='utf8') as f:json.dump(r,f,indent=2,ensure_ascii=False);f.write('\n')
    else:print(json.dumps(r,indent=2,ensure_ascii=False))
