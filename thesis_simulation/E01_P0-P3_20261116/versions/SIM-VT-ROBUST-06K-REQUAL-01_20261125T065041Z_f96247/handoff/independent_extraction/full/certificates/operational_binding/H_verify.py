"""Read-only replay of a signed software witness. No hardware or simulator dependency."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trust_anchor.codec import *
from independent_observer.frozen_numeric import check_successor,fcl_report
NAMES=['PREPARED','PARENT_ACKED','NATIVE_STEP_ENTERED','STEP_RETURNED','STOP_LATCHED','POST_AUDITED','OS_WAIT_STATUS']
FREEZE_PIN='5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833'
def packet_metrics(packet,freeze):
    must(packet['identities']==freeze['identities'] and packet['reference']==freeze['reference'],'frozen model or reference')
    must(packet['stop_latched'] is True and type(packet['queue_depth']) is int and packet['queue_depth']==0,'STOP/HOLD')
    must(all(type(packet[k]) is int and packet[k]==1 for k in ['calls_entered','calls_returned']),'single event budget')
    p0,p1=[bytes.fromhex(packet[k]) for k in ['pre_hex','post_hex']]
    state=check_successor(freeze,p0,p1);must(state['passed'],'; '.join(state['errors']))
    out={'state':state}
    for prefix,h in [('pre',sha(p0)),('post',sha(p1))]:
        audit=fcl_report({'state_sha256':h,'pairs':packet[prefix+'_fcl']},h,freeze,prefix=='pre')
        must(audit['minimum_m']>=freeze['local_clearance_lower_m'],'local clearance')
        out[prefix+'_fcl']=audit
    return out
def events_check(events,res,packet):
    must([e['event'] for e in events]==NAMES,'event count or sequence')
    prev='0'*64;t=0
    for i,e in enumerate(events):
        fields=dict(e);link=fields.pop('sha256')
        pid=res['parent_pid'] if i in (1,6) else res['worker_pid']
        must(e['sender_pid']==pid and e['seq']==i and e['previous_sha256']==prev and e['monotonic_ns']>=t and sha(canonical(fields))==link,'event origin or chain')
        t=e['monotonic_ns'];prev=link
    p=[e['payload'] for e in events];mh=sha(bytes.fromhex(packet['pre_hex']));fh=sha(canonical(packet['pre_fcl']))
    for i in (0,1):must(p[i]['pre_state_sha256']==mh and p[i]['pre_fcl_sha256']==fh,'PREPARED/parent ACK does not match evidence')
    stamps=[(0,'prepared_ns'),(1,'parent_ack_ns'),(2,'final_gate_ns'),(2,'ticket_verified_ns'),(2,'step_enter_ns'),(3,'step_return_ns'),(4,'stop_latched_ns')]
    values=[p[i][k] for i,k in stamps]
    must(all(type(x) is int and 0<x<=events[i]['monotonic_ns'] for x,(i,_) in zip(values,stamps)),'clock source')
    a,b,c,d,e,f,g=values
    must(a<=b<=min(c,d)<=max(c,d)<=e<=f<=g,'clock order')
    must(p[5]['packet_sha256']==sha(canonical(packet)) and p[6]['exitcode']==0,'post digest or OS exit')
    return prev
def readback(directory,freeze_path,pk,pin):
    directory=Path(directory);raw=Path(freeze_path).read_bytes();must(sha(raw)==FREEZE_PIN,'freeze digest');f=read_json(raw)
    resenv=read_json((directory/'reservation.json').read_bytes());claim=verify(resenv,pk,pin,RESERVE)
    seal=verify(read_json((directory/'attestation.json').read_bytes()),pk,pin,TEST)
    must(seal['verdict']=='SOFTWARE_SUBSTITUTE_WITNESSED' and seal['reservation_sha256']==sha(canonical(resenv)) and seal['freeze_sha256']==claim['freeze_sha256']==sha(raw) and seal['native_calls']==0,'software evidence validity')
    evbytes=(directory/'events.jsonl').read_bytes();ev=[read_json(line) for line in evbytes.splitlines()]
    packet=read_json((directory/'packet.json').read_bytes());metrics=packet_metrics(packet,f)
    must(events_check(ev,claim,packet)==seal['last_event_sha256'] and sha(evbytes)==seal['events_sha256'] and seal['metrics']==metrics and seal['packet_sha256']==sha(canonical(packet)),'attestation evidence mismatch')
    return {'verdict':seal['verdict'],'events':len(ev),'freeze_sha256':sha(raw),'source_trial':claim['trial_id'],'native_calls':0,'metrics':metrics}
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--freeze',required=True);p.add_argument('--pub',required=True);p.add_argument('--expected-public-sha256',required=True);a=p.parse_args()
    print(json.dumps(readback(a.directory,a.freeze,Path(a.pub).read_bytes(),a.expected_public_sha256),indent=2))
