"""Child-side second check, inside the fixture debugger namespace while the child is stopped."""
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
XML='c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c'
RECIPE='d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32'
SDK='78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264'
DOMAIN='PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1'
def check(x,reason):
    if not x:raise ValueError(reason)
def canon(x):return json.dumps(x,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode()
def h(x):return hashlib.sha256(x).hexdigest()
def verify(kind,proof,vals,prior):
    event=proof['event']; ctx=event['payload']['fixture_context']
    check(event['kind']=={'READY':'PARENT_ACK','FINAL_CHECK':'COUNTER_ARMED'}[kind] and event['domain']==DOMAIN,'SIGNED_EVENT_DOMAIN')
    check(event['request_id']=='06K-ba3d6e-build-01' and event['trial_id']==ctx['trial'] and event['nonce']==ctx['nonce'],'TRANSACTION_IDENTITY')
    unsigned={k:v for k,v in event.items() if k not in ('current_event_hash','observer_signature')}
    check(h(canon(unsigned))==event['current_event_hash'],'SIGNED_RECEIPT_BYTES')
    # Verify the witness signature in an isolated system Python, independent of GDB's library search path.
    proc=subprocess.run(['/usr/bin/python3','-I','-B',str(Path(__file__).resolve()),'verify_signature'],input=canon(event),
                        stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=2)
    check(proc.returncode==0,'CHILD_WITNESS_SIGNATURE')
    xml=ROOT/'source/previous/freeze_env/inputs/model.xml';recipe=ROOT/'source/recipe.canonical'
    check(h(xml.read_bytes())==ctx['xml']==XML and h(recipe.read_bytes())==ctx['recipe']==RECIPE and ctx['sdk']==SDK,'CHILD_INPUT_BYTES')
    base=Path('/proc')/str(vals['pid'])
    lines=(base/'maps').read_text().splitlines();digests=[]
    for line in lines:
        q=line.split(maxsplit=5)
        if len(q)<6 or 'x' not in q[1] or q[5] in ('[vdso]','[vsyscall]'):continue
        check(q[5].startswith('/') and not q[5].endswith(' (deleted)'),'CHILD_EXEC_MAPPING')
        file=Path(q[5]);st=file.stat()
        major,minor=(int(n,16) for n in q[3].split(':'))
        check((os.major(st.st_dev),os.minor(st.st_dev),st.st_ino)==(major,minor,int(q[4])),'CHILD_MAPPING_REPLACED')
        digests.append(h(file.read_bytes()))
    check(sorted(digests)==ctx['mapped_hashes'] and vals['fixture_sha256']==ctx['elf'],'CHILD_MAP_BINDING')
    check((base/'ns/pid').stat().st_ino==ctx['ns_inode']==vals['pid_ns_inode'] and ctx['start_ticks']==vals['start_ticks']
          and vals['challenge']==ctx['session'] and h(canon(vals['registered_sites']))==ctx['counter_digest'],'CHILD_PROCESS_OR_COUNTER')
    check(ctx['slot_limit']==1 and ctx['production_budget']==0 and len(ctx['build_reservation_hash'])==64 and len(ctx['ticket_hash'])==64,'CHILD_BUDGET_OR_TICKET')
    check(int(vals['mxcsr'])&((3<<13)|(1<<15)|(1<<6))==0 and int(vals['fctrl'])&(3<<10)==0,'CHILD_FLOAT')
    now=time.monotonic_ns()
    check(event['monotonic_ns']<=now<ctx['deadline_ns'] and now-event['monotonic_ns']<2_000_000_000,'CHILD_DEADLINE_OR_WITNESS_AGE')
    binding={'context':ctx,'key':event['public_key_hex'],'observer':event['observer_identity'],'first_ack':event['current_event_hash']}
    if kind=='FINAL_CHECK':
        check(prior is not None and prior['context']==ctx and prior['key']==binding['key'] and prior['observer']==binding['observer']
              and event['payload']['first_ack']==prior['first_ack'],'CHILD_PRIOR_ACK')
    return binding
if __name__=='__main__':
    if sys.argv[1:]!=['verify_signature']:raise SystemExit(2)
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    ev=json.load(sys.stdin)
    Ed25519PublicKey.from_public_bytes(bytes.fromhex(ev['public_key_hex'])).verify(
        bytes.fromhex(ev['observer_signature']),DOMAIN.encode()+b'\x00'+bytes.fromhex(ev['current_event_hash']))
