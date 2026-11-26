"""Dedicated payload writer; no ownership of camera or motion capabilities.
It writes CLOSED evidence only. A successful measurement seal is a separate,
postflight decision requiring a non-timeout coordinator receipt.
"""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'tools'),str(ROOT/'src')]
import argparse,os,json,struct,time,hashlib
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output',required=True);ap.add_argument('--max-event',type=int,required=True);ap.add_argument('--origin',choices=['live_observer','synthetic_fixture'],required=True);ap.add_argument('--synthetic-fault',choices=['stall_before_read','stall_after_event','fail_write','late_close'])
    args=ap.parse_args();out=Path(args.output).absolute()
    if any(p.is_symlink() for p in (out,)+tuple(out.parents)) or not out.is_dir():raise ValueError('writer output not explicit precreated directory')
    if args.synthetic_fault and args.origin!='synthetic_fixture':raise ValueError('real data cannot use fixture fault seam')
    import offline_guard
    offline_guard.install(out)
    import numpy as np
    from wire_packet import thaw
    from frames import prepare
    from bridge_contract import canonical,sha
    def ack(x):sys.stdout.buffer.write(canonical(x)+b'\n');sys.stdout.buffer.flush()
    def save(p,raw):
        with p.open('xb') as f:f.write(raw);f.flush()
    def read_n(n):
        chunks=[];size=0
        while size<n:
            x=sys.stdin.buffer.read(n-size)
            if not x:raise EOFError('truncated input packet')
            chunks.append(x);size+=len(x)
        return b''.join(chunks)
    def stall():
        while True:time.sleep(.05) # Explicit fault fixture; parent must time out/kill.
    if args.synthetic_fault=='stall_before_read':stall()
    errors=0;written=0;frames=0;seq=0;started=time.monotonic();cpu=time.process_time()
    with (out/'events.jsonl').open('x') as tape:
        while True:
            header=sys.stdin.buffer.read(12)
            if not header:break
            if len(header)!=12:header+=read_n(12-len(header))
            actual,n=struct.unpack('<QI',header)
            if actual!=seq or not 0<n<=args.max_event:raise ValueError('sequence or event bound differs')
            packet=read_n(n);ok=True;error=None
            try:
                event,arrays,blobs=thaw(packet)
                if event.get('source_kind')!=args.origin:raise ValueError('event provenance mismatch')
                if args.synthetic_fault=='fail_write':raise OSError('SYNTHETIC injected storage failure')
                folder=out/('%06d'%seq);folder.mkdir()
                attachments={}
                if event.get('event')=='source_complete_pair':
                    envelope=dict(event['envelope'],arrays=arrays)
                    if envelope['source_kind']!=args.origin:raise ValueError('pair provenance mismatch')
                    checked=prepare(envelope)
                    save(folder/'frame_record.json',canonical(checked['record']))
                    save(folder/'upstream_metadata.json',canonical(checked['upstream_metadata']))
                    arrays=dict(checked['arrays'],**checked['masks'])
                    blobs=dict(blobs,**checked['source_documents']);frames+=1
                for name,a in arrays.items():
                    p=folder/(name+'.npy')
                    with p.open('xb') as f:np.save(f,a,allow_pickle=False)
                    attachments[name]=dict(file=str(p.relative_to(out)),data_sha256=sha(a.tobytes()),dtype=a.dtype.str,shape=list(a.shape))
                for name,raw in blobs.items():
                    p=folder/name;save(p,raw);attachments[name]=dict(file=str(p.relative_to(out)),sha256=sha(raw))
                event=dict(event,writer_seq=seq,attachments=attachments,writer_arrival_monotonic=time.monotonic())
                tape.write(json.dumps(event,allow_nan=False)+'\n');tape.flush();written+=1
            except BaseException as exc:
                ok=False;error=type(exc).__name__+': '+str(exc);errors+=1
                tape.write(json.dumps(dict(event='writer_error',source_kind=args.origin,writer_seq=seq,error=error))+'\n');tape.flush()
            ack(dict(kind='event',seq=seq,ok=ok,error=error));seq+=1
            if args.synthetic_fault=='stall_after_event':stall()
    if args.synthetic_fault=='late_close':stall()
    files={}
    for p in sorted(out.rglob('*')):
        if p.is_file():
            raw=p.read_bytes();files[str(p.relative_to(out))]=dict(bytes=len(raw),sha256=sha(raw))
    manifest=canonical(dict(schema='bounded_payload_manifest_v1',source_kind=args.origin,files=files))
    save(out/'manifest.json',manifest)
    # Read back every payload file; any verification exception prevents closure.
    for name,row in files.items():
        raw=(out/name).read_bytes()
        if len(raw)!=row['bytes'] or sha(raw)!=row['sha256']:raise ValueError('payload readback differs')
    receipt=dict(schema='bounded_payload_closed_v1',manifest_sha256=sha(manifest),events_written=written,event_errors=errors,frames_written=frames,source_kind=args.origin,wall_sec=time.monotonic()-started,process_cpu_sec=time.process_time()-cpu,success_seal=False)
    save(out/'PAYLOAD_CLOSED.json',canonical(receipt));ack(dict(kind='closed',**receipt))
    return 0 if errors==0 else 1
if __name__=='__main__':
    try:sys.exit(main())
    except BaseException as exc:
        if isinstance(exc,SystemExit):raise
        print(type(exc).__name__+': '+str(exc),file=sys.stderr);sys.exit(78)
