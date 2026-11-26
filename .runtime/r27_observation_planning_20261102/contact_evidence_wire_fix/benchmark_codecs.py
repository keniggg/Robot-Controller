"""Finite stdlib codec probe on sealed R3 canonical bytes; no ROS or network."""
import base64
import bz2
import hashlib
import json
import lzma
import os
from pathlib import Path
import resource
import statistics
import subprocess
import sys
import time
import zlib

sys.dont_write_bytecode = True
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B/'maintenance/r27_observation_planning_20261102'
F = M/'contact_evidence_wire_fix_20261104_r1'
SOURCE = M/'planar_target_attempt_20261104_r3/near_field_cause_review_r1/original_validated_contact_canonical_r3_track5_variant0.json'
SHA = '977281c2b203d5fe71f112a6b540d789014d7b39ad52127fc10814f44f945c10'

def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)

def child(codec):
    raw = SOURCE.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == SHA
    start_rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    algorithm, level = codec.split(':'); level = int(level)
    encode = (lambda: zlib.compress(raw, level)) if algorithm == 'zlib' else (
        (lambda: bz2.compress(raw, compresslevel=level)) if algorithm == 'bz2' else
        (lambda: lzma.compress(raw, format=lzma.FORMAT_XZ, preset=level)))
    enc_ms, dec_ms = [], []
    for _ in range(5):
        start = time.perf_counter(); packed = encode(); enc_ms.append((time.perf_counter()-start)*1000.)
        if algorithm == 'zlib':
            decoder = zlib.decompressobj()
        elif algorithm == 'bz2':
            decoder = bz2.BZ2Decompressor()
        else:
            decoder = lzma.LZMADecompressor(format=lzma.FORMAT_XZ, memlimit=128*1024*1024)
        start = time.perf_counter(); restored = decoder.decompress(packed, len(raw)+1); dec_ms.append((time.perf_counter()-start)*1000.)
        assert restored == raw and decoder.eof and not decoder.unused_data
        if algorithm == 'zlib': assert not decoder.unconsumed_tail
    wire = canonical(dict(wire_schema_version=1 if algorithm == 'zlib' else 2,
        encoding=algorithm+'+base64', raw_json_sha256=SHA, raw_json_bytes=len(raw),
        payload_base64=base64.b64encode(packed).decode('ascii')))
    print(canonical(dict(codec=codec, raw_bytes=len(raw), compressed_bytes=len(packed),
        envelope_chars=len(wire), fits_unchanged_wire_limit=len(wire)<=65536,
        encode_ms=enc_ms, decode_ms=dec_ms, encode_median_ms=statistics.median(enc_ms),
        decode_median_ms=statistics.median(dec_ms), start_maxrss_kib=start_rss,
        end_maxrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        roundtrip_exact_bytes=True, source_sha256=SHA)))

def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--child':
        child(sys.argv[2]); return
    sys.path.insert(0,str(W/'tools'))
    from experiment_storage import select
    binding = select('ssd').validate(F)
    assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    F.mkdir(parents=True,exist_ok=True)
    output=F/'stdlib_codec_benchmark_r1.json'
    assert not output.exists()
    rows=[]
    for codec in ('zlib:9','bz2:1','bz2:9','lzma:0','lzma:3','lzma:6'):
        result=subprocess.run([sys.executable,'-s',str(Path(__file__).resolve()),'--child',codec],
            capture_output=True,text=True,check=True,timeout=30)
        rows.append(json.loads(result.stdout))
        print(codec,rows[-1]['envelope_chars'],round(rows[-1]['encode_median_ms'],3),
              round(rows[-1]['decode_median_ms'],3),rows[-1]['end_maxrss_kib'],flush=True)
    report=dict(schema=1,kind='offline_stdlib_lossless_codec_comparison',storage_binding=binding,
        source=dict(path=str(SOURCE),sha256=SHA),script=dict(path=str(Path(__file__).resolve()),
        sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
        python=sys.version,zlib_runtime=zlib.ZLIB_RUNTIME_VERSION,affinity=sorted(os.sched_getaffinity(0)),
        limits=dict(wire_chars=65536,decoded_bytes=4*1024*1024),trials=rows,
        limitations=['Five finite repetitions on this frozen input; not a worst-case execution-time bound.',
            'Linux ru_maxrss includes interpreter/imports and owned input/output; not isolated native codec allocation.',
            'Offline transport evidence only, no live identity, motion or physical-grip authority.'])
    output.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(str(output),hashlib.sha256(output.read_bytes()).hexdigest())

if __name__=='__main__': main()
