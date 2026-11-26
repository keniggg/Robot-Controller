"""Paired decoder-only timing on 120 actual R2 responses, no network or renderer."""
import argparse
import json
import os
from pathlib import Path
import time

from . import render_wire_v2, render_decode_fast
from .evidence import checked_path, reference, write_new
from .render_codec_study import stats


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--inputs',type=Path,required=True)
    args=p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('offline isolation required')
    inputs=json.loads(args.inputs.read_bytes());assert len(inputs['responses'])==120
    rows=[];started=time.perf_counter();cpu=time.process_time()
    for i,ref in enumerate(inputs['responses']):
        value=json.loads(checked_path(ref).read_bytes());expected=render_wire_v2.decode_pixels(value)
        for repeat in range(3):
            order=['reference','candidate'] if (i+repeat)%2 else ['candidate','reference']
            for name in order:
                decoder=render_wire_v2 if name=='reference' else render_decode_fast
                t=time.perf_counter();actual=decoder.decode_pixels(value);elapsed=time.perf_counter()-t
                assert actual[0].tobytes()==expected[0].tobytes() and actual[1].tobytes()==expected[1].tobytes()
                rows.append(dict(frame=i,repeat=repeat,implementation=name,decode_sec=elapsed,exact_pixels=True,pixels_sha256=value['pixels_sha256']))
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);write_new(out/'measurements.json',rows)
    result=dict(frames=120,repeats=3,cases=len(rows),all_pixels_exact=True,
        timing={n:stats([r['decode_sec'] for r in rows if r['implementation']==n]) for n in ['reference','candidate']},
        inputs=reference(args.inputs),wall_sec=time.perf_counter()-started,cpu_sec=time.process_time()-cpu,
        windows_roundtrip_tested=False,physics_steps=0,complete_task_trials=0)
    write_new(out/'results.json',result);print(json.dumps(result),flush=True)


if __name__=='__main__':main()
