"""Fixed three-strategy zlib comparison after profiling; all use identical reversible planes."""
import argparse
import base64
import json
import os
from pathlib import Path
import time
import zlib

from . import render_wire, render_wire_v2
from .evidence import checked_path, reference, write_new
from .render_codec_study import stats


def main():
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('--inputs', type=Path, required=True)
    args = p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1': raise RuntimeError('offline isolation required')
    inputs = json.loads(args.inputs.read_bytes()); assert len(inputs['responses']) == 120
    strategies = [('default', zlib.Z_DEFAULT_STRATEGY), ('rle', zlib.Z_RLE), ('huffman', zlib.Z_HUFFMAN_ONLY)]
    rows = []; started = time.perf_counter(); cpu = time.process_time()
    for index, ref in enumerate(inputs['responses']):
        original = json.loads(checked_path(ref).read_bytes())
        rgb, depth = render_wire.decode_pixels(original)
        frozen = render_wire_v2.encode_pixels(rgb, depth)
        planes = zlib.decompress(base64.b64decode(frozen['pixels_b64']))
        assert len(planes) == render_wire.PIXEL_BYTES
        for repeat in range(2):
            offset = (index + repeat) % 3
            for name, strategy in strategies[offset:] + strategies[:offset]:
                t = time.perf_counter()
                compressor = zlib.compressobj(1, zlib.DEFLATED, zlib.MAX_WBITS, 8, strategy)
                packed = compressor.compress(planes) + compressor.flush()
                value = dict(frozen, pixels_b64=base64.b64encode(packed).decode('ascii'))
                encoded = time.perf_counter()
                restored = render_wire_v2.decode_pixels(value)
                decoded = time.perf_counter()
                assert restored[0].tobytes() == rgb.tobytes() and restored[1].tobytes() == depth.tobytes()
                rows.append(dict(frame=index, repeat=repeat, strategy=name, pack_sec=encoded-t,
                    decode_sec=decoded-encoded, json_bytes=len(render_wire.dumps(dict(original, **value))),
                    exact_pixels=True, source_stamp_ns=original['stamp_ns']))
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']); write_new(out/'measurements.json', rows)
    result = dict(kind='offline_fixed_zlib_strategy_comparison', frames=120, repeats=2, cases=len(rows),
        inputs=reference(args.inputs), all_pixels_exact=True, transform_unchanged=True,
        summary={name:{k:stats([r[k] for r in rows if r['strategy']==name])
                       for k in ('pack_sec','decode_sec','json_bytes')} for name,_ in strategies},
        wall_sec=time.perf_counter()-started, cpu_sec=time.process_time()-cpu,
        windows_roundtrip_tested=False, physics_steps=0, complete_task_trials=0)
    write_new(out/'results.json',result); print(json.dumps(result),flush=True)


if __name__ == '__main__': main()
