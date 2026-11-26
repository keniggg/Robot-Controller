"""Fixed exact-byte and latency comparison of the selected transform's copy implementation."""
import argparse
import json
import os
from pathlib import Path
import time

from . import render_codec, render_wire, render_wire_v2
from .evidence import checked_path, reference, write_new
from .render_codec_study import stats


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inputs', type=Path, required=True)
    args = p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated offline comparison required')
    inputs = json.loads(args.inputs.read_bytes()); assert len(inputs['responses']) == 120
    rows = []; start = time.perf_counter(); cpu = time.process_time()
    for index, ref in enumerate(inputs['responses']):
        original = json.loads(checked_path(ref).read_bytes())
        rgb, depth = render_wire.decode_pixels(original)
        for repeat in range(3):
            values = {}
            order = ('candidate', 'reference') if (index+repeat) % 2 else ('reference', 'candidate')
            for name in order:
                t = time.perf_counter()
                if name == 'candidate': value = render_wire_v2.encode_pixels(rgb, depth)
                else: value = render_codec.encode_pixels(rgb, depth, 'left_delta_planes_zlib1_v1')
                encoded = time.perf_counter()
                restored = (render_wire_v2.decode_pixels(value) if name == 'candidate'
                            else render_codec.decode_pixels(value))
                decoded = time.perf_counter()
                assert restored[0].tobytes() == rgb.tobytes() and restored[1].tobytes() == depth.tobytes()
                assert value['pixels_sha256'] == original['pixels_sha256']
                values[name] = value
                rows.append(dict(frame=index, repeat=repeat, implementation=name,
                    encode_sec=encoded-t, decode_sec=decoded-encoded,
                    response_bytes=len(render_wire.dumps(dict(original, **value))),
                    exact_pixels=True, source_stamp_ns=original['stamp_ns']))
            assert values['candidate'] == values['reference']
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    write_new(output/'measurements.json', rows)
    result = dict(kind='ubuntu_offline_same_codec_copy_comparison', frames=120, repeats=3,
        cases=len(rows), all_pixels_exact=True, compressed_streams_byte_identical=True,
        summary={n:{k:stats([r[k] for r in rows if r['implementation']==n])
                    for k in ('encode_sec','decode_sec','response_bytes')}
                 for n in ('reference','candidate')}, wall_sec=time.perf_counter()-start,
        cpu_sec=time.process_time()-cpu, inputs=reference(args.inputs), windows_roundtrip_tested=False,
        physics_steps=0, complete_task_trials=0)
    write_new(output/'results.json', result); print(json.dumps(result), flush=True)


if __name__ == '__main__': main()
