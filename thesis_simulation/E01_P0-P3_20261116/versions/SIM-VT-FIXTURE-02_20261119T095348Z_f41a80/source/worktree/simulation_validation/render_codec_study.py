"""Frozen 120-frame offline codec contrast; Ubuntu timings are not Windows qualification."""
import argparse
import json
import os
from pathlib import Path
import resource
import time

import numpy as np

from . import render_codec, render_wire
from .evidence import checked_path, reference, write_new


def stats(values):
    return dict(mean=float(np.mean(values)), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)), maximum=float(np.max(values)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated offline comparison required')
    frozen = json.loads(args.inputs.read_bytes())
    encodings = ('zlib_rgb8_depth_f32le', *render_codec.ENCODINGS)
    assert frozen['encodings'] == list(encodings) and frozen['repeats'] == 3
    assert len(frozen['responses']) == 120
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    rows = []
    started = time.perf_counter()
    cpu_started = time.process_time()
    for index, source in enumerate(frozen['responses']):
        reply = json.loads(checked_path(source).read_bytes())
        assert reply['frame_index'] == index
        rgb, depth = render_wire.decode_pixels(reply)
        original_rgb, original_depth = rgb.tobytes(), depth.tobytes()
        for repeat in range(3):
            offset = (index + repeat) % len(encodings)
            for name in encodings[offset:] + encodings[:offset]:
                began = time.perf_counter()
                value = (render_wire.encode_pixels(rgb, depth) if name == encodings[0]
                         else render_codec.encode_pixels(rgb, depth, name))
                encoded_at = time.perf_counter()
                restored = (render_wire.decode_pixels(value) if name == encodings[0]
                            else render_codec.decode_pixels(value))
                decoded_at = time.perf_counter()
                assert restored[0].tobytes() == original_rgb
                assert restored[1].tobytes() == original_depth
                assert value['pixels_sha256'] == reply['pixels_sha256']
                # Same reply metadata and JSON serializer as the existing wire path.
                proposed_reply = dict(reply, **value)
                serialized = render_wire.dumps(proposed_reply)
                rows.append(dict(frame=index, repeat=repeat, encoding=name,
                    source_stamp_ns=reply['stamp_ns'], state_sha256=reply['state_sha256'],
                    pixels_sha256=value['pixels_sha256'], exact_rgb_and_depth_bytes=True,
                    encode_sec=encoded_at-began, decode_sec=decoded_at-encoded_at,
                    response_json_bytes=len(serialized), pixels_b64_bytes=len(value['pixels_b64'])))
        if (index + 1) % 30 == 0:
            print(json.dumps(dict(frames=index+1, total_frames=120)), flush=True)
    assert len(rows) == 1080 and len({(r['frame'], r['repeat'], r['encoding']) for r in rows}) == 1080
    write_new(output/'measurements.json', rows)
    summary = {name: {key: stats([r[key] for r in rows if r['encoding'] == name])
                     for key in ('encode_sec', 'decode_sec', 'response_json_bytes')}
               for name in encodings}
    result = dict(kind='ubuntu_offline_bit_exact_codec_comparison', inputs=reference(args.inputs),
        frames=120, encodings=list(encodings), repeats=3, measurements=len(rows),
        all_rgb_and_depth_bytes_exact=True, summary=summary, wall_sec=time.perf_counter()-started,
        cpu_sec=time.process_time()-cpu_started, max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        windows_roundtrip_tested=False, physics_steps=0, complete_task_trials=0,
        latency_acceptance=False, reason='offline codec evidence only; fresh Windows qualification still required')
    write_new(output/'results.json', result)
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
