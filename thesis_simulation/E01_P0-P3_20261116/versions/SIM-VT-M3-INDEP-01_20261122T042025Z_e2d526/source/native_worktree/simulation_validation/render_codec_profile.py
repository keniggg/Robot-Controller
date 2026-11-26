"""Bounded function profile on eight frozen frames; no qualification claim."""
import argparse
import cProfile
import io
import json
import os
from pathlib import Path
import pstats

from . import render_wire, render_wire_v2
from .evidence import checked_path, reference, write_new


def main():
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('--inputs', type=Path, required=True)
    args = p.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1': raise RuntimeError('offline isolation required')
    inputs = json.loads(args.inputs.read_bytes()); indices = [0, 17, 34, 51, 68, 85, 102, 119]
    frames = [render_wire.decode_pixels(json.loads(checked_path(inputs['responses'][i]).read_bytes())) for i in indices]
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    profiler = cProfile.Profile(); profiler.enable()
    for _ in range(5):
        for rgb, depth in frames:
            value = render_wire_v2.encode_pixels(rgb, depth)
            actual = render_wire_v2.decode_pixels(value)
            assert actual[0].tobytes() == rgb.tobytes() and actual[1].tobytes() == depth.tobytes()
    profiler.disable(); profiler.dump_stats(str(output/'codec.pstats'))
    stream = io.StringIO(); pstats.Stats(profiler, stream=stream).sort_stats('tottime').print_stats(35)
    (output/'profile.txt').write_text(stream.getvalue())
    write_new(output/'results.json', dict(indices=indices, repeats=5, exact_pixels=True,
        inputs=reference(args.inputs), physics_steps=0, complete_task_trials=0,
        profile_instrumentation=True, windows_roundtrip_tested=False))
    print(stream.getvalue())


if __name__ == '__main__': main()
