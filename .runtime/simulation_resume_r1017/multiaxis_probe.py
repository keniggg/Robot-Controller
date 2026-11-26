"""Finite pure-guard counterexample; run only in the parent's isolated output.

No MuJoCo, device, network, qpos or controller exists here. The old candidate
comes from the sealed R1012 record, so later source corrections cannot erase
the comparison. Use --fixed to include the current explicitly derived header.
"""
import argparse
import ctypes
import json
import os
from pathlib import Path
import shutil
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--fixed', action='store_true')
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('parent-owned kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    campaign = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
    original = Path('src/real-arm/alicia_d_driver/include/alicia_d_driver/actuation_confirmation.hpp').resolve()
    recorded_candidate = campaign/'actuation_candidate_checks_r1012/replay/candidate_header/actuation_confirmation.hpp'
    source = campaign/'actuation_trace_r1010/replay/diagnostic.cpp'
    headers = [('original', original), ('sealed_r1012_candidate', recorded_candidate)]
    if args.fixed:
        from simulation_validation.actuation_response_candidate import derive
        headers.append(('current_candidate', derive(original, output/'current_candidate_header')))

    # Fields mirror the original guard's actual recorded thresholds. All
    # positions are constructed fixture inputs, not measured physical data.
    config = (.05, .01, .003, 1., 2.)
    cases = []
    for name, header in headers:
        root = output/name
        root.mkdir()
        copied = root/'diagnostic.cpp'
        shutil.copyfile(source, copied)
        binary = root/'diagnostic.so'
        command = ['/usr/bin/g++', '-std=c++14', '-O2', '-shared', '-fPIC',
                   '-I'+str(header.parent), str(copied), '-o', str(binary)]
        process = subprocess.run(command, capture_output=True, text=True, timeout=30)
        (root/'build.log').write_text(process.stdout+process.stderr)
        if process.returncode:
            raise RuntimeError('diagnostic build failed')
        library = ctypes.CDLL(str(binary))
        ptr = ctypes.c_void_p
        double = ctypes.c_double
        doubles = ctypes.POINTER(double)
        for function, arguments, result in [
                ('make', [doubles, double], ptr),
                ('destroy', [ptr], None),
                ('feedback', [ptr, doubles, double], None),
                ('commit', [ptr, doubles, doubles, double, ctypes.c_int], ctypes.c_int),
                ('status', [ptr, double], ctypes.c_char_p),
                ('snapshot', [ptr, doubles], None)]:
            fn = getattr(library, function)
            fn.argtypes = arguments
            fn.restype = result

        handle = library.make((double*5)(*config), 0.)
        events = []

        def joints(a, b):
            return (double*6)(a, b, 0., 0., 0., 0.)

        def event(kind, stamp, a, b, *, motion=True, label):
            vector = joints(a, b)
            before = (double*27)()
            library.snapshot(handle, before)
            if kind == 'write':
                if not library.commit(handle, vector, vector, stamp, int(motion)):
                    raise AssertionError('constructed write was not admitted')
            else:
                library.feedback(handle, vector, stamp)
            status = library.status(handle, stamp).decode()
            after = (double*27)()
            library.snapshot(handle, after)
            events.append(dict(kind=kind, stamp_sec=stamp, positions=[a, b],
                label=label, status=status, probe_before=bool(before[0]),
                probe_after=bool(after[0]), snapshot=list(after)))
            return status

        try:
            event('feedback', .1, 0., 0., label='initial measured origin')
            event('write', .1, 0., 0., motion=False, label='first retained reference')
            event('write', .2, .02, 0., label='real initial A motion request')
            event('feedback', .3, .004, 0., label='subsequent A response establishes confirmation')
            event('write', .31, .02, 0., motion=False, label='retained reference after confirmation')
            event('feedback', .4, .02, 0., label='A reached its initial setpoint')
            event('write', .5, .02, .006, label='B first subthreshold committed increment')
            event('feedback', .6, .02, .006, label='B follows first increment')
            event('write', .7, .02, .012, label='B cumulative command qualifies; remaining B demand is only .006')
            event('feedback', .8, .02, .012, label='B reaches its setpoint before the later A request')
            event('write', .9, .04, .012, label='new A request with .02 outstanding demand; A is now stalled')
            event('feedback', 1.0, .02, .012, label='fresh complete encoder frame; neither A nor B moves after A request')
            terminal = event('feedback', 2.1, .02, .012, label='fresh unchanged encoder frame after original A response deadline')
        finally:
            library.destroy(handle)
        case = dict(variant=name, header=str(header), events=events,
            terminal=terminal, physical_steps=0, hardware_connected=False,
            finding='B movement before the new A probe must not satisfy its outstanding A response')
        (root/'results.json').write_text(json.dumps(case, indent=2))
        cases.append(case)

    report = dict(kind='constructed multi-axis original-guard replay; no physical success claim',
                  config=config, cases=cases, physical_steps=0)
    (output/'results.json').write_text(json.dumps(report, indent=2))
    print(json.dumps([dict(variant=x['variant'], terminal=x['terminal'],
        last_three_events=[dict(label=e['label'], status=e['status'],
                              probe_after=e['probe_after']) for e in x['events'][-3:]]) for x in cases]))


if __name__ == '__main__':
    main()
