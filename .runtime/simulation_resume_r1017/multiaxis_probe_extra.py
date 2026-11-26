"""Two finite probe-qualification fixtures; parent-owned isolation only.

No device, physics, network, source timestamp substitution or motion occurs.
Original and sealed R1012 behavior remain separate from the current candidate.
"""
import argparse
import ctypes
import hashlib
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
    sealed = campaign/'actuation_candidate_checks_r1012/replay/candidate_header/actuation_confirmation.hpp'
    source = campaign/'actuation_trace_r1010/replay/diagnostic.cpp'
    headers = [('original', original), ('sealed_r1012_candidate', sealed)]
    if args.fixed:
        from simulation_validation.actuation_response_candidate import derive
        headers.append(('current_candidate', derive(original, output/'current_candidate_header')))

    config = (.05, .01, .003, 1., 2.)
    all_cases = []
    for variant, header in headers:
        root = output/variant
        root.mkdir()
        copied = root/'diagnostic.cpp'
        shutil.copyfile(source, copied)
        binary = root/'diagnostic.so'
        command = ['/usr/bin/g++', '-std=c++14', '-O2', '-shared', '-fPIC',
                   '-I'+str(header.parent), str(copied), '-o', str(binary)]
        build = subprocess.run(command, capture_output=True, text=True, timeout=30)
        (root/'build.log').write_text(build.stdout+build.stderr)
        if build.returncode:
            raise RuntimeError('diagnostic build failed')
        lib = ctypes.CDLL(str(binary))
        ptr = ctypes.c_void_p
        d = ctypes.c_double
        dp = ctypes.POINTER(d)
        for name, arguments, result in [
                ('make', [dp, d], ptr), ('destroy', [ptr], None),
                ('feedback', [ptr, dp, d], None),
                ('commit', [ptr, dp, dp, d, ctypes.c_int], ctypes.c_int),
                ('status', [ptr, d], ctypes.c_char_p),
                ('snapshot', [ptr, dp], None)]:
            function = getattr(lib, name)
            function.argtypes = arguments
            function.restype = result

        for case_name in ('joining_axis_with_insufficient_remaining_demand',
                          'active_probe_keeps_original_deadline_after_remaining_shrinks'):
            handle = lib.make((d*5)(*config), 0.)
            events = []

            def joints(a, b):
                return (d*6)(a, b, 0., 0., 0., 0.)

            def event(kind, stamp, a, b, *, label, motion=True):
                vector = joints(a, b)
                before = (d*27)()
                lib.snapshot(handle, before)
                if kind == 'write':
                    if not lib.commit(handle, vector, vector, stamp, int(motion)):
                        raise AssertionError('constructed write was not admitted')
                else:
                    lib.feedback(handle, vector, stamp)
                status = lib.status(handle, stamp).decode()
                after = (d*27)()
                lib.snapshot(handle, after)
                row = dict(kind=kind, stamp_sec=stamp, positions=[a, b],
                    motion=motion if kind == 'write' else None, label=label,
                    status=status, probe_before=bool(before[0]),
                    probe_after=bool(after[0]),
                    probe_start_before_sec=before[1] if before[0] else None,
                    probe_start_after_sec=after[1] if after[0] else None,
                    deadline_before_sec=before[1]+config[3] if before[0] else None,
                    deadline_after_sec=after[1]+config[3] if after[0] else None,
                    before_snapshot=list(before), after_snapshot=list(after))
                events.append(row)
                return row

            try:
                event('feedback', .1, 0., 0., label='initial measured origin')
                event('write', .1, 0., 0., motion=False, label='first retained reference')
                event('write', .2, .02, 0., label='initial A motion request')
                row = event('feedback', .3, .004, 0., label='subsequent A response establishes confirmation')
                if not row['status'].startswith('CONFIRMED:'):
                    raise AssertionError('fixture lacks initial real directional response')
                event('write', .31, .02, 0., motion=False, label='retained reference after confirmation')
                event('feedback', .4, .02, 0., label='A reached initial setpoint')

                if case_name == 'joining_axis_with_insufficient_remaining_demand':
                    event('write', .5, .02, .006, label='B subthreshold command')
                    event('feedback', .6, .02, .0085,
                          label='B actual response precedes A new probe; overshoot is below .003')
                    event('write', .7, .04, .006,
                          label='A .02 same-direction outstanding demand starts a new probe; A now stalls')
                    event('write', .8, .04, .012,
                          label='B cumulative .012 qualifies old admission but remaining .0035 is below .01')
                    event('feedback', .9, .02, .0085,
                          label='fresh unchanged A/B; B earlier response must not clear A probe')
                    terminal = event('feedback', 1.81, .02, .0085,
                          label='fresh unchanged A/B beyond A original .7 + 1.0 deadline')
                    expected = ('UNCONFIRMED:ENCODER_RESPONSE_LOST'
                                if variant == 'current_candidate' else 'CONFIRMED:')
                    deadline_preserved = None
                else:
                    event('write', .5, .031, 0.,
                          label='A remaining .011 legitimately starts new confirmed-state probe')
                    event('feedback', .6, .0216, 0.,
                          label='A moved only .0016 below .003; remaining .0094 falls below new-admission threshold')
                    event('write', .7, .031, 0., motion=False,
                          label='retained hold cannot cancel or renew the already active probe')
                    event('write', .9, .031, 0.,
                          label='same automatic stream target cannot cancel or renew the active probe')
                    before = event('feedback', 1.49, .0216, 0.,
                          label='fresh unchanged A just before original .5 + 1.0 deadline')
                    terminal = event('feedback', 1.51, .0216, 0.,
                          label='fresh unchanged A after original deadline; insufficient response must fail')
                    expected = 'UNCONFIRMED:ENCODER_RESPONSE_LOST'
                    active_rows = [e for e in events if .5 <= e['stamp_sec'] <= 1.49]
                    deadline_preserved = bool(before['probe_after'] and
                        all(e['probe_after'] and e['probe_start_after_sec'] == .5 and
                            e['deadline_after_sec'] == 1.5 for e in active_rows))
            finally:
                lib.destroy(handle)

            case = dict(variant=variant, case=case_name, header=str(header),
                header_sha256=hashlib.sha256(header.read_bytes()).hexdigest(),
                terminal=terminal['status'], expected=expected,
                outcome_matches_expected=terminal['status'].startswith(expected),
                active_deadline_preserved=deadline_preserved, events=events,
                physical_steps=0, hardware_connected=False,
                feedback_values_and_times='explicitly constructed fixed fixture')
            (root/(case_name+'.json')).write_text(json.dumps(case, indent=2))
            all_cases.append(case)

    report = dict(kind='constructed pure original-guard/candidate replay, not physical execution',
        config=config, cases=all_cases, physical_steps=0,
        current_candidate_expectations_met=(all(
            c['outcome_matches_expected'] and c['active_deadline_preserved'] is not False
            for c in all_cases if c['variant'] == 'current_candidate') if args.fixed else None))
    result = output/'results.json'
    if result.exists():
        raise FileExistsError('refusing to replace earlier fixture results')
    result.write_text(json.dumps(report, indent=2))
    print(json.dumps([dict(variant=c['variant'], case=c['case'], terminal=c['terminal'],
        expected=c['expected'], outcome_matches_expected=c['outcome_matches_expected'],
        active_deadline_preserved=c['active_deadline_preserved']) for c in all_cases]))
    if args.fixed and not report['current_candidate_expectations_met']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
