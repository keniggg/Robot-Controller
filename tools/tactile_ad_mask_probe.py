#!/usr/bin/env python3
"""Bounded tactile-only ADC mask comparison; restore device settings on exit.

The calibration worker must release its serial port before this diagnostic.
This tool neither starts robot services nor sends robot commands.
"""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import termios
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/Electronic-Skin-ML'),
               str(ROOT / 'src/alicia_flexible_grasp_supervisor/src')]


def compare_masks(sdk, observe, settle, expected_mask=100):
    """Compare original/zero/original masks on address 2, preserving address 1.

    Callbacks must use the same SDK in the calling thread. Configuration writes
    are restored even when observation fails or a write acknowledgement is lost.
    No result qualifies as a force calibration.
    """
    result = dict(phases=[], writes=[], probe_ok=False, restoration_verified=False)
    original_mode = original_mask = None
    touched = False

    def address_left():
        sdk._addr_ref[0] = 2

    def write(name, value):
        nonlocal touched
        address_left()
        touched = True  # A failed acknowledgement may still mean a device write.
        entry = dict(time=time.time(), parameter=name, requested=value)
        result['writes'].append(entry)
        try:
            getattr(sdk.config, 'set_' + name)(value)
            actual = getattr(sdk.config, 'get_' + name)()
            entry['readback'] = actual
        except BaseException as exc:
            entry['error'] = repr(exc)
            raise
        if actual != value:
            raise RuntimeError('%s readback differs: %s' % (name, actual))

    try:
        address_left()
        original_mode = sdk.config.get_pressure_value_type()
        original_mask = sdk.config.get_ad_mask_value()
        result['original'] = dict(output_type=original_mode, ad_mask=original_mask)
        if original_mode not in (0, 1) or original_mask != expected_mask:
            raise ValueError('Unexpected original output type or AD mask; no writes')
        if original_mask == 0:
            raise ValueError('Original AD mask is already zero; no comparison')
        write('pressure_value_type', 0)
        address_left()
        settle()
        for label, mask in [('original_before', original_mask), ('mask_zero', 0),
                            ('original_after', original_mask)]:
            if label != 'original_before':
                write('ad_mask_value', mask)
                address_left()
                settle()
            result['phases'].append(observe(label, mask))
        result['probe_ok'] = True
    except BaseException as exc:
        result['probe_error'] = repr(exc)
    finally:
        if touched:
            errors = []
            for name, value in [('ad_mask_value', original_mask),
                                ('pressure_value_type', original_mode)]:
                try:
                    write(name, value)
                except BaseException as exc:
                    errors.append(repr(exc))
            try:
                address_left()
                actual_mask = sdk.config.get_ad_mask_value()
                actual_mode = sdk.config.get_pressure_value_type()
                result['restored'] = dict(ad_mask=actual_mask, output_type=actual_mode)
                result['restoration_verified'] = (
                    actual_mask == original_mask and actual_mode == original_mode)
                if result['restoration_verified']:
                    # Drain buffered ADC values before a new worker labels mN.
                    settle()
            except BaseException as exc:
                result['restoration_verified'] = False
                errors.append(repr(exc))
            if errors:
                result['restore_errors'] = errors
        else:
            result['restoration_verified'] = original_mode in (0, 1)
    return result


def main():
    def interrupted(_signal, _frame):
        raise KeyboardInterrupt('Tactile diagnostic interrupted')

    signal.signal(signal.SIGTERM, interrupted)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--mass-g', required=True, type=float)
    parser.add_argument('--operator-confirmation', required=True)
    parser.add_argument('--duration', type=float, default=5.0)
    args = parser.parse_args()
    if not math.isfinite(args.mass_g) or not 0 <= args.mass_g <= 100:
        parser.error('Expected nominal added mass in 0..100 g')
    if not math.isfinite(args.duration) or not 5 <= args.duration <= 20:
        parser.error('Duration must be 5..20 seconds per phase')
    if not args.operator_confirmation.strip():
        parser.error('Operator confirmation is required')

    from experiment_storage import select
    from tactile_sdk import TactilePressureSDK
    from alicia_flexible_grasp.tactile.calibration_session import summarize_capture

    session = args.session.resolve()
    if args.output.resolve().parent != session:
        parser.error('Output must be a new direct subdirectory of the session')
    storage = select(path=session)
    binding = json.loads((session / 'session.json').read_text())['binding']
    storage.validate(args.output, expected=binding)
    port = Path('/dev/alicia_skin')
    props = subprocess.check_output(
        ['udevadm', 'info', '--query=property', '--name=' + str(port.resolve())], text=True)
    if 'ID_SERIAL_SHORT=5ABB001515' not in props.splitlines():
        raise RuntimeError('Unexpected tactile USB identity')
    owner = subprocess.run(['fuser', str(port.resolve())], stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, text=True)
    if owner.returncode != 1 or owner.stdout.strip():
        raise RuntimeError('Tactile serial port is still owned; no second reader')
    args.output.mkdir()
    report = dict(schema=1, time=time.time(), storage=binding, state='starting',
                  operator_confirmation=args.operator_confirmation,
                  nominal_added_mass_g=args.mass_g, source=str(Path(__file__).resolve()),
                  source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  firmware_calibration_written=False, dynamic_zero_triggered=False,
                  robot_commands_sent=False, phases=[])

    def save():
        storage.validate(args.output, expected=binding)
        raw = json.dumps(report, ensure_ascii=False, indent=2).encode()
        dest = args.output / 'probe_receipt.json'
        tmp = dest.with_suffix('.json.tmp')
        tmp.write_bytes(raw)
        tmp.replace(dest)
        if dest.read_bytes() != raw:
            raise OSError('Probe receipt readback mismatch')

    save()
    sdk = TactilePressureSDK(str(port), baudrate=4000000, timeout=.15)
    raw_log = None
    try:
        sdk.connect()
        serial = sdk._transport._serial
        serial.exclusive = True
        fcntl.ioctl(serial.fileno(), termios.TIOCEXCL)
        owner = subprocess.run(['fuser', str(port.resolve())], stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, text=True)
        if owner.returncode != 0 or owner.stdout.split() != [str(os.getpid())]:
            raise RuntimeError('Tactile port has another owner; no configuration writes')
        sdk._addr_ref[0] = 1
        right_mode = sdk.config.get_pressure_value_type()
        if right_mode not in (0, 1):
            raise ValueError('Unknown right-side units; no configuration writes')
        report['unchanged_right_output_mode'] = right_mode
        raw_log = (args.output / 'frames.jsonl').open('a', buffering=1)

        def settle():
            end = time.monotonic() + 1.0
            reads = 0
            while time.monotonic() < end or reads < 2:
                sdk._addr_ref[0] = 2
                sdk.pressure.read_all()
                reads += 1
                time.sleep(.04)

        def observe(label, mask):
            records, errors = [], []
            end = time.monotonic() + args.duration + .1
            while time.monotonic() < end:
                tick = time.monotonic()
                row = dict(time=time.time(), phase=label, left_ad_mask=mask, sides={})
                for side, address in [('left', 2), ('right', 1)]:
                    sdk._addr_ref[0] = address
                    try:
                        values = list(sdk.pressure.read_all().values)
                        if len(values) != 60 or not all(math.isfinite(v) for v in values):
                            raise ValueError('Incomplete or invalid tactile frame')
                        row['sides'][side] = dict(valid=True, values=values,
                                                  total=sum(values),
                                                  mode=0 if side == 'left' else right_mode)
                    except Exception as exc:
                        row['sides'][side] = dict(valid=False, error=str(exc))
                        errors.append(dict(time=row['time'], side=side, error=str(exc)))
                raw_log.write(json.dumps(row) + '\n')
                if all(v['valid'] for v in row['sides'].values()):
                    records.append(row)
                remaining = .05 - (time.monotonic() - tick)
                if remaining > 0:
                    time.sleep(remaining)
            summary = summarize_capture(
                [(r['time'], r['sides']['left']['values']) for r in records],
                args.duration, 20)
            phase = dict(label=label, mask=mask, summary=summary, errors=errors,
                         start_time=records[0]['time'], end_time=records[-1]['time'])
            report['phases'].append(phase)
            save()
            print(json.dumps(dict(phase=label, mask=mask, mean=summary['total_mean'],
                                  std=summary['total_std'], errors=len(errors))), flush=True)
            return phase

        result = compare_masks(sdk, observe, settle)
        report.update(result)
        report['state'] = 'complete_diagnostic_only' if result['probe_ok'] else 'probe_failed'
    except BaseException as exc:
        report.update(state='setup_or_io_failed', error=repr(exc))
    finally:
        sdk.disconnect()
        if raw_log:
            raw_log.close()
        report['completed_at'] = time.time()
        save()
    print(json.dumps(dict(state=report['state'], restored=report.get('restored'),
                          restoration_verified=report.get('restoration_verified', False),
                          receipt=str(args.output / 'probe_receipt.json'))), flush=True)
    return int(not (report.get('probe_ok') and report.get('restoration_verified')))


if __name__ == '__main__':
    sys.exit(main())
