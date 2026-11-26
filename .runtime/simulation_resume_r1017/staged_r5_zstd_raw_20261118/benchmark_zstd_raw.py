"""Finite archival R5 versus raw Zstd comparison in the offline runner."""
import argparse
import ast
import base64
import hashlib
import io
import json
import os
from pathlib import Path
import re
import resource
import struct
import sys
import time
import zipfile
import zlib

import numpy as np

from simulation_validation.evidence import checked_path, reference, write_new

HERE = Path(__file__).resolve().parent
SSD_ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
FRAME_COUNT = 120
REPEATS = 3
ENCODE_COUNT = FRAME_COUNT * REPEATS * 2
MAX_TIME_SEC = 180.
ROW_LIMIT_BYTES = 4 * 1024**2
INPUT_MANIFEST_SHA256 = '46f27baa8d8f157db1f85bbe0b2619b6a9f4f362e6ec9f2850857dd9642b45cf'
NEGATIVE_NAMES = ('wrong_encoding', 'noncanonical_sha', 'wrong_pixel_sha',
    'invalid_base64', 'oversized_payload', 'invalid_frame_magic', 'truncated_frame',
    'trailing_byte', 'concatenated_frames', 'wrong_decoded_size', 'nonfinite_valid_sha',
    'invalid_rgb_shape', 'invalid_rgb_type', 'invalid_depth_type', 'nonfinite_depth')


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def json_bytes(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False,
                      allow_nan=False).encode('utf-8')


def load(ref):
    return json.loads(checked_path(ref).read_bytes())


def original_codec(plan):
    archive = checked_path(plan['retained_r5_bundle'])
    with zipfile.ZipFile(archive) as bundle:
        content = bundle.read('render_wire.py')
    if sha(content) != plan['render_wire_sha256']:
        raise ValueError('archived R5 wire source differs')
    module = ast.parse(content, filename=str(archive) + '!render_wire.py')
    names = ('digest', 'encode_pixels', 'decode_pixels')
    functions = [node for node in module.body if isinstance(node, ast.FunctionDef) and node.name in names]
    if tuple(node.name for node in functions) != names:
        raise ValueError('original R5 codec functions absent')
    actual = dict(base64=base64, zlib=zlib, sha=sha, re=re,
                  WIDTH=653, HEIGHT=489, PIXEL_BYTES=653 * 489 * 7)
    program = ast.Module(body=functions, type_ignores=[])
    exec(compile(ast.fix_missing_locations(program),
                 str(archive) + '!retained_R5_codec', 'exec'), actual)
    return actual


def malformed_controls(codec, current, packed, rgb, depth):
    from zstd_raw_rgbd import COLOR_BYTES, FRAME_BYTES

    def payload(raw):
        return {'pixels_b64': base64.b64encode(raw).decode('ascii')}

    others = ('1' if current['pixels_sha256'][0] == '0' else '0') + current['pixels_sha256'][1:]
    wrong_size = payload(codec._compress_owner_buffer(12))
    # Explicitly inject a NaN into a complete bounded frame with a new, matching
    # digest. The inverse must reject the content after the integrity checks.
    codec.raw[COLOR_BYTES:COLOR_BYTES + 4] = struct.pack('<I', 0x7fc00000)
    nonfinite = dict(payload(codec._compress_owner_buffer(FRAME_BYTES)),
                     pixels_sha256=sha(codec.raw))
    modifiers = {
        'wrong_encoding': {'encoding': 'left_delta_planes_zlib1_v1'},
        'noncanonical_sha': {'pixels_sha256': 'X' * 64},
        'wrong_pixel_sha': {'pixels_sha256': others},
        'invalid_base64': {'pixels_b64': '*' + current['pixels_b64'][1:]},
        'oversized_payload': {'pixels_b64': 'A' * (4 * ((codec.capacity + 2) // 3) + 1)},
        'invalid_frame_magic': payload(b'bad!' + packed[4:]),
        'truncated_frame': payload(packed[:-1]),
        'trailing_byte': payload(packed + b'\0'),
        'concatenated_frames': payload(packed + packed),
        'wrong_decoded_size': wrong_size,
        'nonfinite_valid_sha': nonfinite,
    }
    calls = {key: (codec.decode_pixels, (dict(current, **delta),)) for key, delta in modifiers.items()}
    nan_depth = depth.copy()
    nan_depth[0, 0] = np.nan
    calls.update(
        invalid_rgb_shape=(codec.encode_pixels, (rgb[:-1], depth)),
        invalid_rgb_type=(codec.encode_pixels, (rgb.astype(np.float32), depth)),
        invalid_depth_type=(codec.encode_pixels, (rgb, depth.astype(np.float64))),
        nonfinite_depth=(codec.encode_pixels, (rgb, nan_depth)))
    if tuple(calls) != NEGATIVE_NAMES:
        raise ValueError('negative control plan differs')
    observed = []
    for tag, (call, args) in calls.items():
        try:
            call(*args)
        except ValueError as exc:
            observed.append(dict(name=tag, rejected=True, message=str(exc)))
        else:
            raise ValueError('invalid candidate input accepted: ' + tag)
    return observed


def statistic(values):
    a = np.asarray(values, dtype=float)
    return dict(count=len(a), minimum=float(a.min()), p50=float(np.percentile(a, 50)),
                p95=float(np.percentile(a, 95)), maximum=float(a.max()))


def timing_report(plan, rows):
    indexed = {(row['frame_index'], row['repetition'], row['variant']): row for row in rows}
    expected = {(i, rep, kind) for i in range(FRAME_COUNT) for rep in range(REPEATS)
                for kind in ('r5', 'zstd_raw')}
    if len(rows) != len(indexed) or set(indexed) != expected:
        raise ValueError('exact 720 paired encode/decode identities required')
    paired = []
    series = {kind: {} for kind in ('r5', 'zstd_raw')}
    ratio_body = []
    projection = []
    timing_fields = ('encode_wall_ns', 'encode_process_ns', 'decode_wall_ns',
                     'decode_process_ns', 'compressed_bytes', 'full_json_body_bytes')
    for frame in plan['frames']:
        index = frame['frame_index']
        measured = {}
        for kind in series:
            group = [indexed[index, rep, kind] for rep in range(REPEATS)]
            if len({r['compressed_sha256'] for r in group}) != 1:
                raise ValueError('same input and variant produced different compressed bytes')
            measured[kind] = {key: float(np.median([row[key] for row in group])) for key in timing_fields}
            if index:
                series[kind][index] = measured[kind]
        a, b = measured['r5'], measured['zstd_raw']
        ratio = b['full_json_body_bytes'] / a['full_json_body_bytes']
        ratio_body.append(ratio)
        if not index:
            continue
        relative_encode = b['encode_wall_ns'] / a['encode_wall_ns']
        extra_decode_sec = max(0., b['decode_wall_ns'] - a['decode_wall_ns']) / 1e9
        old = frame['recorded_timing']
        # Preserve every observed term except the encoder. Do not credit a
        # faster local decode or any assumed transmission improvement.
        projected = (old['roundtrip_sec'] - old['encode_sec']
                     + old['encode_sec'] * relative_encode + extra_decode_sec)
        projection.append(projected)
        paired.append(dict(frame_index=index, encode_ratio=relative_encode,
            json_body_ratio=ratio, positive_local_decode_delta_sec=extra_decode_sec,
            projected_roundtrip_sec=projected))
    stats = {kind: {key: statistic([row[key] for row in data.values()]) for key in timing_fields}
             for kind, data in series.items()}
    fixed_ratio = stats['zstd_raw']['encode_wall_ns']['p95'] / stats['r5']['encode_wall_ns']['p95']
    candidate_phases = {}
    for key in ('candidate_encode_phases_ns', 'candidate_decode_phases_ns'):
        category = []
        for index in range(1, FRAME_COUNT):
            reps = [indexed[index, rep, 'zstd_raw'][key] for rep in range(REPEATS)]
            category.append({phase: float(np.median([record[phase] for record in reps]))
                             for phase in reps[0]})
        candidate_phases[key] = {phase: statistic([row[phase] for row in category])
                                 for phase in category[0]}
    projection_summary = statistic(projection)
    checks = dict(no_new_payload_growth_above_2_percent=max(ratio_body) <= plan['maximum_full_body_size_ratio'],
        fixed_p95_encode_ratio_has_r1657_headroom=fixed_ratio <= plan['maximum_fixed_encode_ratio_with_no_other_changes'],
        per_frame_projection_with_decode_cost_has_r1657_headroom=projection_summary['p95'] <= plan['target_15hz_sec'])
    return dict(warm=stats, candidate_phases=candidate_phases, paired_warm=paired,
        offline_go_no_go=dict(go=all(checks.values()), checks=checks,
            fixed_p95_encode_ratio=fixed_ratio,
            fixed_p95_encode_ratio_ceiling=plan['maximum_fixed_encode_ratio_with_no_other_changes'],
            maximum_json_body_ratio=max(ratio_body), max_json_body_ratio_ceiling=plan['maximum_full_body_size_ratio'],
            projected_roundtrip_sec=projection_summary, projected_target_sec=plan['target_15hz_sec'],
            deferred_transport_growth_model=True,
            projection_is_hypothetical=True, windows_native_codec_speed_claimed=False))


def run(inputs_ref):
    began = time.monotonic()
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    host_ns = os.environ.get('INTEGRATED_HOST_NET_NS')
    if (os.environ.get('INTEGRATED_SANDBOX') != '1' or not host_ns
            or os.readlink('/proc/self/ns/net') == host_ns):
        raise RuntimeError('isolated offline namespace required')
    if (not output.is_absolute() or output.resolve(strict=True) != output
            or SSD_ROOT not in output.parents
            or Path(os.environ['INTEGRATED_EXPERIMENT_ROOT']) != SSD_ROOT):
        raise ValueError('fresh SSD-owned runner output required')
    if any((output / key).exists() for key in ('criteria.json', 'rows.jsonl', 'results.json')):
        raise FileExistsError('one finite invocation only')
    if inputs_ref['sha256'] != INPUT_MANIFEST_SHA256:
        raise ValueError('exact R1657 input manifest required')
    plan = load(inputs_ref)
    if (plan.get('kind') != 'r1657_offline_raw_zstd_rgbd'
            or [frame['frame_index'] for frame in plan['frames']] != list(range(FRAME_COUNT))):
        raise ValueError('all exact 120 R1657 frames required')
    sys.path.insert(0, str(HERE))
    from zstd_raw_rgbd import ENCODING, LocalZstdRGBD

    def watchdog():
        if time.monotonic() - began >= MAX_TIME_SEC:
            raise TimeoutError('finite local codec wall budget reached')

    native_ref = plan['native_library']
    library = checked_path(native_ref)
    original = original_codec(plan)
    rollback_refs = [inputs_ref, reference(__file__), reference(HERE / 'zstd_raw_rgbd.py'),
                     native_ref, plan['retained_r5_bundle'], *plan['refs'].values()]
    criterion = write_new(output / 'criteria.json', dict(schema=1, inputs=inputs_ref,
        source_refs=rollback_refs, variant='single-thread raw ordered RGB8/f32le Zstd 1.4.4 level 1',
        sole_comparison_factor='lossless codec and required diagnostic inverse',
        reps=REPEATS, exactly_encodes=ENCODE_COUNT, exactly_timed_decodes=ENCODE_COUNT,
        thread_scope='single codec calling thread, no asynchronous jobs',
        negative_names=list(NEGATIVE_NAMES), row_limit_bytes=ROW_LIMIT_BYTES,
        max_local_wall_sec=MAX_TIME_SEC, fresh_windows_rpc_calls=0, physical_steps=0,
        prior_checked_sensor_run=plan['refs']['history'], actual_windows_realtime_accepted=False))
    rows = []
    negatives = []
    result_path = output / 'results.json'
    report = dict(schema=1, criteria=criterion, file_inputs_preserved=True,
        component_complete=False, physical_steps=0, complete_task_trials=0,
        runtime_scope='offline Ubuntu, no Windows, network, rendering or hardware')
    try:
        with LocalZstdRGBD(library) as codec, (output / 'rows.jsonl').open('xb') as stream:
            encoders = dict(r5=original['encode_pixels'], zstd_raw=codec.encode_pixels)
            decoders = dict(r5=original['decode_pixels'], zstd_raw=codec.decode_pixels)
            for frame in plan['frames']:
                watchdog()
                index = frame['frame_index']
                frozen = [frame[key] for key in ('response', 'consumed', 'depth_reference')]
                rollback_refs += frozen
                reply, consumer, depth_ref = (load(ref) for ref in frozen)
                ident = frame['identity']
                if (ident != {key: reply[key] for key in ident}
                        or ident != {key: consumer[key] for key in ident}
                        or consumer['response_sha256'] != frame['response']['sha256']
                        or reply['pixels_sha256'] != consumer['pixels_sha256']
                        or depth_ref['response'] != frame['response']
                        or depth_ref['consumed'] != frame['consumed']):
                    raise ValueError('R1657 frozen response/receipt/time binding differs')
                rgb, depth = original['decode_pixels'](reply)
                depth_bytes = depth.tobytes()
                rgb_bytes = rgb.tobytes()
                pixels = frame['pixels_sha256']
                if (sha(depth_bytes) != depth_ref['depth_sha256']
                        or list(depth.shape) != depth_ref['depth_shape'] or depth.dtype.str != depth_ref['depth_dtype']
                        or sha(rgb_bytes + depth_bytes) != pixels):
                    raise ValueError('frozen pixel/depth bytes differ')
                npy = io.BytesIO()
                np.save(npy, depth, allow_pickle=False)
                if (sha(npy.getvalue()) != depth_ref['original_npy_sha256']
                        or len(npy.getvalue()) != depth_ref['original_npy_bytes']):
                    raise ValueError('original exact depth NPY bytes differ')
                for rep in range(REPEATS):
                    order = ('r5', 'zstd_raw') if (index + rep) % 2 == 0 else ('zstd_raw', 'r5')
                    for rank, kind in enumerate(order):
                        watchdog()
                        cpu0 = time.process_time_ns()
                        t0 = time.perf_counter_ns()
                        encoded = encoders[kind](rgb, depth)
                        encode_ns = time.perf_counter_ns() - t0
                        encode_cpu_ns = time.process_time_ns() - cpu0
                        cpu1 = time.process_time_ns()
                        t1 = time.perf_counter_ns()
                        rep_rgb, rep_depth = decoders[kind](encoded)
                        decode_ns = time.perf_counter_ns() - t1
                        decode_cpu_ns = time.process_time_ns() - cpu1
                        expected_encoding = ENCODING if kind == 'zstd_raw' else 'left_delta_planes_zlib1_v1'
                        if (encoded['encoding'] != expected_encoding or encoded['pixels_sha256'] != pixels
                                or rep_rgb.dtype != rgb.dtype or rep_depth.dtype != depth.dtype
                                or rep_rgb.shape != rgb.shape or rep_depth.shape != depth.shape
                                or rep_rgb.tobytes() != rgb_bytes or rep_depth.tobytes() != depth_bytes):
                            raise ValueError('codec changed exact RGB-D bytes or encoding token')
                        packed = base64.b64decode(encoded['pixels_b64'], validate=True)
                        row = dict(frame_index=index, repetition=rep, pair_rank=rank, variant=kind,
                            identity=ident, signature=pixels, compressed_sha256=sha(packed),
                            compressed_bytes=len(packed), full_json_body_bytes=len(json_bytes(dict(reply, **encoded))),
                            encode_wall_ns=encode_ns, encode_process_ns=encode_cpu_ns,
                            decode_wall_ns=decode_ns, decode_process_ns=decode_cpu_ns,
                            exact_rgbd_reconstruction=True)
                        if kind == 'zstd_raw':
                            row.update(candidate_encode_phases_ns=codec.last_encode_phases_ns,
                                       candidate_decode_phases_ns=codec.last_decode_phases_ns)
                            if index == 0 and rep == 0:
                                negatives = malformed_controls(codec, encoded, packed, rgb, depth)
                        data = json_bytes(row) + b'\n'
                        if stream.tell() + len(data) > ROW_LIMIT_BYTES:
                            raise RuntimeError('bounded row storage limit reached')
                        stream.write(data)
                        rows.append(row)
            report['native_runtime_version'] = codec.version
        if tuple(n['name'] for n in negatives) != NEGATIVE_NAMES:
            raise RuntimeError('invalid input controls incomplete')
        for ref in rollback_refs:
            watchdog()
            checked_path(ref)
        report.update(timing_report(plan, rows))
        report['component_complete'] = True
    except BaseException as exc:
        report['failure'] = dict(type=type(exc).__name__, message=str(exc))
        raise
    finally:
        path = output / 'rows.jsonl'
        report.update(executed=len(rows), negative_controls=negatives, wall_sec=time.monotonic() - began,
                      peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                      rows=reference(path) if path.exists() else None,
                      windows_tested=False, render_realtime_target_passed=False, install_authorized=False)
        write_new(result_path, report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, default=HERE / 'inputs.json')
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args()
    if args.run:
        run(reference(args.inputs))
    else:
        print(json.dumps(dict(staged_only=True, execution_started=False,
                              inputs=reference(args.inputs), max_wall_sec=MAX_TIME_SEC)))
