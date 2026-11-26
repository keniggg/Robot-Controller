"""Staged offline component comparison. Default: describe; never launches a job.

Execution requires the existing kernel-isolated offline runner and a fresh SSD
output. No Windows worker, network client, ROS, MuJoCo or prediction import.
The sole codec difference is zlib level-1 default strategy versus Z_RLE.
"""
import argparse
import ast
import base64
import copy
import hashlib
import io
import json
import os
from pathlib import Path
import platform
import resource
import sys
import time
import zipfile
import zlib


HERE = Path(__file__).resolve().parent
INPUTS = HERE / 'inputs.json'
SSD_ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
REPEATS = 3
MAX_ENCODE_CALLS = 120 * REPEATS * 2
WALL_BUDGET_SEC = 180.
OUTPUT_BYTES_LIMIT = 4 * 1024**2


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def dumps(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'),
                      ensure_ascii=False, allow_nan=False).encode()


def reference(path):
    path = Path(path)
    if not path.is_absolute() or path.resolve(strict=True) != path:
        raise ValueError('canonical read-only input required')
    raw = path.read_bytes()
    return dict(path=str(path), sha256=sha(raw), bytes=len(raw))


def checked(ref):
    path = Path(ref['path'])
    actual = reference(path)
    if actual['sha256'] != ref['sha256'] or actual['bytes'] != ref['bytes']:
        raise ValueError('frozen input changed: ' + str(path))
    return path


def write_new(path, value):
    raw = dumps(value) + b'\n'
    with Path(path).open('xb') as stream:
        stream.write(raw)
    if Path(path).read_bytes() != raw:
        raise OSError('output readback differs')


def derive_codecs(plan):
    """Compile only three retained, pure codec functions; never the worker."""
    archive = checked(plan['r5_bundle'])
    with zipfile.ZipFile(archive) as packed:
        source = packed.read('render_wire.py')
    if sha(source) != plan['r5_render_wire_sha256']:
        raise ValueError('retained R5 wire source differs')
    tree = ast.parse(source, filename=str(archive) + '!render_wire.py')
    selected = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                and node.name in ('digest', 'encode_pixels', 'decode_pixels')]
    if [node.name for node in selected] != ['digest', 'encode_pixels', 'decode_pixels']:
        raise ValueError('exact original R5 codec functions absent')
    baseline_ast = ast.Module(body=selected, type_ignores=[])
    baseline_dump = ast.dump(baseline_ast, include_attributes=False)
    import re
    namespace = dict(base64=base64, zlib=zlib, sha=sha, re=re,
                     WIDTH=653, HEIGHT=489, PIXEL_BYTES=653 * 489 * 7)
    exec(compile(ast.fix_missing_locations(baseline_ast),
                 str(archive) + '!retained_R5_codec', 'exec'), namespace)

    changed_tree = ast.parse(source)
    changed = [node for node in changed_tree.body if isinstance(node, ast.FunctionDef)
               and node.name in ('digest', 'encode_pixels', 'decode_pixels')]
    candidate_ast = ast.Module(body=changed, type_ignores=[])
    changes = []

    class RleOnly(ast.NodeTransformer):
        def visit_Call(self, node):
            if (isinstance(node.func, ast.Attribute)
                    and isinstance(node.func.value, ast.Name)
                    and node.func.value.id == 'zlib' and node.func.attr == 'compress'
                    and ast.dump(node, include_attributes=False)
                    == ast.dump(ast.parse('zlib.compress(transformed, 1)',
                                          mode='eval').body,
                                include_attributes=False)):
                changes.append(ast.dump(node, include_attributes=False))
                return ast.copy_location(ast.Call(
                    func=ast.Name(id='_rle_compress', ctx=ast.Load()),
                    args=[ast.Name(id='transformed', ctx=ast.Load())],
                    keywords=[]), node)
            return self.generic_visit(node)

    candidate_ast = RleOnly().visit(candidate_ast)
    if len(changes) != 1:
        raise ValueError('candidate must change exactly one compression call')
    candidate_dump = ast.dump(candidate_ast, include_attributes=False)

    class Undo(ast.NodeTransformer):
        def visit_Call(self, node):
            if isinstance(node.func, ast.Name) and node.func.id == '_rle_compress':
                return ast.copy_location(ast.parse('zlib.compress(transformed, 1)',
                                                   mode='eval').body, node)
            return self.generic_visit(node)

    rollback = Undo().visit(copy.deepcopy(candidate_ast))
    if ast.dump(rollback, include_attributes=False) != baseline_dump:
        raise ValueError('AST rollback does not equal original codec functions')

    def rle_compress(transformed):
        compressor = zlib.compressobj(level=1, strategy=zlib.Z_RLE)
        return compressor.compress(transformed) + compressor.flush()

    candidate = dict(base64=base64, zlib=zlib, sha=sha, re=re,
                     WIDTH=653, HEIGHT=489, PIXEL_BYTES=653 * 489 * 7,
                     _rle_compress=rle_compress)
    exec(compile(ast.fix_missing_locations(candidate_ast),
                 str(archive) + '!R5_Z_RLE_candidate', 'exec'), candidate)
    return namespace, candidate, dict(
        original_functions_ast_sha256=sha(baseline_dump.encode()),
        candidate_functions_ast_sha256=sha(candidate_dump.encode()),
        exact_ast_changes=1, rollback_equals_original=True,
        original_call='zlib.compress(transformed, 1)',
        candidate_call='compressobj(level=1, strategy=Z_RLE); compress+flush',
        transform_and_pixel_digest_ast_unchanged=True)


def summarize(values, np):
    values = np.asarray(values, dtype=float)
    return dict(count=len(values), minimum=float(values.min()),
                mean=float(values.mean()), p50=float(np.percentile(values, 50)),
                p95=float(np.percentile(values, 95)), maximum=float(values.max()))


def run(plan, manifest_ref):
    began = time.monotonic()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('existing kernel-isolated runner required; no host fallback')
    host_ns = os.environ.get('INTEGRATED_HOST_NET_NS')
    if not host_ns or os.readlink('/proc/self/ns/net') == host_ns:
        raise RuntimeError('actual network namespace isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if (not output.is_absolute() or output.resolve(strict=True) != output
            or SSD_ROOT not in output.parents
            or Path(os.environ['INTEGRATED_EXPERIMENT_ROOT']) != SSD_ROOT):
        raise ValueError('fresh runner-bound verified SSD output required')
    if any((output / name).exists() for name in ('criteria.json', 'rows.jsonl', 'results.json')):
        raise FileExistsError('no repeat or overwrite of prior component output')
    if (plan['kind'] != 'staged_offline_R5_zlib_strategy_comparison'
            or plan['maximum_frames'] != 120 or len(plan['frames']) != 120
            or [frame['frame_index'] for frame in plan['frames']] != list(range(120))):
        raise ValueError('all 120 predeclared historical frames required')
    import numpy as np
    original, candidate, derivation = derive_codecs(plan)
    variants = dict(default=original['encode_pixels'], rle=candidate['encode_pixels'])
    decoder = original['decode_pixels']
    if reference(Path(__file__).resolve()) != plan['helper']:
        raise ValueError('staged helper source changed')
    refs = [manifest_ref, plan['helper']]
    refs += [plan[key] for key in ('r5_bundle', 'history_results',
             'channel_events', 'rgbd_frames', 'broker_events')]
    refs += [frame[key] for frame in plan['frames']
             for key in ('response', 'consumed', 'depth_reference')]
    # Verify source files outside all encode timers. Every read is SHA bound.
    for ref in refs:
        if time.monotonic() - began >= WALL_BUDGET_SEC:
            raise TimeoutError('finite component wall budget reached during input checks')
        checked(ref)
    process = dict(python=sys.version, executable=sys.executable,
                   platform=platform.platform(), numpy=np.__version__,
                   zlib_compile=zlib.ZLIB_VERSION,
                   zlib_runtime=getattr(zlib, 'ZLIB_RUNTIME_VERSION', None),
                   affinity=sorted(os.sched_getaffinity(0)),
                   load_average=os.getloadavg(),
                   thread_env={key: os.environ.get(key) for key in (
                       'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')})
    criteria = dict(plan=manifest_ref, helper=reference(Path(__file__).resolve()),
                    derivation=derivation, process=process,
                    repeats_per_frame=REPEATS, maximum_encode_calls=MAX_ENCODE_CALLS,
                    warm_indices=list(range(1, 120)), first_index_separate=0,
                    pairing='AB if (frame+repeat) even, otherwise BA',
                    primary='p95 across 119 per-frame median-of-3 encode wall times',
                    secondary='all 357 warm encode calls, no sample exclusion',
                    measured_scope='Ubuntu CPU-only codec; excludes render/network/consumer',
                    target_sec=1 / 15, target_is_task_gate=False,
                    windows_speedup_inferred=False, live_rpc_calls=0,
                    physical_steps=0, complete_task_trials=0, lift_tested=False,
                    original_timestamps_preserved=True,
                    wall_watchdog_sec=WALL_BUDGET_SEC,
                    encoded_payloads_saved=False, maximum_rows_bytes=OUTPUT_BYTES_LIMIT,
                    hard_job_watchdog_owned_by_existing_runner=True)
    write_new(output / 'criteria.json', criteria)
    rows = []
    failure = None
    encoded_count = 0
    try:
        with (output / 'rows.jsonl').open('xb') as stream:
            for frame in plan['frames']:
                if time.monotonic() - began >= WALL_BUDGET_SEC:
                    raise TimeoutError('finite component wall budget reached')
                reply = json.loads(checked(frame['response']).read_bytes())
                receipt = json.loads(checked(frame['consumed']).read_bytes())
                depth_ref = json.loads(checked(frame['depth_reference']).read_bytes())
                ident = {key: reply[key] for key in plan['identity_fields']}
                if ident != frame['identity'] or ident != {
                        key: receipt[key] for key in plan['identity_fields']}:
                    raise ValueError('original frame identity or timestamp differs')
                rgb, depth = decoder(reply)
                raw_pixels = rgb.tobytes() + depth.astype('<f4', copy=False).tobytes()
                if sha(raw_pixels) != frame['pixels_sha256']:
                    raise ValueError('original lossless RGB-D pixel hash differs')
                if (sha(depth.tobytes()) != depth_ref['depth_sha256']
                        or list(depth.shape) != depth_ref['depth_shape']
                        or depth.dtype.str != depth_ref['depth_dtype']):
                    raise ValueError('saved depth reference differs')
                npy = io.BytesIO()
                np.save(npy, depth, allow_pickle=False)
                if (sha(npy.getvalue()) != depth_ref['original_npy_sha256']
                        or len(npy.getvalue()) != depth_ref['original_npy_bytes']):
                    raise ValueError('saved original depth NPY bytes differ')
                for repetition in range(REPEATS):
                    order = ('default', 'rle') if (frame['frame_index'] + repetition) % 2 == 0 else ('rle', 'default')
                    for rank, variant in enumerate(order):
                        if encoded_count >= MAX_ENCODE_CALLS:
                            raise RuntimeError('finite maximum encode count reached')
                        if time.monotonic() - began >= WALL_BUDGET_SEC:
                            raise TimeoutError('finite component wall budget reached')
                        cpu_start = time.process_time_ns()
                        wall_start = time.perf_counter_ns()
                        encoded = variants[variant](rgb, depth)
                        wall_ns = time.perf_counter_ns() - wall_start
                        cpu_ns = time.process_time_ns() - cpu_start
                        encoded_count += 1
                        restored_rgb, restored_depth = decoder(encoded)
                        if (encoded['encoding'] != 'left_delta_planes_zlib1_v1'
                                or encoded['pixels_sha256'] != frame['pixels_sha256']
                                or restored_rgb.tobytes() != rgb.tobytes()
                                or restored_depth.tobytes() != depth.tobytes()
                                or restored_rgb.dtype != rgb.dtype
                                or restored_depth.dtype != depth.dtype):
                            raise ValueError('candidate changed decoded pixels/schema')
                        packed = base64.b64decode(encoded['pixels_b64'], validate=True)
                        wire_reply = dict(reply, **encoded)
                        # Same original metadata/timing field lengths: isolate
                        # the encoded payload size effect, not Python formatting.
                        body_bytes = len(dumps(wire_reply))
                        row = dict(frame_index=frame['frame_index'], identity=ident,
                                   repetition=repetition, pair_rank=rank, variant=variant,
                                   encode_wall_sec=wall_ns / 1e9,
                                   encode_process_cpu_sec=cpu_ns / 1e9,
                                   pixels_sha256=encoded['pixels_sha256'],
                                   compressed_sha256=sha(packed),
                                   compressed_bytes=len(packed),
                                   base64_bytes=len(encoded['pixels_b64']),
                                   full_json_body_bytes=body_bytes,
                                   source_json_body_bytes=frame['source_json_body_bytes'],
                                   original_compressed_bytes_equal=(
                                       encoded['pixels_b64'] == reply['pixels_b64']),
                                   exact_pixel_reconstruction=True,
                                   reply_source=frame['response'])
                        raw = dumps(row) + b'\n'
                        if stream.tell() + len(raw) > OUTPUT_BYTES_LIMIT:
                            raise RuntimeError('finite output byte ceiling reached')
                        stream.write(raw)
                        rows.append(row)
        if encoded_count != MAX_ENCODE_CALLS:
            raise ValueError('incomplete finite comparison')
        expected_calls = {(index, repetition, variant)
                          for index in range(120) for repetition in range(REPEATS)
                          for variant in ('default', 'rle')}
        actual_calls = {(row['frame_index'], row['repetition'], row['variant'])
                        for row in rows}
        if actual_calls != expected_calls or len(rows) != len(expected_calls):
            raise ValueError('omitted, duplicated or unknown comparison call')
        # Recheck every original input after the comparison, without rewriting.
        for ref in refs:
            if time.monotonic() - began >= WALL_BUDGET_SEC:
                raise TimeoutError('finite component wall budget reached during final checks')
            checked(ref)
    except BaseException as exc:
        failure = type(exc).__name__ + ': ' + str(exc)
    warm = [row for row in rows if row['frame_index'] > 0]
    stats = {}
    for variant in ('default', 'rle'):
        selected = [row for row in warm if row['variant'] == variant]
        if not selected:
            continue
        per_frame = [float(np.median([r['encode_wall_sec'] for r in selected
                                     if r['frame_index'] == index]))
                     for index in range(1, 120)
                     if any(r['frame_index'] == index for r in selected)]
        stats[variant] = dict(
            per_frame_median_encode_wall_sec=summarize(per_frame, np),
            all_warm_encode_wall_sec=summarize([r['encode_wall_sec'] for r in selected], np),
            all_warm_encode_process_cpu_sec=summarize([r['encode_process_cpu_sec'] for r in selected], np),
            full_json_body_bytes=summarize([r['full_json_body_bytes'] for r in selected], np),
            compressed_bytes=summarize([r['compressed_bytes'] for r in selected], np))
    result = dict(component_complete=failure is None,
                  failure=failure, encode_calls=encoded_count,
                  input_frame_count=120, stats=stats,
                  wall_sec=time.monotonic() - began,
                  max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  source_files_rechecked_unchanged=failure is None,
                  baseline_15hz_target_sec=1 / 15,
                  encode_component_is_not_full_roundtrip=True,
                  transport_size_warning='larger payload may erase encode benefit; no network run here',
                  windows_speedup_inferred=False, windows_tested=False,
                  realtime_15hz_passed=None, sensor_qualification_passed=None,
                  physical_steps=0, full_task_success_inferred=False,
                  criteria=reference(output / 'criteria.json'),
                  rows=reference(output / 'rows.jsonl'))
    if failure is None:
        paired = []
        for index in range(1, 120):
            frame_rows = [row for row in rows if row['frame_index'] == index]
            default = [row for row in frame_rows if row['variant'] == 'default']
            rle = [row for row in frame_rows if row['variant'] == 'rle']
            default_time = float(np.median([row['encode_wall_sec'] for row in default]))
            rle_time = float(np.median([row['encode_wall_sec'] for row in rle]))
            paired.append(dict(frame_index=index,
                               encode_wall_reduction_sec=default_time - rle_time,
                               candidate_over_default_wall_ratio=rle_time / default_time,
                               full_json_body_ratio=rle[0]['full_json_body_bytes'] / default[0]['full_json_body_bytes']))
        result['paired_warm'] = dict(
            frame_count=119,
            encode_wall_reduction_sec=summarize([row['encode_wall_reduction_sec'] for row in paired], np),
            candidate_over_default_wall_ratio=summarize([row['candidate_over_default_wall_ratio'] for row in paired], np),
            full_json_body_ratio=summarize([row['full_json_body_ratio'] for row in paired], np),
            interpretation='local paired codec evidence only; transport and Windows may differ')
    write_new(output / 'results.json', result)
    if failure:
        raise RuntimeError(failure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, default=INPUTS)
    parser.add_argument('--run', action='store_true',
                        help='requires existing isolated offline runner; does not launch it')
    args = parser.parse_args()
    plan = json.loads(args.inputs.read_bytes())
    if not args.run:
        print(json.dumps(dict(staged_only=True, executed=False,
                              input_manifest=reference(args.inputs.resolve()),
                              frame_count=len(plan['frames']), repetitions=REPEATS,
                              maximum_encode_calls=MAX_ENCODE_CALLS,
                              windows_code_changed=False, maximum_wall_sec=WALL_BUDGET_SEC,
                              output_backend='verified SSD through existing offline runner'), indent=2))
        return
    run(plan, reference(args.inputs.resolve()))


if __name__ == '__main__':
    main()
