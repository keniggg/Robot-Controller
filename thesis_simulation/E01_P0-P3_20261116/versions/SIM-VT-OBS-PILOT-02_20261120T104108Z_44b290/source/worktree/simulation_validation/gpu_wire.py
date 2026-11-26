"""Portable, data-only CUDA bridge contract (stdlib; no robot or physics imports)."""
import base64
import hashlib
import io
import json
import math
from pathlib import Path
import re
import zipfile

MAX_BYTES = 16 * 1024 * 1024
IDENTITY = ('session_id', 'job_id', 'run_id', 'model_sha256', 'request_sha256')


def dumps(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode('utf-8')


def loads(raw):
    if len(raw) > MAX_BYTES:
        raise ValueError('bounded JSON exceeded')
    def invalid(value):
        raise ValueError('non-finite JSON: ' + value)
    def pairs(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError('duplicate JSON key: ' + key)
            result[key] = value
        return result
    return json.loads(raw, parse_constant=invalid, object_pairs_hook=pairs)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def sha_file(path):
    return sha(Path(path).read_bytes())


def atom(path, value):
    """Publish one complete local JSON value; unique staging prevents shared temp races."""
    import os
    import uuid
    path = Path(path)
    tmp = path.with_name('.' + path.name + '.' + uuid.uuid4().hex)
    try:
        with tmp.open('xb') as stream:
            stream.write(dumps(value) + b'\n')
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(path)
    finally:
        if tmp.exists():
            tmp.unlink()


def bytes_field(value, key, expected_sha):
    raw = base64.b64decode(value[key], validate=True)
    if len(raw) > MAX_BYTES or sha(raw) != expected_sha:
        raise ValueError('raw payload hash/size differs')
    return raw


def identity(value):
    if not isinstance(value, dict):
        raise ValueError('identity required')
    result = {key: value[key] for key in IDENTITY}
    for key in ('model_sha256', 'request_sha256'):
        if not isinstance(result[key], str) or not re.fullmatch('[0-9a-f]{64}', result[key]):
            raise ValueError('invalid SHA256 identity')
    if not re.fullmatch('gpu-[0-9a-f]{32}', result['session_id']):
        raise ValueError('invalid GPU session')
    if not re.fullmatch('[0-9a-f]{32}', result['job_id']):
        raise ValueError('invalid job identity')
    if not re.fullmatch('mujoco-[0-9a-f]{32}', result['run_id']):
        raise ValueError('actual MuJoCo session required')
    return result


def validate_payload(raw):
    value = loads(raw)
    required = {'encoding', 'data_npz_b64', 'request_id', 'snapshot_stamp_sec',
                'intrinsics', 'frame_id', 'stamp_sec', 'max_candidates',
                'max_gripper_width_m', 'candidate_width_tolerance_m'}
    if not isinstance(value, dict) or set(value) != required or value['encoding'] != 'npz_base64':
        raise ValueError('only original typed RGB-D prediction inputs are accepted')
    if type(value['request_id']) is not int or value['request_id'] <= 0:
        raise ValueError('positive original request ID required')
    for field in ('snapshot_stamp_sec', 'stamp_sec'):
        if type(value[field]) not in (float, int) or not math.isfinite(value[field]) or value[field] <= 0:
            raise ValueError('original positive finite timestamp required')
    # The original task explicitly sends zero: no SERVER-side width prefilter.
    # Ubuntu's unchanged CAD/clearance gate owns the real 50 mm jaw limit.
    # 300 is the recorded production far-field limit; near-field uses 12.
    width = value['max_gripper_width_m']
    tolerance = value['candidate_width_tolerance_m']
    if (type(value['max_candidates']) is not int or not 1 <= value['max_candidates'] <= 300
            or type(width) not in (int, float) or not math.isfinite(width)
            or not 0 <= width <= .05
            or type(tolerance) not in (int, float) or tolerance != 0):
        raise ValueError('bounded original candidates and server width-prefilter semantics required')
    intr = value['intrinsics']
    if set(intr) != {'width', 'height', 'fx', 'fy', 'cx', 'cy', 'depth_scale'}:
        raise ValueError('camera calibration only; no object truth')
    if any(type(intr[k]) is not int or not 1 <= intr[k] <= 4096 for k in ('width', 'height')):
        raise ValueError('bounded image dimensions required')
    if intr['width'] * intr['height'] > 4_000_000:
        raise ValueError('image dimensions exceeded')
    if any(type(intr[k]) not in (int, float) or not math.isfinite(intr[k]) for k in intr):
        raise ValueError('finite camera calibration required')
    if any(intr[k] <= 0 for k in ('fx', 'fy', 'depth_scale')):
        raise ValueError('positive camera calibration required')
    if not isinstance(value['frame_id'], str) or len(value['frame_id']) > 256:
        raise ValueError('bounded frame label required')
    blob = base64.b64decode(value['data_npz_b64'], validate=True)
    if len(blob) > 10 * 1024 * 1024:
        raise ValueError('compressed RGB-D too large')
    with zipfile.ZipFile(io.BytesIO(blob)) as archive:
        if sorted(archive.namelist()) != ['color_bgr.npy', 'depth_raw.npy']:
            raise ValueError('only color and depth arrays may cross the boundary')
        if sum(item.file_size for item in archive.infolist()) > 40 * 1024 * 1024:
            raise ValueError('uncompressed RGB-D too large')
    return value


def validate_job(job, session):
    if job.get('schema') != 1 or job.get('kind') != 'simulation_rgbd_prediction':
        raise ValueError('prediction-data job required; commands are not supported')
    ident = identity(job)
    if ident['session_id'] != session['session_id']:
        raise ValueError('foreign session')
    raw = bytes_field(job, 'request_b64', ident['request_sha256'])
    payload = validate_payload(raw)
    return ident, raw, payload


def validate_reply(reply, job, worker_id):
    if identity(reply) != identity(job) or reply.get('worker_id') != worker_id:
        raise ValueError('foreign response identity')
    raw = bytes_field(reply, 'response_b64', reply['response_sha256'])
    value = loads(raw)
    payload = validate_payload(bytes_field(job, 'request_b64', job['request_sha256']))
    if (value.get('request_id') != payload['request_id'] or
            value.get('snapshot_stamp_sec') != payload['snapshot_stamp_sec']):
        raise ValueError('original prediction correlation changed')
    return raw  # The original production client still validates the full v3 envelope.
