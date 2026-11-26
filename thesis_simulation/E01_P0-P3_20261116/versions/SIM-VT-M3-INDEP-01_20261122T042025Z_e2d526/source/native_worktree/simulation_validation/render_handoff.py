"""Ubuntu-only transport acknowledgments; pixels are validated by the isolated consumer.

The bridge checks bounded metadata before spooling untrusted pixels. It confirms
delivery only after the consumer validates that exact stored response and its
original pixel checksum before the unchanged source deadline.
"""
import time

from .gpu_wire import loads, sha
from .render_wire_v2 import (IDENTITY, PIXEL_BYTES, digest, finite, identity,
                             validate_renderer)


def validate_metadata(reply, job, worker_id):
    if identity(reply) != identity(job) or reply.get('worker_id') != worker_id:
        raise ValueError('frame/worker/source identity differs; no substitution')
    if set(reply) != set(IDENTITY) | {'worker_id', 'renderer', 'render_sec', 'encode_sec',
            'encoding', 'pixels_sha256', 'pixels_b64'}:
        raise ValueError('only RGB-D render response fields accepted')
    validate_renderer(reply['renderer'])
    finite(reply['render_sec'], 0, 120); finite(reply['encode_sec'], 0, 120)
    if reply['encoding'] not in ('zlib_rgb8_depth_f32le', 'left_delta_planes_zlib1_v1'):
        raise ValueError('lossless pixels required')
    digest(reply['pixels_sha256'])
    if not isinstance(reply['pixels_b64'], str) or len(reply['pixels_b64']) > 4 * PIXEL_BYTES:
        raise ValueError('bounded compressed pixels required')


def wait_validated_receipt(path, job, worker_id, reply, response_sha256, published_ns):
    """No receipt, cancelled decode, stale/source-mismatched receipt => no acceptance."""
    while time.monotonic_ns() < job['deadline_monotonic_ns']:
        if (path/'cancelled.json').exists():
            raise ValueError('consumer rejected or cancelled the exact frame')
        receipt_path = path/'consumed.json'
        if receipt_path.exists():
            if receipt_path.resolve(strict=True) != receipt_path.absolute():
                raise ValueError('consumer receipt symlink forbidden')
            receipt = loads(receipt_path.read_bytes())
            received = receipt.get('received_monotonic_ns')
            if (identity(receipt) != identity(job) or receipt.get('worker_id') != worker_id
                    or receipt.get('pixels_sha256') != reply['pixels_sha256']
                    or receipt.get('response_sha256') != response_sha256
                    or type(received) is not int
                    or not published_ns <= received <= time.monotonic_ns() < job['deadline_monotonic_ns']):
                raise ValueError('consumer receipt bytes, source or original deadline differ')
            return receipt
        time.sleep(.001)
    raise TimeoutError('original source deadline elapsed before validated consumer receipt')
