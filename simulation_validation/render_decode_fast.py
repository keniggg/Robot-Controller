"""Ubuntu-only lossless reconstruction into final buffers; Windows wire stays unchanged."""
import base64
import hashlib
import zlib

from .render_handoff import validate_metadata
from .render_wire_v2 import WIDTH, HEIGHT, PIXEL_BYTES, digest


def decode_pixels(value):
    import numpy as np
    encoding = value['encoding']
    if encoding not in ('zlib_rgb8_depth_f32le', 'left_delta_planes_zlib1_v1'):
        raise ValueError('lossless pixels required')
    digest(value['pixels_sha256'])
    if not isinstance(value['pixels_b64'],str) or len(value['pixels_b64']) > 4*PIXEL_BYTES:
        raise ValueError('bounded compressed pixels required')
    packed = base64.b64decode(value['pixels_b64'],validate=True)
    decoder = zlib.decompressobj(); transformed = decoder.decompress(packed,PIXEL_BYTES+1)
    if (len(transformed)!=PIXEL_BYTES or not decoder.eof or decoder.unused_data
            or decoder.unconsumed_tail):
        raise ValueError('pixel size or compressed stream differs')
    split = WIDTH*HEIGHT*3
    if encoding == 'left_delta_planes_zlib1_v1':
        rgb = np.empty((HEIGHT,WIDTH,3),np.uint8)
        bits = np.empty((HEIGHT,WIDTH),dtype='<u4')
        color_planes = np.frombuffer(transformed, np.uint8, count=split).reshape(3,HEIGHT,WIDTH)
        np.cumsum(color_planes,axis=2,dtype=np.uint8,out=rgb.transpose(2,0,1))
        bit_planes = np.frombuffer(transformed,np.uint8,offset=split).reshape(4,HEIGHT,WIDTH)
        np.copyto(bits.view(np.uint8).reshape(HEIGHT,WIDTH,4).transpose(2,0,1),bit_planes)
        np.cumsum(bits,axis=1,dtype=np.uint32,out=bits)
        depth = bits.view('<f4')
    else:
        rgb = np.frombuffer(transformed,np.uint8,count=split).reshape(HEIGHT,WIDTH,3).copy()
        depth = np.frombuffer(transformed,'<f4',offset=split).reshape(HEIGHT,WIDTH).copy()
    checksum=hashlib.sha256();checksum.update(rgb);checksum.update(depth)
    if checksum.hexdigest()!=value['pixels_sha256']:
        raise ValueError('original pixel hash differs')
    if not np.all(np.isfinite(depth)):raise ValueError('nonfinite rendered depth')
    return rgb,depth


def validate_reply(reply,job,worker_id):
    validate_metadata(reply,job,worker_id)
    return decode_pixels(reply)
