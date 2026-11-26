"""Lossless recovery and corruption rejection; no render or physical steps."""
import base64
import io
import json
import zlib
import numpy as np
import pytest

from .depth_record import retain,reconstruct,load_depth,reference_for_depth,npy_bytes
from .render_wire_v2 import encode_pixels,WIDTH,HEIGHT,identity
from .gpu_wire import sha
from .evidence import reference


def packet(tmp_path,legacy=False):
    rng=np.random.default_rng(731)
    rgb=rng.integers(0,256,(HEIGHT,WIDTH,3),dtype=np.uint8)
    depth=rng.uniform(.05,3,(HEIGHT,WIDTH)).astype(np.float32)
    depth[0,:4]=[0.,-0.,np.nextafter(np.float32(0),np.float32(1)),np.finfo(np.float32).max]
    pixels=encode_pixels(rgb,depth)
    if legacy:
        raw=rgb.tobytes()+depth.tobytes();pixels=dict(encoding='zlib_rgb8_depth_f32le',pixels_sha256=sha(raw),pixels_b64=base64.b64encode(zlib.compress(raw)).decode())
    reply=dict(session_id='render-'+'a'*32,run_id='mujoco-'+'b'*32,
        scene_sha256='0'*64,model_sha256='1'*64,state_sha256='2'*64,
        frame_index=0,sequence=17,cycle=0,stamp_ns=3_000_000_000,epoch_ns=1_000_000_000,
        simulation_time_sec=2.,**pixels)
    root=tmp_path/'channel';directory=root/'000000';directory.mkdir(parents=True)
    raw=json.dumps(reply).encode();(directory/'response.json').write_bytes(raw)
    receipt=dict(identity(reply),response_sha256=sha(raw),pixels_sha256=reply['pixels_sha256'])
    (directory/'consumed.json').write_text(json.dumps(receipt))
    prefix=tmp_path/'rgbd/000000';prefix.parent.mkdir()
    return root,directory,prefix,depth


@pytest.mark.parametrize('legacy',[False,True])
def test_every_npy_byte_and_signed_zero_preserved(tmp_path,legacy):
    root,directory,prefix,depth=packet(tmp_path,legacy);before=depth.tobytes()
    stream=io.BytesIO();np.save(stream,depth,allow_pickle=False);original=stream.getvalue()
    originals={p:reference(p) for p in directory.iterdir()}
    record=retain(prefix,depth,root);path=prefix.with_suffix('.depth.ref.json')
    assert not prefix.with_suffix('.depth.npy').exists()
    assert reconstruct(path)==original
    assert load_depth(path).tobytes()==before==depth.tobytes()
    assert reference_for_depth(prefix.with_suffix('.depth.npy'))==reference(path)
    assert record['original_npy_sha256']==sha(original)
    assert all(reference(p)==r for p,r in originals.items())


@pytest.mark.parametrize('failure',['response_changed','receipt_changed','recovery_hash','array_hash',
    'shape','dtype','frame','name','lossy'])
def test_corruption_cannot_recover_a_different_image(tmp_path,failure):
    root,directory,prefix,depth=packet(tmp_path);retain(prefix,depth,root)
    path=prefix.with_suffix('.depth.ref.json');value=json.loads(path.read_text())
    if failure=='response_changed':
        with (directory/'response.json').open('ab') as f:f.write(b' ')
    elif failure=='receipt_changed':
        with (directory/'consumed.json').open('ab') as f:f.write(b' ')
    elif failure=='recovery_hash':value['original_npy_sha256']='f'*64
    elif failure=='array_hash':value['depth_sha256']='f'*64
    elif failure=='shape':value['depth_shape']=[WIDTH,HEIGHT]
    elif failure=='dtype':value['depth_dtype']='float64'
    elif failure=='frame':value['frame_index']=1;value['original_npy_name']='000001.depth.npy'
    elif failure=='name':value['original_npy_name']='another.npy'
    elif failure=='lossy':value['lossless']=False
    path.write_text(json.dumps(value))
    with pytest.raises(ValueError):reconstruct(path)


@pytest.mark.parametrize('failure',['wrong_pixels','wrong_dtype','wrong_identity'])
def test_initial_capture_mismatch_is_rejected_before_record(tmp_path,failure):
    root,directory,prefix,depth=packet(tmp_path)
    if failure=='wrong_pixels':depth[0,0]=1.
    elif failure=='wrong_dtype':depth=depth.astype(np.float64)
    else:
        p=directory/'consumed.json';value=json.loads(p.read_text());value['sequence']+=1;p.write_text(json.dumps(value))
    with pytest.raises(ValueError):retain(prefix,depth,root)
    assert not prefix.with_suffix('.depth.ref.json').exists()


def test_legacy_file_and_no_overwrite(tmp_path):
    root,directory,prefix,depth=packet(tmp_path);p=prefix.with_suffix('.depth.npy')
    np.save(p,depth,allow_pickle=False)
    assert reference_for_depth(p)==reference(p)
    assert load_depth(p).tobytes()==depth.tobytes()
    with pytest.raises(FileExistsError):retain(prefix,depth,root)
