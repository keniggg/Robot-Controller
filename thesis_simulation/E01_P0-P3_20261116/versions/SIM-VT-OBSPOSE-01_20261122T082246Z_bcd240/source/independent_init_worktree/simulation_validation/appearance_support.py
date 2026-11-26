"""Apply one frozen RGBA condition to the render-owned worktop only."""
import hashlib
import json
import math
from pathlib import Path

WORKTOP = 'carton_work_support_geom'


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for buf in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(buf)
    return h.hexdigest()


def require(condition, label):
    if not condition:
        raise RuntimeError(label)


def geometry_readback(capture):
    model = capture.m
    index = int(model.geom(WORKTOP).id)
    return {
        'support_geom_name': WORKTOP,
        'support_geom_id': index,
        'model_worktop_rgba': model.geom_rgba[index].tolist(),
        'geom_matid': int(model.geom_matid[index]),
        'geom_group': int(model.geom_group[index]),
        'geom_bodyid': int(model.geom_bodyid[index]),
    }


def scene_readback(capture):
    """Read exactly the draw geom after the normal RGB scene was updated."""
    native = geometry_readback(capture)
    index = native['support_geom_id']
    geom_type = int(capture.mj.mjtObj.mjOBJ_GEOM)
    scene = capture.r.scene
    drawn = [g for g in scene.geoms[:scene.ngeom]
             if int(g.objtype) == geom_type and int(g.objid) == index]
    require(len(drawn) == 1, 'WORKTOP_SCENE_OBJECT_NOT_UNIQUELY_DRAWN')
    geom = drawn[0]
    native.update(scene_worktop_rgba=geom.rgba.tolist(),
                  scene_worktop_matid=int(geom.matid) if hasattr(geom,'matid') else None,
                  scene_worktop_texid=int(geom.texid) if hasattr(geom,'texid') else None,
                  scene_worktop_category=int(geom.category),
                  scene_worktop_transparent=bool(geom.transparent) if hasattr(geom,'transparent') else None)
    return native


class WorktopAppearance:
    """No physics owner reference. Only Capture.m.geom_rgba can be changed."""

    def __init__(self, capture, appearance_config_path, model_path, renderer_source_path):
        path = Path(appearance_config_path).resolve(strict=True)
        cfg = json.loads(path.read_bytes())
        required = {'schema','condition_id','rgba','model_sha256','renderer_sha256','geom_name','scope'}
        require(required <= cfg.keys() and cfg['schema'] == 1 and cfg['scope'] == 'renderer_only'
                and cfg['geom_name'] == WORKTOP, 'INVALID_RENDERER_ONLY_APPEARANCE_CONFIG')
        require(isinstance(cfg['condition_id'],str) and bool(cfg['condition_id']),
                'INVALID_APPEARANCE_CONDITION_ID')
        rgba = cfg['rgba']
        require(isinstance(rgba,list) and len(rgba)==4 and
                all(type(x) in (int,float) and math.isfinite(x) and 0. <= x <= 1. for x in rgba),
                'INVALID_RENDERER_ONLY_RGBA')
        model_hash = sha(model_path)
        renderer_hash = sha(renderer_source_path)
        require(model_hash == cfg['model_sha256'] and renderer_hash == cfg['renderer_sha256'],
                'APPEARANCE_MODEL_OR_RENDERER_IDENTITY_MISMATCH')
        self.capture = capture
        base = geometry_readback(capture)
        self.index = base['support_geom_id']
        self.base = base
        # In the supported source scene the worktop has no material/texture
        # precedence. Refuse another scene instead of altering its materials.
        require(base['geom_matid'] == -1, 'WORKTOP_MATERIAL_OVERRIDE_NOT_SUPPORTED')
        target = capture.m.geom_rgba[self.index]
        expected = target.copy()
        expected[:] = rgba
        target[:] = expected
        self.expected = expected.tolist()
        self.identity = {
            'config_sha256': sha(path), 'config_path': str(path), 'condition_id': cfg['condition_id'],
            'scope': 'renderer_only', 'physical_model_sha256': model_hash,
            'visual_model_source_sha256': model_hash, 'renderer_sha256': renderer_hash,
            'adapter_sha256': sha(Path(__file__).resolve()), 'requested_rgba': list(rgba),
            'capture_init_model_worktop_rgba': base['model_worktop_rgba'],
        }
        self.before_render()

    def before_render(self):
        actual = geometry_readback(self.capture)
        require(all(actual[k] == self.base[k] for k in self.base if k!='model_worktop_rgba')
                and actual['model_worktop_rgba'] == self.expected,
                'WORKTOP_APPEARANCE_DID_NOT_PERSIST_ON_RENDER_COPY')

    def record(self):
        self.before_render()
        actual = scene_readback(self.capture)
        require(actual['scene_worktop_rgba'] == self.expected,
                'WORKTOP_DRAW_RGBA_DIFFERS_FROM_RENDER_COPY')
        return {**self.identity,**actual}
