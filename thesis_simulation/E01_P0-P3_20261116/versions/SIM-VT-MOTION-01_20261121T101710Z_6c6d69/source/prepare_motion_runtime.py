"""Bind a small permanent insertion at the exact parent fitting boundary."""
import argparse
from difflib import unified_diff
from pathlib import Path

from prepare_causal_mask_prop import dump
from regression_inputs import digest, json_obj


OLD_HOOK = 'source_snapshot/propagation_variant/tracking_with_raster_hook.py'
NEW_HOOK = 'source_snapshot/motion_variant/tracker_motion_hook.py'
PATCH = 'source_snapshot/motion_variant/tracker_motion_hook.patch'
PARENT_FREEZE = 'configs/causal_mask_prop_freeze.json'
MOTION_FREEZE = 'configs/motion_runtime_freeze.json'
PREFIX = 'CONTACT__nominal_prefix1007'
NOMINAL = 'CONTACT__nominal'


def generate(parent):
    lookup = '''    def _select_motion_pool(self, previous, current, old_xy, new_xy, fb_errors):
        return old_xy, new_xy

    def _capture_motion_fit(self, affine, inliers, residual, hit):
        pass

'''
    src = parent.replace('    def _flow(self, previous, current, diagnostics):\n',
                         lookup+'    def _flow(self, previous, current, diagnostics):\n')
    original = '''        if keep_fb.sum() < c["min_inliers"]:
            raise Reject("too_few_forward_backward_consistent_features")
        old_xy, new_xy = old_uv[keep_fb].reshape(-1, 2), new_uv[keep_fb].reshape(-1, 2)
        affine, inliers = cv2.estimateAffinePartial2D(
'''
    modified = '''        old_xy, new_xy = old_uv[keep_fb].reshape(-1, 2), new_uv[keep_fb].reshape(-1, 2)
        old_xy, new_xy = self._select_motion_pool(previous, current, old_xy, new_xy, fb_err[keep_fb])
        if len(old_xy) < c["min_inliers"]:
            raise Reject("too_few_forward_backward_consistent_features")
        return self._fit_pool(previous, current, old_xy, new_xy, diagnostics)

    def _fit_pool(self, previous, current, old_xy, new_xy, diagnostics):
        c, pmask = self.cfg, previous.mask
        affine, inliers = cv2.estimateAffinePartial2D(
'''
    assert src.count(original)==1
    src=src.replace(original,modified)
    a = '        hit = inliers.reshape(-1).astype(bool) & (model_residual <= c["ransac_reprojection_max_px"])\n'
    assert src.count(a)==1
    return src.replace(a,a+'        self._capture_motion_fit(affine, inliers, model_residual, hit)\n')


def prepare(root):
    parent = json_obj(root/PARENT_FREEZE)
    for path, expected in parent['source_files'].items():
        if digest(root/path)!=expected:
            raise ValueError('MASK-PROP frozen source bytes differ: '+path)
    parent_source = (root/OLD_HOOK).read_text()
    output = generate(parent_source)
    (root/NEW_HOOK).parent.mkdir()
    with (root/NEW_HOOK).open('x') as f:
        f.write(output)
    with (root/PATCH).open('x') as f:
        f.writelines(unified_diff(parent_source.splitlines(True),output.splitlines(True),fromfile=OLD_HOOK,tofile=NEW_HOOK))
    inputs={k:v for k,v in parent['inputs'].items() if not k.endswith('_prefix805')}
    nominal = inputs[NOMINAL]
    f=root/nominal['path']
    assert digest(f)==nominal['sha256']
    parent_manifest=json_obj(f)
    path='configs/candidate_inputs/'+PREFIX+'.json'
    assert [f['frame_id'] for f in parent_manifest['frames'][:1007]]==list(range(1007))
    parent_manifest['frames']=parent_manifest['frames'][:1007]
    dump(root/path,parent_manifest)
    inputs[PREFIX]={**nominal,'path':path,'sha256':digest(root/path),'exposures':1007}
    cfg=json_obj(root/'source_snapshot/frozen_visual/tracking_frozen.json')
    scripts=[NEW_HOOK,PATCH,PARENT_FREEZE,'source/motion_context_veto.py','source/prepare_motion_runtime.py',
             'source/replay_motion.py','source/test_motion_context_veto.py','source/replay_legacy_mask_prop.py',
             'configs/legacy_observation_contract.json','audit/visual_source_recovery.json']
    lock={k:digest(root/k) for k in scripts}
    dump(root/MOTION_FREEZE,{
        'status':'FROZEN_BEFORE_MOTION_BRANCH_EXECUTION_AND_SUPERVISION',
        'development_scope':'sealed, previously seen archives; equal Q1/Q2 and propagation',
        'legacy_float_pool':'previous and current finite, forward and forward/backward-consistent float32 as produced by original code; before RANSAC',
        'intervention':'drop if at least one endpoint has a Q2 context vote; target and unknown otherwise survive',
        'reference':'latest causally delivered and admitted detector mask, identical Q2 Lab anchor and separability test; no predicted masks and no final Q2 decision',
        'endpoint_sampling':'original frame validity and numpy.rint nearest-even per axis, outside/nonfinite unknown; full BGR frame Lab via Q2 lab_bins',
        'fitting':'unchanged cv2.estimateAffinePartial2D/RANSAC, guards and V2 post-fit depth',
        'randomness':'original cv2 seed at tracker initialization; fixed pool A0/A1 set identical seed before each pair',
        'ransac_seed':cfg['ransac_seed'],
        'iou_min':.50,'scope':['same pool A0/A1','full causal 9 branch','CONTACT prefix through 1006'],
        'source_files':lock,'inputs':inputs,
        'supervision':False,'physics_trials':0,'mujoco_steps':0,'yolo_calls':0,'renders':0,
    })


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    prepare(p.parse_args().root.resolve(strict=True))
