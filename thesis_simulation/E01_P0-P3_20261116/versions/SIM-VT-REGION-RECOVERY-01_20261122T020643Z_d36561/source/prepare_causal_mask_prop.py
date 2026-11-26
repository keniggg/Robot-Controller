"""Prepare narrowly scoped per-branch inputs and hash-freeze the candidate before scoring."""
import argparse
import difflib
import json
from pathlib import Path
from regression_inputs import CONTACT, TRAJ, TRACK, SealedParents, digest, json_obj

Q03 = "SIM-VT-QUALITY-03_20261121T081244Z_ccee2e"
HOOK = "source_snapshot/propagation_variant/tracking_with_raster_hook.py"
INPUTS = "configs/candidate_inputs"
PREFIX = "CONTACT__nominal_prefix805"
FRAMES = ("frame_id","frame_uid","source_step","source_time_s","delivery_step","delivery_time_s",
          "camera_pose","camera_intrinsics","rgb","depth","support","accepted_anchor",
          "anchor_newly_delivered")


def dump(path, obj):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(obj, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


def schedule(reader, sequence, branch):
    if sequence == "CONTACT":
        path = 'raw/contact_attempt_001/vision/frames.jsonl'
        return reader.ref(CONTACT, path), reader.jsonl(CONTACT,path), 'detection_scheduled', 'accepted_detector_anchor'
    if sequence.startswith("view_"):
        path = f'datasets/derived/tracker_approved_index/{sequence}.jsonl'
        return reader.ref(TRACK, path), reader.jsonl(TRACK,path), 'detection_scheduled', 'accepted_detector_anchor'
    seal = reader.json(TRAJ, f'replays/{sequence}/prediction_seal.json')
    ledger = seal['branches'][branch]['deliveries']
    path, sha = ledger['path'], ledger['sha256']
    return reader.ref(TRAJ,path,sha), reader.jsonl(TRAJ,path,sha), 'branch_detector_scheduled', 'branch_anchor_accepted'


def prepare(root, versions):
    roster = root/"configs/regression_observations"
    seal = json_obj(roster/'observation_input_seal.json')
    reader = SealedParents(versions)
    seal_ref=reader.ref(Q03,'configs/regression_observations/observation_input_seal.json')
    if digest(roster/'observation_input_seal.json') != seal_ref['sha256']:
        raise ValueError('Changed local frozen roster')
    out = root/INPUTS
    out.mkdir()
    inputs = {}
    for filename, expected in seal['files'].items():
        source=roster/filename
        if digest(source)!=expected:
            raise ValueError(f'Frozen exposure roster changed: {source}')
        original=json_obj(source)
        metadata=original['metadata']
        sequence, branch = metadata['sequence'],metadata['observation_branch']
        ref, schedule_rows, scheduled_field, accepted_field = schedule(reader,sequence,branch)
        by_frame = {r['frame_id']:r for r in schedule_rows}
        if len(by_frame)!=len(schedule_rows) or len(by_frame)!=len(original['frames']):
            raise ValueError(f'Schedule roster mismatch in {filename}')
        frames=[]
        for row in original['frames']:
            f = {key:row[key] for key in FRAMES}
            s = by_frame[f['frame_id']]
            if s['source_step']!=f['source_step'] or ('delivery_step' in s and s['delivery_step']!=f['delivery_step']) or (
                bool(s[accepted_field])!=f['anchor_newly_delivered'] or (
                'frame_uid' in s and s['frame_uid']!=f['frame_uid'])):
                raise ValueError(f'Schedule provenance mismatch in {f["frame_uid"]}')
            f['detection_scheduled']=bool(s[scheduled_field])
            if f['anchor_newly_delivered'] and (not f['detection_scheduled'] or not f['accepted_anchor']):
                raise ValueError(f'Missing legal anchor for {f["frame_uid"]}')
            frames.append(f)
        shaped = {'metadata': metadata, 'frames': frames}
        dump(out/filename, shaped)
        inputs[filename[:-5]] = {
            'path':(out/filename).relative_to(root).as_posix(), 'sha256':digest(out/filename),
            'archive_schedule':ref, 'original_observation_manifest_sha256':expected, 'exposures':len(frames)}
        if sequence == 'CONTACT':
            name=PREFIX+'.json'
            dump(out/name, {**shaped,'frames':frames[:805]})
            inputs[PREFIX] = {'path':(out/name).relative_to(root).as_posix(), 'sha256':digest(out/name),
                'archive_schedule':ref, 'original_observation_manifest_sha256':expected, 'exposures':805}

    original=root/'source_snapshot/frozen_visual/tracking_algorithms.py'
    receipt=json_obj(root/'audit/visual_source_recovery.json')['source_records']
    if digest(original)!=receipt['tracker']['sha256']:
        raise ValueError('Tracker hash mismatch')
    before=original.read_text(encoding='utf-8')
    call = "        h, w = current.gray.shape\n        warp = cv2.warpAffine(pmask.astype(np.uint8), affine, (w, h), flags=cv2.INTER_NEAREST).astype(bool)\n"
    observe = '        model_residual = np.linalg.norm(old_xy @ affine[:, :2].T + affine[:, 2] - new_xy, axis=1)\n'
    if before.count(call)!=1 or before.count(observe)!=1:
        raise ValueError('Nonunique frozen hook site')
    default_hooks = """    def _observe_affine(self, affine):
        pass

    def _rasterize(self, previous, current, affine):
        height, width = current.gray.shape
        return cv2.warpAffine(previous.mask.astype(np.uint8), affine,
                              (width, height), flags=cv2.INTER_NEAREST).astype(bool)

"""
    site = '    def _flow(self, previous, current, diagnostics):\n'
    if before.count(site)!=1:
        raise ValueError('Nonunique frozen _flow definition')
    after=before.replace(site, default_hooks+site).replace(
        call,'        warp = self._rasterize(previous, current, affine)\n').replace(
        observe,'        self._observe_affine(affine)\n'+observe)
    hook = root/HOOK
    hook.parent.mkdir()
    hook.write_text(after,encoding='utf-8')
    diff=''.join(difflib.unified_diff(before.splitlines(keepends=True),after.splitlines(keepends=True),
        fromfile=original.relative_to(root).as_posix(),tofile=HOOK))
    (hook.parent/'tracker_raster_hook.patch').write_text(diff,encoding='utf-8')

    source_files=['source/mask_propagation.py','source/replay_causal_mask_prop.py',
                  'source/prepare_causal_mask_prop.py',HOOK,
                  'source_snapshot/propagation_variant/tracker_raster_hook.patch',
                  'source_snapshot/frozen_visual/tracking_algorithms.py',
                  'source_snapshot/frozen_visual/quality_gate.py',
                  'source_snapshot/frozen_visual/observation_pilot_vision.py',
                  'source_snapshot/frozen_visual/tracking_frozen.json',
                  'source_snapshot/frozen_visual/quality_protocol.json','source/region_support_q2.py',
                  'configs/q2_region_support.json','source/test_mask_propagation.py',
                  'logs/transform_correctness.json']
    checked = {key:digest(root/key) for key in source_files}
    verified = {'tracker':'source_snapshot/frozen_visual/tracking_algorithms.py',
                'tracker_config':'source_snapshot/frozen_visual/tracking_frozen.json',
                'quality':'source_snapshot/frozen_visual/quality_gate.py',
                'quality_config':'source_snapshot/frozen_visual/quality_protocol.json',
                'adapter':'source_snapshot/frozen_visual/observation_pilot_vision.py'}
    if any(checked[path]!=receipt[key]['sha256'] for key,path in verified.items()):
        raise ValueError('Frozen runtime asset mismatch')
    for file in ('source/region_support_q2.py','configs/q2_region_support.json'):
        reader.ref(Q03,file,checked[file])
    dump(root/'configs/causal_mask_prop_freeze.json',{
        'status':'FROZEN_BEFORE_CAUSAL_REPLAY_AND_SUPERVISION',
        'hypothesis':'single anchor-accumulated affine raster',
        'float_precision':'numpy.float64, 3x3 homogeneous forward pixel transform',
        'composition':'H_actual_reference_to_current @ C_anchor_to_actual_reference',
        'sampling':'cv2.INTER_NEAREST, BORDER_CONSTANT 0, no WARP_INVERSE_MAP, boolean H by W',
        'v2_scope':'current original dense projection/dilation/depth validation and filtered reference state; accumulated pre-depth warp can change the intersection; a joint representation+history effect',
        'failure_policy':'original tracker state reset on failure, associated affine chain cleared, only independently archived accepted detector may reseed',
        'reference_update':'candidate current original configured gates must succeed; Q1 and Q2 do not reset or mutate internal tracking reference',
        'input_scope':'RGB, axial depth, support, measured camera pose/calibration, schedule and legal delivered anchor, frame timing; fresh track/gate state per branch',
        'scoring_after_candidate_seal':True, 'iou_diagnostic_minimum':0.5,
        'outcomes':['paired IoU FP FN', 'paired old good/bad transitions', 'Q1/Q2 dispositions and paired errors', 'contact qualified candidate/exposure/tactile overlap'],
        'source_files':checked,'inputs':inputs,'q03_input_seal_ref':seal_ref,
        'new_mj_steps':0,'new_renders':0,'new_yolo_calls':0,'new_physical_runs':0,'new_hardware':0,
    })
    print(json.dumps({key:value['exposures'] for key,value in inputs.items()},indent=2))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--versions',type=Path)
    a=p.parse_args()
    prepare(a.root.resolve(strict=True),(a.versions or a.root.parent).resolve(strict=True))
