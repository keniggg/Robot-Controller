"""Use the historical TRACK/Q1 replay dispatch rule for approved regular exposures."""
import argparse
from pathlib import Path

import replay_causal_mask_prop as shared
from prepare_causal_mask_prop import dump
from regression_inputs import QUALITY, TRACK, SealedParents, digest, json_obj


GROUPS = ("view_contact_01__nominal_archive", "view_clip_01__nominal_archive")
CONTRACT = "configs/legacy_observation_contract.json"
HANDLERS = {TRACK: "scripts/run_tracking.py", QUALITY: "scripts/replay_quality.py"}


class HistoricalConsumer:
    """Preserve chronological approved exposure IDs, including gaps for event images."""
    def __init__(self, delegate):
        self.delegate = delegate

    def __getattr__(self, name):
        return getattr(self.delegate, name)

    def __setattr__(self, name, value):
        if name == 'delegate':
            object.__setattr__(self,name,value)
        else:
            setattr(self.delegate,name,value)

    def consume(self, packet):
        frame = packet['frame']
        assert frame['regular_sample'] and self.last_received_frame < frame['frame_id']
        assert frame['source_step'] <= frame['delivery_step']
        self.last_received_frame = frame['frame_id']
        rgb, depth, support = (packet[k] for k in ('rgb_bgr','depth_m','depth_support'))
        outputs = self.tracker.step(frame, rgb, depth, support, packet['accepted_detector_mask'])
        result = {}
        for method in shared.METHODS:
            record, mask = outputs[method]
            record.update(is_new_observation=record['visual_quality_status'] in ('tracker_update', 'detector_seed')
                          and record['visual_valid'],
                          evidence_kind=('tracker' if record['tracker_valid'] else
                                         'detector' if record['detector_valid'] else None))
            gate, outside = self.gate.step(method, record, frame, rgb, depth, support, mask)
            result[method] = ({**record, **gate}, mask, self.tracker.rejected_proposals[method], outside)
        return result


def prepare(root, versions):
    reader = SealedParents(versions)
    snapshot = root/'source_snapshot/legacy'
    snapshot.mkdir()
    reference = {}
    for version, origin in HANDLERS.items():
        asset = reader.ref(version,origin)
        destination = snapshot/Path(origin).name
        with destination.open("xb") as file:
            file.write((versions/asset['path']).read_bytes())
        assert digest(destination)==asset['sha256'], origin
        reference[destination.relative_to(root).as_posix()] = asset
    inputs = {}
    freeze = json_obj(root/shared.FREEZE)
    for group in GROUPS:
        prefix = group.split('__')[0]
        path = f'datasets/derived/tracker_approved_index/{prefix}.jsonl'
        asset = reader.ref(TRACK,path)
        index = reader.jsonl(TRACK,path)
        exact = json_obj(root/freeze['inputs'][group]['path'])['frames']
        assert all(r['regular_sample'] and r['ingest_allowed'] and not r['archive_event_only'] for r in index)
        assert [r['frame_id'] for r in index] == [r['frame_id'] for r in exact]
        inputs[group] = {'legacy_original_roster':asset,
                        'gaps':[[b['frame_id'], c['frame_id']] for b,c in zip(index,index[1:])
                                if c['frame_id']-b['frame_id']>1]}
    dump(root/CONTRACT,{
        'status':'FROZEN_BEFORE_LEGACY_CANDIDATE_REPLAY',
        'historical_definition':'original TRACK direct sequential TrackerSuite.step; QUALITY-02 Gate keyed to original approved timestamped exposures; skipped event sample IDs preserved',
        'adapter_sha256':digest(Path(__file__)),'historic_frozen_dispatcher_sources':reference,
        'causal_core_freeze_sha256':digest(root/shared.FREEZE),
        'legacy_only':list(GROUPS),'inputs':inputs,'upstream_failed_adapter':'contiguous CONTACT estimator delivery assertion for event-only ID gaps',
    })


def run(root, versions, group):
    contract=json_obj(root/CONTRACT)
    assert contract['status']=='FROZEN_BEFORE_LEGACY_CANDIDATE_REPLAY'
    assert digest(Path(__file__))==contract['adapter_sha256'] and (
        digest(root/shared.FREEZE)==contract['causal_core_freeze_sha256'])
    for path,record in contract['historic_frozen_dispatcher_sources'].items():
        assert digest(root/path)==record['sha256']
    original = shared.consumer

    def legacy_consumer(root, receipt):
        worker, cv2, np, runtime = original(root,receipt)
        runtime['legacy_dispatcher'] = {
            'file':Path(__file__).name,'sha256':contract['adapter_sha256'],
            'contract_sha256':digest(root/CONTRACT),
        }
        return HistoricalConsumer(worker), cv2, np, runtime

    shared.consumer = legacy_consumer
    shared.replay(root,versions,group)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    switch=p.add_mutually_exclusive_group(required=True)
    switch.add_argument('--prepare',action='store_true')
    switch.add_argument('--group',choices=GROUPS)
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    if args.prepare:
        prepare(root,root.parent)
    else:
        run(root,root.parent,args.group)
