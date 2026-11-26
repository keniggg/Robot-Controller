"""Build observation-only manifests from sealed CONTACT, QUALITY-TRAJ and TRACK archives."""
import csv
import hashlib
import json
from pathlib import Path

CONTACT = 'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508'
TRAJ = 'SIM-VT-QUALITY-TRAJ-01_20261121T044849Z_8ea49b'
TRACK = 'SIM-VT-TRACK-01_20261119T072254Z_4f4936'
QUALITY = 'SIM-VT-QUALITY-02_20261119T075330Z_005cda'
METHODS = ('V1', 'V2')
SEQUENCES = (
    ('CONTACT', 'nominal'),
    *((t, b) for t in ('N1', 'N2', 'N3') for b in ('native', 'assumed_detector_delivery_gap')),
    ('view_contact_01', 'nominal_archive'),
    ('view_clip_01', 'nominal_archive'),
)
IDENTITY = ('rollout_id', 'trajectory_family_id', 'initialization_group_id',
            'parent_snapshot_id', 'physical_source_group_id', 'object_instance_id')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            h.update(block)
    return h.hexdigest()


def json_obj(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def csv_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        yield from csv.DictReader(stream)


class SealedParents:
    def __init__(self, root):
        self.root = Path(root).resolve(strict=True)
        self.inventory = {}
        self.verified = {}

    def ref(self, version, path, expected=None):
        path = Path(path)
        require(not path.is_absolute() and '..' not in path.parts, 'Unsafe relative path')
        target = self.root/version/path
        require(target.resolve(strict=True) == target and target.is_file(), str(target))
        if version not in self.inventory:
            lines = (self.root/version/'SHA256SUMS').read_text(encoding='utf-8').splitlines()
            self.inventory[version] = {name: sha for sha, name in (row.split('  ',1) for row in lines)}
        key = path.as_posix()
        declared = self.inventory[version].get(key)
        require(declared is not None and (expected is None or declared == expected), f'Seal mismatch: {version}/{key}')
        rel = f'{version}/{key}'
        if rel not in self.verified:
            require(digest(target) == declared, f'Archive bytes mismatch: {rel}')
            self.verified[rel] = declared
        return {'path':rel,'sha256':declared}

    def path(self, version, path, expected=None):
        return self.root/self.ref(version,path,expected)['path']

    def json(self, version, path, expected=None):
        return json_obj(self.path(version,path,expected))

    def jsonl(self, version, path, expected=None):
        return list(jsonl(self.path(version,path,expected)))


def keyed(rows, keys):
    result = {tuple(row[k] for k in keys):row for row in rows}
    require(len(result)==len(rows),f'Duplicate records at {keys}')
    return result


def make_frame(row, accepted, frame_uid, mask, methods, reader, prefix, version):
    if prefix is None:
        rgb = reader.ref(version,row['rgb'])
        depth = reader.ref(version,row['depth'])
        support = reader.ref(version,row['support_mask'])
    else:
        rgb = reader.ref(version,prefix/row['rgb_path'],row['rgb_sha256'])
        depth = reader.ref(version,prefix/row['depth_path'],row['depth_sha256'])
        support = reader.ref(version,prefix/row['support_path'],row['support_sha256'])
    require(row['source_step']<=row['delivery_step'] and row['source_time_s']<=row['delivery_time_s'],
            'Future observation receipt')
    return {**{k:row[k] for k in ('frame_id','source_step','source_time_s','delivery_step','delivery_time_s',
                         'camera_pose','camera_intrinsics')}, 'frame_uid':frame_uid,'rgb':rgb,'depth':depth,'support':support,
            'accepted_anchor':mask if accepted else None,'anchor_newly_delivered':bool(accepted),'methods':methods}


def gate_fields(row):
    return {key:row[key] for key in ('q0_state','q1_state','q_age_state','q1_reason','last_detector_anchor_age_s','evidence_kind','is_new_observation')}


def live_frames(reader, sequence, branch):
    is_contact = sequence=='CONTACT'
    version, prefix = (CONTACT,Path('raw/contact_attempt_001')) if is_contact else (TRAJ,Path(f'runs/{sequence}'))
    worker = reader.json(version,prefix/'observation_result.json')
    vision = prefix/'vision'
    base_rows = reader.jsonl(version,vision/'frames.jsonl')
    detections = keyed(reader.jsonl(version,vision/'detections.jsonl'),('frame_id',))
    if is_contact:
        archived = keyed(reader.jsonl(version,vision/'tracking_q1.jsonl'),('frame_id','method'))
        delivery_rows = None
        require(len(base_rows)==1013,'CONTACT roster differs')
    else:
        seal = reader.json(version,f'replays/{sequence}/prediction_seal.json')
        require(seal['status']=='PASS' and seal['native_exact_reconciliation'],'Missing previous replay proof')
        branch_refs = seal['branches'][branch]
        p,l = branch_refs['candidates'],branch_refs['deliveries']
        archived = keyed(reader.jsonl(version,p['path'],p['sha256']),('frame_id','method'))
        delivery_rows = keyed(reader.jsonl(version,l['path'],l['sha256']),('frame_id',))
        require(len(delivery_rows)==len(base_rows)==branch_refs['frame_count'],'Branch roster mismatch')
    require(len(archived)==len(base_rows)*len(METHODS) and len(detections)==len(base_rows),'Incomplete frame sources')
    metadata={key:worker.get(key) for key in IDENTITY}
    metadata.update(sequence=sequence, observation_branch=branch, terminal_time_s=worker['terminal_simulation_time_s'],
                    input_scope='sealed recorded delivery' if branch!='assumed_detector_delivery_gap' else
                        'sealed historical assumed delivery gap, not physical run', seen_data=True)
    metadata['rollout_id']=worker['run_id']
    frames=[]
    for raw in base_rows:
        fid = raw['frame_id']
        det = detections[fid,]
        require(raw['consumer_completed'] and raw['regular_sample'] and raw['frame_uid']==det['frame_uid'] and
                det['source_step']==raw['source_step'], 'Invalid sealed RGB-D roster')
        accepted = bool(det['accepted_detector_anchor'])
        if delivery_rows is not None:
            delivered = delivery_rows[fid,]
            require(delivered['source_step']==raw['source_step'] and delivered['frame_uid']==raw['frame_uid'],
                    'Branch delivery frame differs')
            accepted = bool(delivered['branch_anchor_accepted'])
            require(not accepted or delivered['native_detection_used_as_input'],'Suppressed source cannot seed')
        detector_mask = None
        if accepted:
            require(det['scheduled'] and det['accepted_detector_anchor'] and raw['accepted_detector_anchor'] and
                    det['status_available_ns']<=raw['published_ns']<=raw['received_ns']<=raw['used_ns'],
                    'Archived accepted detection not causally delivered')
            mask = det['mask']
            detector_mask=reader.ref(version,vision/mask['path'],mask['sha256'])
        methods={}
        for method in METHODS:
            row=archived[fid,method]
            require(row['frame_uid']==raw['frame_uid'] and row['delivery_step']==raw['delivery_step'] and
                    accepted==bool(row['detector_valid']), 'Candidate or anchor differs from branch')
            mask=row['mask'] if is_contact else row['candidate_mask']
            prefix_mask=vision/mask['path'] if mask and is_contact else mask['path'] if mask else None
            methods[method] = {**gate_fields(row),
                    'candidate_mask':reader.ref(version,prefix_mask,mask['sha256']) if mask else None}
        frames.append(make_frame(raw,accepted,raw['frame_uid'],detector_mask,methods,reader,vision,version))
    return metadata,frames


def legacy_frames(reader,sequence):
    protocol = reader.json(TRACK,'configs/tracking_experiments.json')
    definition, = [r for r in protocol['trials'] if r['trial']==sequence]
    prediction_seal = reader.json(TRACK,'audit/prediction_seal.json')
    decision_seal = reader.json(QUALITY,'audit/online_decision_seal.json')
    require(prediction_seal['pre_evaluation'] and decision_seal['pre_evaluation'] and
            decision_seal['all_writers_exited'],'Historical masks not independently sealed')
    gate_path = f'results/{sequence}.jsonl'
    gates = keyed(reader.jsonl(QUALITY,gate_path,decision_seal['files_sha256'][gate_path]),('frame_id','method'))
    approved = reader.jsonl(TRACK,f'datasets/derived/tracker_approved_index/{sequence}.jsonl')
    require(len(gates)==len(approved)*len(METHODS),'Historical mask roster mismatch')
    metadata=dict(rollout_id=definition['source_id'],physical_source_group_id=definition['source_group'],
                  trajectory_family_id=sequence, initialization_group_id=None,parent_snapshot_id=None,
                  object_instance_id=None, sequence=sequence, observation_branch='nominal_archive',
                  input_scope='original historical archived nominal delivery schedule', seen_data=True,
                  terminal_time_s=approved[-1]['delivery_time_s'])
    frames=[]
    for raw in approved:
        require(raw['ingest_allowed'] and raw['regular_sample'] and not raw['archive_event_only'] and raw['rgbd_available'],
                'Unapproved historical exposure')
        fid = raw['frame_id']
        uid = f'{definition["source_id"]}:regular:{fid}'
        accepted=raw['accepted_detector_anchor']
        require(not accepted or raw['prediction_valid'] and raw['detection_scheduled'] and raw['prediction_mask'],
                'Invalid historical detector anchor')
        mask=reader.ref(TRACK,raw['prediction_mask']) if accepted else None
        methods={}
        for method in METHODS:
            entry=gates[fid,method]
            require(entry['source_step']==raw['source_step'] and entry['source_group']==definition['source_group']
                    and entry['delivery_step']==raw['delivery_step'] and bool(entry['detector_valid'])==accepted,
                    'Historical candidate identity differs')
            cand = entry['prediction_mask']
            methods[method]={**gate_fields(entry), 'candidate_mask':
                reader.ref(TRACK,cand,prediction_seal['files_sha256'][cand]) if cand else None}
        frames.append(make_frame(raw,accepted,uid,mask,methods,reader,None,TRACK))
    return metadata,frames


def load_sequences(versions, only=None):
    """Produce current observation references and exact baseline states. This function reads no supervision."""
    reader=SealedParents(versions)
    for sequence,branch in SEQUENCES:
        if only and sequence not in only:
            continue
        metadata,frames = legacy_frames(reader,sequence) if sequence.startswith('view_') else live_frames(reader,sequence,branch)
        require(all(a['frame_id']<b['frame_id'] and a['delivery_step']<b['delivery_step']
                    for a,b in zip(frames,frames[1:])),'Noncausal exposure order')
        yield metadata,frames
