"""Archive this offline review only; exclusive new files, no source deletion."""
import datetime
import hashlib
import json
import shutil
import subprocess
from pathlib import Path
import numpy as np

ROOT = Path('/home/zhuyupei/alicia_wa_full')
DEST = Path('/tmp/handeye_current_mount_recheck_path').read_text().strip()
DEST = Path(DEST)
assert DEST.name == 'handeye_current_mount_recheck_20261124T014955952135Z'
assert DEST.parent == Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert DEST.resolve() == DEST
mount = subprocess.check_output(['findmnt','-T',str(DEST),'-n','-o','UUID,FSTYPE,TARGET'],text=True).split()
assert mount == ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4','/home/zhuyupei/ssd_data'],mount
assert set(p.name for p in DEST.iterdir()) == {'scope_and_source.json','formal_worktree_before.txt'}
FIT = ROOT / '.runtime/handeye_refit_resume_20261124_a01'
REPLAY = ROOT / '.runtime/handeye_grasp_replay_20261124T014704172655Z'
REVIEW = ROOT / '.runtime/handeye_independent_review_20261124'
SRC = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''): h.update(b)
    return h.hexdigest()

def store_new(p,obj):
    with p.open('x') as f:json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False)

provenance=json.loads((SRC/'tracker_dispatch.json').read_text())
tracker=ROOT/'.runtime/gen36_visual_pose_audit_20261121/charuco_tracker_pixel_center_candidate.py'
assert sha(tracker)==provenance['files_sha256'][str(tracker)]
obs=json.loads((FIT/'canonical_observations.json').read_text())
diff=[]
for o in obs:
    a,b=np.array(o['T_camera_board']),np.array(o['online_T_camera_board'])
    diff.append(dict(station=o['station'],stamp_ns=o['stamp_ns'],translation_difference_mm=float(np.linalg.norm((a-b)[:3,3])*1000),matrix_max_abs=float(np.max(abs(a-b)))))
store_new(REVIEW/'camera_provenance.json',dict(dispatch_path=str(SRC/'tracker_dispatch.json'),dispatch_sha256=sha(SRC/'tracker_dispatch.json'),actual_archived_tracker=str(tracker),actual_tracker_sha256=sha(tracker),same_pixel_center_policy=True,comparison=diff,interpretation='These archived online observations already used the pixel-center candidate. Formal source simple division is not evidence that this capture used that code. Current live ROS instance not queried.'))
store_new(REVIEW/'execution_receipt.json',dict(command='OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B .runtime/handeye_refit_independent_review_20261124.py',cwd=str(ROOT),tool_exit_code=0,evidence='Execution tool returned exit 0; review JSON generated and independently read.',result_sha256=sha(REVIEW/'independent_review.json'),source_sha256=sha(ROOT/'.runtime/handeye_refit_independent_review_20261124.py')))

copied=[]
def copy_one(src,dst):
    assert src.is_file() and not src.is_symlink()
    before=sha(src)
    with src.open('rb') as f,dst.open('xb') as out:shutil.copyfileobj(f,out)
    assert sha(src)==before==sha(dst)
    copied.append(dict(source=str(src),destination=str(dst),sha256=before))

for src,sub in ((FIT,'refit'),(REPLAY,'external_replay'),(REVIEW,'independent_review')):
    target=DEST/sub;target.mkdir(exist_ok=False)
    for p in sorted(src.iterdir()):
        if p.is_dir():
            assert p.name=='__pycache__',str(p)
            continue
        copy_one(p,target/p.name)
copy_one(REVIEW/'REPORT.md',DEST/'REPORT.md')
copy_one(ROOT/'.runtime/handeye_resume_input_audit_20261124.json',DEST/'input_audit.json')
copy_one(ROOT/'.runtime/handeye_refit_independent_review_20261124.py',DEST/'independent_review/review.py')
copy_one(SRC/'tracker_dispatch.json',DEST/'independent_review/tracker_dispatch_original.json')
source_dir=DEST/'reproduction_sources';source_dir.mkdir(exist_ok=False)
copy_one(tracker,source_dir/tracker.name)
copy_one(ROOT/'.worktrees/protocol-v3-upgrade/.runtime/audit_joint_metric_identifiability.py',source_dir/'audit_joint_metric_identifiability.py')
copy_one(Path(__file__),DEST/'archive_review.py')
store_new(DEST/'archive_copy_receipt.json',dict(created_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),mount=mount,files=copied,all_copies_readback_sha256_match=True,physical_commands=0,source_files_removed=0,formal_files_modified=0))
manifest={str(p.relative_to(DEST)):sha(p) for p in sorted(DEST.rglob('*')) if p.is_file()}
store_new(DEST/'SHA256SUMS.json',manifest)
for rel,digest in manifest.items():assert sha(DEST/rel)==digest,rel
print(json.dumps(dict(archive=str(DEST),verified_files=len(manifest),manifest_sha256=sha(DEST/'SHA256SUMS.json'),total_bytes=sum(p.stat().st_size for p in DEST.rglob('*') if p.is_file()),all_readback_match=True),ensure_ascii=False))
