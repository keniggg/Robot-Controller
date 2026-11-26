"""Explicit one-shot calibration bootstrap with isolated signed CAD enclosure.

Original diagnostic owns every command, feedback condition and stop-on-error
path. Only its continuous plane-clearance arithmetic dependency is replaced;
original supported 2 degree L1 domain, 40 mm plane, 20 px board, limits and MoveIt checks.
No enable or disable publisher; no retries. Live model bindings are mandatory.
"""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
ROOT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
RUNTIME=ROOT/'.runtime'
SSD=Path('/home/zhuyupei/ssd_data')
EVIDENCE=SSD/'实验记录/Robot-Controller/maintenance/gen36_visual_relative_pose_20261121_a01'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
bind=json.loads((HERE/'bootstrap_binding.json').read_bytes())
assert sha(Path(bind['original']))==bind['original_sha256']
assert sha(HERE/'bootstrap_signed_candidate.py')==bind['candidate_sha256']
assert sha(HERE/'signed_plane_enclosure.py')==bind['helper_sha256']
assert (EVIDENCE/'geometry_tests_v2_exit_code.txt').read_text().strip()=='0'
assert subprocess.check_output(['findmnt','-n','-T',str(SSD),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
assert sys.argv[1:]==['--execute','--bootstrap-pending','--bootstrap-sync-bound-deg','2','--joint','5','--step-deg','2']
sys.path.insert(0,str(RUNTIME));sys.path.insert(0,str(HERE))
spec=importlib.util.spec_from_file_location('bootstrap_signed_candidate',HERE/'bootstrap_signed_candidate.py')
candidate=importlib.util.module_from_spec(spec);spec.loader.exec_module(candidate)
import bounded_joint_response_diagnostic as original
assert sha(HERE/'directed_frustum.py')=='9f78127602a8a89c420dd91966b97632b8fe627adf7f1964f83c52fc74b59913'
assert sha(HERE/'_candidate_geometry.py')=='cacf7f5ec11875e4917591ae1ab4220be3158fc709e7ab5da0ee6debaf24c2bd'
import _candidate_geometry as reviewed
assert Path(reviewed.__file__).resolve()==HERE/'_candidate_geometry.py'
original.mixed_sync_geometry=reviewed.mixed_sync_geometry
original.MOUNT=SSD;original.ARCHIVE=SSD/'实验记录/Robot-Controller/maintenance'
parent=original.Diagnostic
URDF='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
EYE=RUNTIME/'candidate_models/expanded_metric_20260929/d405_expanded_metric_candidate_eye_on_hand.yaml'
EYE_HASH='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c'

class BoundDiagnostic(parent):
    def __init__(self,args,directory):
        assert args.bootstrap_sync_bound_deg==2.
        assert original.rospy.get_param('/alicia_d_driver_node/software_temperature_monitoring_enabled') is False
        assert original.rospy.get_param('/alicia_d_driver_node/temperature_poll_rate_hz')==0.0
        for name in ('bootstrap_current.py','bootstrap_binding.json','bootstrap_signed.patch',
                     'bootstrap_signed_candidate.py','signed_plane_enclosure.py','test_signed_plane.py','run_offline_checks.py','directed_frustum.py','_candidate_geometry.py'):
            (directory/name).write_bytes((HERE/name).read_bytes())
        super().__init__(args,directory)
        self.bind_model()
    def bind_model(self):
        assert hashlib.sha256(original.rospy.get_param('/robot_description').encode()).hexdigest()==self.fk.model_sha256==URDF
        hand=original.rospy.get_param('/handeye')
        assert Path(hand['calibration_file']).resolve()==EYE and sha(EYE)==EYE_HASH
        return hand
    def snapshot(self,label):
        hand=self.bind_model()
        geometry=super().snapshot(label)
        import numpy as np
        X=original.quaternion_matrix(hand['rotation_xyzw']);X[:3,3]=hand['translation_xyz']
        if not np.allclose(X,geometry['X'],rtol=0,atol=1e-10):
            raise RuntimeError('live handeye and fresh TF mismatch')
        return geometry

original.Diagnostic=BoundDiagnostic
original.main()
