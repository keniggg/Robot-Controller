"""One bounded arm-axis observation at the active, pinned Gen36 pair."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import numpy as np

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--out',required=True,type=Path)
p.add_argument('--execute',action='store_true')
p.add_argument('--joint',type=int,choices=range(1,7),required=True)
p.add_argument('--words',type=int,choices=[-22,22],required=True)
p.add_argument('--previous',type=Path)
args=p.parse_args()
args.diagnostic_plane_clearance_m=.02
args.bootstrap_pending=False
args.bootstrap_sync_bound_deg=4.8
root=Path.cwd()
sys.path.insert(0,str(root/'.runtime'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
import bounded_board_centering as original
from joint_contract import SingleAxisContract
from diagnostic_failure_tail import record_failure_tail
from tf.transformations import quaternion_matrix
base=original.motor.load_module('bounded_j3_diagnostic',root/'.runtime/bounded_joint_response_diagnostic.py')
candidate_dir=Path(__file__).resolve().parent
for module_name in ('bounded_board_centering','bounded_wrist_response_diagnostic','bootstrap_mixed_geometry'):
    module=sys.modules.get(module_name)
    if module is None or Path(module.__file__).resolve().parent!=candidate_dir:
        raise RuntimeError('independent diagnostic module resolved outside the candidate: '+module_name)
board=original.make_diagnostic_class(base)
fragments=root/'.runtime/candidate_models/expanded_metric_20260929'
active_sha='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
eye_file=fragments/'d405_expanded_metric_candidate_eye_on_hand.yaml'
eye_sha='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c'

def sha_path(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

class Probe(board):
    def check_model_identity(self):
        xml=base.rospy.get_param('/robot_description')
        current=hashlib.sha256(xml.encode('utf8')).hexdigest()
        if not self.fk.model_sha256==self.archived_urdf_sha256==current==active_sha:
            raise RuntimeError('FK/archived/current model is not the verified Gen36 pair')
        eye=base.rospy.get_param('/handeye')
        if Path(eye['calibration_file']).resolve()!=eye_file or sha_path(eye_file)!=eye_sha:
            raise RuntimeError('active calibration file is not the verified Gen36 pair')
        return current

    def snapshot(self,label):
        geometry=super().snapshot(label)
        eye=base.rospy.get_param('/handeye')
        source=quaternion_matrix(eye['rotation_xyzw'])
        source[:3,3]=eye['translation_xyz']
        if not np.allclose(source,geometry['X'],atol=1e-10,rtol=0.):
            raise RuntimeError('active hand-eye parameters disagree with exact TF')
        return geometry

    def run(self):
        self.await_initial()
        if args.previous is None:
            from bounded_wrist_response_diagnostic import extended_hold_evidence
            extended_hold_evidence(self, base, 'new_batch_baseline', max(self.started_ns, self.frozen_epoch))
        else:
            self.stable_hold_recording(3.)
        geometry=self.snapshot('baseline')
        with self.lock:
            self.guard()
            measured=base.positions(self.accepted[-1])
            reference=base.positions(self.reference[-1])
            if max(abs(measured[:6]-geometry['q'][:6]))>math.radians(.15):
                raise RuntimeError('fresh board q differs from settled start')
            geometry['q']=measured.copy()
            if args.previous is not None:
                end=json.loads((args.previous/'terminal.json').read_text())
                if end['status']!='completed' or end['commands_published']!=1 or not end['archive_writer']['archive_complete']:
                    raise RuntimeError('previous bounded step lacks closed actual evidence')
                settled=next(row for row in (json.loads(line) for line in (args.previous/'events.jsonl').read_text().splitlines()) if row['event']=='settled')
                if settled['stationary']['epoch_ns']!=self.frozen_epoch:
                    raise RuntimeError('control epoch changed between steps')
                previous=json.loads(next(args.previous.glob('*_post_hold_geometry.json')).read_text())
                board_before=np.asarray(previous['T_base_board'])
                board_now=np.asarray(geometry['Y'])
                rotation=np.arccos(np.clip((np.trace(board_before[:3,:3].T@board_now[:3,:3])-1)/2,-1,1))
                if np.linalg.norm(board_before[:3,3]-board_now[:3,3])>.003 or rotation>math.radians(.5):
                    raise RuntimeError('stationary board changed between consecutive steps')
                if max(abs(measured[:6]-np.asarray(previous['accepted_positions_rad'])[:6]))>math.radians(.15):
                    raise RuntimeError('intervening movement since last station')
                before_info=json.loads((args.previous/'proposal.json').read_text())
                if original.words(reference)!=original.words(np.r_[np.deg2rad(before_info['target_deg']),reference[6]]):
                    raise RuntimeError('actual SDK reference changed between steps')
            increments=np.zeros(6,dtype=int)
            increments[args.joint-1]=args.words
            self.contract=SingleAxisContract(measured,reference,self.frozen_epoch,increments)
            target=self.contract.targets[0]
        base.write_json(self.out/'proposal.json',dict(arm='Gen36', command_count=1, joint=args.joint, increment_words=args.words,
                  measured_deg=np.rad2deg(measured[:6]).tolist(), target_deg=np.rad2deg(target[:6]).tolist(),
                  robot_description_sha256=active_sha, handeye_sha256=eye_sha, requested_execute=args.execute,
                  physical_clearance_requirement_m=args.diagnostic_plane_clearance_m))
        if not args.execute:
            info=self.path(measured,target,geometry,reference)
            base.write_json(self.out/'proof.json',info)
            return
        self.execute_step(self.contract.labels[0],target)

sid=args.out.resolve()
storage=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert sid==args.out and sid.parent==storage
assert subprocess.check_output(['findmnt','-n','-T',str(storage),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
assert sha_path(fragments/'alicia_expanded_metric_candidate.urdf')==active_sha and sha_path(eye_file)==eye_sha
sid.mkdir()
(sid/'ros').mkdir()
os.environ['ROS_LOG_DIR']=str(sid/'ros')
base.rospy.init_node('gen36_bounded_j3_board',anonymous=True,disable_signals=True)
assert base.rospy.get_param('/alicia_d_driver_node/software_temperature_monitoring_enabled') is False
assert base.rospy.get_param('/alicia_d_driver_node/temperature_poll_rate_hz')==0.0

terminal=dict(execute=args.execute,status='failed',commands_published=0,
              physical_clearance_requirement_m=args.diagnostic_plane_clearance_m)
experiment=None
def alarm(*_):
    raise RuntimeError('bounded observation probe exceeded wall clock budget')
signal.signal(signal.SIGALRM,alarm)
signal.setitimer(signal.ITIMER_REAL,90.)
try:
    experiment=Probe(args,sid)
    experiment.run()
    terminal['status']='completed' if args.execute else 'prepared_no_motion'
except BaseException as exc:
    terminal['reason']=str(exc)
    if experiment is not None:
        terminal['passive_failure_tail']=record_failure_tail(experiment,str(exc),is_shutdown=base.rospy.is_shutdown)
    raise
finally:
    signal.setitimer(signal.ITIMER_REAL,0)
    if experiment is not None:
        terminal['commands_published']=experiment.publish_count
        experiment.close()
        terminal['archive_writer']=experiment.writer_summary or experiment.archive_writer.summary()
        if not terminal['archive_writer']['archive_complete']:
            terminal['status']='failed'
    base.write_json(sid/'terminal.json',terminal)
    print(json.dumps(terminal),flush=True)
if terminal['status']=='failed':
    raise RuntimeError('bounded board archive incomplete')
