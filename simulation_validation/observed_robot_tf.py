"""Process-local robot TF from accepted joint messages, never world truth.

The production SerialUrdfFk evaluates the unchanged paired robot description.
Normal tf2 interpolation remains responsible for image-time transforms; its
agreement with source joint interpolation is checked by the original gate.
"""
import hashlib
import json
import math
from pathlib import Path

from .evidence import reference, write_new

ARM = tuple('Joint%d' % i for i in range(1, 7))


def accepted_arm_sample(message, last_stamp_ns, now_ns):
    stamp=message.header.stamp.to_nsec()
    names=list(message.name); values=list(message.position)
    if (message.header.frame_id!='sdk_measured' or len(names)!=len(values)
            or len(names)!=len(set(names)) or any(n not in names for n in ARM)):
        raise ValueError('TF requires an accepted named SDK joint observation')
    if stamp<=last_stamp_ns or stamp>now_ns:
        raise ValueError('TF observation time must advance without future dating')
    positions=dict(zip(names,values)); q=[positions[n] for n in ARM]
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in q):
        raise ValueError('TF requires finite measured arm positions')
    return stamp,q


class ObservedRobotTf:
    def __init__(self,bus,description,output):
        from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
        from tf.transformations import quaternion_from_matrix
        from tf2_msgs.msg import TFMessage
        from sensor_msgs.msg import JointState
        self.bus=bus;self.output=Path(output);self.fk=SerialUrdfFk(description,ARM)
        self.quaternion=quaternion_from_matrix;self.last_stamp_ns=0;self.count=0
        self.output.mkdir();self.trace=self.output/'accepted_tf.jsonl';self.trace.touch(exist_ok=False)
        with bus.node('/isolated_observed_robot_tf'):
            self.publisher=bus.publisher('/tf',TFMessage)
            self.subscription=bus.subscriber('/joint_states',JointState,self.observe)
        write_new(self.output/'contract.json',dict(schema=1,
            robot_description_sha256=hashlib.sha256(description.encode()).hexdigest(),
            source_fk=reference(Path(__file__).resolve().parents[1]/
                'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py'),
            parent='base_link',child='tool0',input='/joint_states',
            position_source='accepted measured positions after original SDK quantization',
            source_timestamps_preserved=True,ground_truth_transform_input=False,
            interpolation='original tf2; original SOURCE_FK_TF_MISMATCH still enforced',
            hardware_connected=False,full_task_qualified=False))

    def observe(self,message):
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        stamp,q=accepted_arm_sample(message,self.last_stamp_ns,self.bus.now_ns)
        matrix=self.fk(q);quaternion=self.quaternion(matrix)
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id='tool0'
        t.header.stamp=message.header.stamp
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,matrix[:3,3])
        t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,quaternion)
        self.publisher.publish(TFMessage([t]))
        with self.trace.open('a') as stream:
            stream.write(json.dumps(dict(source_stamp_ns=stamp,received_source_ns=self.bus.now_ns,
                positions=q,transform=matrix.tolist(),ground_truth_used=False),allow_nan=False)+'\n')
        self.last_stamp_ns=stamp;self.count+=1
