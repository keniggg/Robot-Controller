"""Virtual measured feedback bound to real mj_step and original pure guards.

sdk_measured is the existing production wire token, scoped to this isolated
virtual transport only. It never denotes a connection to physical hardware.
Commands, confirmations and accepted samples cannot be injected by this API.
"""
import ctypes
import json
from pathlib import Path
import subprocess
import threading

from .evidence import reference,write_new
from .isolation import WORKSPACE


class VirtualFeedback:
    def __init__(self,bus,parameters,output,run_id,model_sha256,*,measurement_model='continuous',actuation_response_candidate=False):
        if type(actuation_response_candidate) is not bool:
            raise ValueError('explicit boolean actuation response candidate required')
        if measurement_model not in ('continuous','sdk_encoder'):
            raise ValueError('unsupported virtual joint measurement model')
        self.bus=bus;self.output=Path(output);self.run_id=run_id
        self.model_sha256=model_sha256;self.previous=None;self.last_stamp=None
        self.measurement_model=measurement_model;self.physical_samples={};self.last_real_steps=0
        self.acquired=False;self.held=False;self.accepted=0;self.rejected=0
        self.last_command_step=0
        self.lock=threading.RLock();self.external_command_commit=False
        self.admitted_command=None;self.last_committed_stamp=None
        self.gripper_stroke_m=float(parameters.get('/alicia_d_driver_node/gripper_stroke_m',.05))
        if not 0.<self.gripper_stroke_m<=.05:raise ValueError('original virtual A gripper stroke unavailable')
        self.poll_hz=float(parameters['/alicia_d_driver_node/state_poll_rate_hz'])
        self.max_velocity=float(parameters['/alicia_d_driver_node/feedback_max_velocity_rad_s'])
        self.base_tolerance=float(parameters['/alicia_d_driver_node/feedback_jump_base_tolerance_rad'])
        self.minimum_count=max(3,int(parameters['/alicia_d_driver_node/feedback_jump_confirm_samples']))
        directory=WORKSPACE/'src/real-arm/alicia_d_driver/include/alicia_d_driver'
        source=Path(__file__).with_suffix('.cpp').with_name('virtual_feedback_contract.cpp')
        binary=self.output/'virtual_feedback_contract.so'
        candidate_include=[]
        if actuation_response_candidate:
            from .actuation_response_candidate import derive
            candidate=derive(directory/'actuation_confirmation.hpp',self.output/'actuation_response_candidate')
            candidate_include=['-I'+str(candidate.parent)]
        command=['/usr/bin/g++','-std=c++14','-O2','-shared','-fPIC',*candidate_include,'-I'+str(directory),str(source),'-o',str(binary)]
        compiled=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=20)
        (self.output/'virtual_feedback_build.log').write_text(compiled.stdout)
        if compiled.returncode:raise RuntimeError('virtual contract compilation failed: '+compiled.stdout)
        names=('reconnect_sync_tolerance_rad','actuation_command_probe_min_delta_rad',
               'actuation_measured_response_min_delta_rad','actuation_confirmation_timeout_sec',
               'actuation_confirmation_freshness_sec')
        values=[float(parameters['/alicia_d_driver_node/'+name]) for name in names]
        self.lib=ctypes.CDLL(str(binary));ptr=ctypes.c_void_p;dp=ctypes.POINTER(ctypes.c_double);d=ctypes.c_double
        self.lib.virtual_contract_new.argtypes=[dp,d,ctypes.c_int];self.lib.virtual_contract_new.restype=ptr
        for name,args,ret in (
            ('delete',[ptr],None),('enable',[ptr,d],None),('acquire',[ptr,dp,d],ctypes.c_int),
            ('feedback',[ptr,dp,d],None),('command',[ptr,dp,d,ctypes.c_int],ctypes.c_int),
            ('admit',[ptr,dp,d],ctypes.c_int),('commit',[ptr,dp,d,ctypes.c_int],None),
            ('status',[ptr,d],ctypes.c_char_p)):
            fn=getattr(self.lib,'virtual_contract_'+name);fn.argtypes=args;fn.restype=ret
        self.handle=self.lib.virtual_contract_new((d*5)(*values),1./self.poll_hz,self.minimum_count)
        self.lib.virtual_sdk_encode_decode.argtypes=[dp,d,dp,ctypes.POINTER(ctypes.c_uint16)]
        self.lib.virtual_sdk_encode_decode.restype=ctypes.c_int
        self.lib.virtual_sdk_observe_decode.argtypes=[dp,d,dp,ctypes.POINTER(ctypes.c_uint16),d,ctypes.c_int]
        self.lib.virtual_sdk_observe_decode.restype=ctypes.c_int
        self.epoch=bus.now_ns;self.lib.virtual_contract_enable(self.handle,self.epoch/1e9)
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Header,String
        with bus.node('/alicia_d_driver_node'):
            self.joint_pub=bus.publisher('/joint_states',JointState)
            self.accepted_pub=bus.publisher('/alicia_d/accepted_joint_states',JointState)
            self.epoch_pub=bus.publisher('/alicia_d/control_reference_epoch',Header,latch=True)
            self.status_pub=bus.publisher('/alicia_d/actuation_status',String,latch=True)
            self.command_pub=bus.publisher('/alicia_d/sdk_command',JointState)
            self.reference_pub=bus.publisher('/alicia_d/control_reference',JointState)
        header=Header();header.stamp=bus.rospy.Time(self.epoch//10**9,self.epoch%10**9)
        header.frame_id='sdk_reference_epoch';self.epoch_pub.publish(header)
        self.events=(self.output/'virtual_feedback.jsonl').open('x',buffering=1)
        write_new(self.output/'virtual_feedback_contract.json',dict(schema=1,run_id=run_id,
            physical_model_sha256=model_sha256,hardware_connected=False,
            wire_frame_id='sdk_measured',wire_token_scope='isolated protocol emulation over actual MuJoCo joint samples',
            measurement_model=self.measurement_model,
            actuation_response_candidate=bool(actuation_response_candidate),
            actuation_header_derivation=(reference(self.output/'actuation_response_candidate/derivation.json') if actuation_response_candidate else None),
            encoder_noise_or_quantization_simulated=self.measurement_model=='sdk_encoder',
            measurement_position_source='actual post-mj_step qpos only; never requested or held command',
            measurement_quantization_assumption=(
                'ideal nearest-count arm 4096 and gripper 1001-level encoder via original SDK codec; no calibrated sensor noise or firmware claim'
                if self.measurement_model=='sdk_encoder' else 'continuous physical positions; no encoder quantization'),
            measurement_velocity_wire=(
                'empty, as original SDK parser/publisher; real sampled qvel is a separately bound local controller observation'
                if self.measurement_model=='sdk_encoder' else 'continuous physical qvel; ideal simulation observation'),
            finger_measurement_mapping='public right_finger is actual physical right-minus-left full opening, not one-finger displacement',
            encoder_endpoint_cell='strictly less than half original stroke/1000 count; only with same-step CAD aperture in [0, stroke]; no relaxation of physical or command checks',
            camera_tf_scope='TF not published by this feedback adapter; graph transport owns its measured FK source and qualification',
            automatic_discontinuity_recovery=False,
            actuation_configuration=dict(zip(names,values)),poll_hz=self.poll_hz,
            initial_acquisition_source=reference(directory/'joint_feedback_recovery.hpp'),
            actuation_source=reference(directory/'actuation_confirmation.hpp'),
            command_codec_source=reference(directory/'sdk_position_codec.hpp'),
            measurement_parser_source=reference(directory.parent.parent/'src/alicia_d_driver_node.cpp'),
            command_codec_scope='explicit execution uses original encode/decode before actual ctrl write; passive held-reference observations do not claim this transport',
            gripper_stroke_m=self.gripper_stroke_m,
            shim=reference(source),binary=reference(binary),compile_command=command,
            confirmation_requires_original_directional_response=True))

    def quantize_command(self,targets):
        """Original SDK words and their decoded actuator values; no admission."""
        import numpy as np
        q=np.asarray(targets,dtype=np.float64)
        if q.shape!=(8,) or not np.isfinite(q).all():raise ValueError('invalid original SDK command input')
        written=np.empty(8,dtype=np.float64);words=np.empty(7,dtype=np.uint16)
        ok=self.lib.virtual_sdk_encode_decode(q.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            self.gripper_stroke_m,written.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            words.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)))
        if not ok:raise ValueError('original SDK codec input outside physical command domain')
        return written,words

    def quantize_measurement(self,positions,*,physical_aperture_m=None):
        """Ideal SDK encoder position words from actual physical q; no writes."""
        import numpy as np
        q=np.ascontiguousarray(positions,dtype=np.float64)
        if q.shape!=(8,) or not np.isfinite(q).all():raise ValueError('invalid actual encoder input')
        if physical_aperture_m is not None and (
                isinstance(physical_aperture_m,(bool,np.bool_))
                or not isinstance(physical_aperture_m,(int,float,np.integer,np.floating))):
            raise ValueError('invalid physical aperture measurement')
        measured=np.empty(7,dtype=np.float64);words=np.empty(7,dtype=np.uint16)
        ok=self.lib.virtual_sdk_observe_decode(q.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            self.gripper_stroke_m,measured.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            words.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)),
            float(physical_aperture_m) if physical_aperture_m is not None else 0.,
            int(physical_aperture_m is not None))
        if not ok:raise ValueError('actual encoder input outside physical measurement domain')
        return measured,words

    def physical_velocity_sample(self,stamp_ns,sdk_positions):
        """Separate true-physics speed observation, never an SDK velocity."""
        import numpy as np
        with self.lock:
            sample=self.physical_samples.get(int(stamp_ns))
            if (self.measurement_model!='sdk_encoder' or sample is None
                    or not np.array_equal(np.asarray(sdk_positions,float),sample['sdk_positions'])):
                raise ValueError('physical velocity lacks exact accepted encoder sample binding')
            return sample['velocities'].copy(),sample['real_steps']

    def admit_command(self,targets,stamp_ns):
        """Original admission before an actuator write; this is not an ACK."""
        import numpy as np
        q=np.asarray(targets,float)
        if q.shape!=(8,) or not np.isfinite(q).all():raise ValueError('invalid proposed virtual command')
        with self.lock:
            if not self.external_command_commit or not self.acquired:return False
            if self.last_stamp is None or stamp_ns<self.last_stamp:raise ValueError('command predates accepted measurement')
            values=(ctypes.c_double*6)(*q[:6])
            admitted=bool(self.lib.virtual_contract_admit(self.handle,values,stamp_ns/1e9))
            self.admitted_command=(q.copy(),int(stamp_ns)) if admitted else None
            return admitted

    def commit_command(self,targets,stamp_ns,next_real_step,*,motion):
        """Commit an actually written reference before its later mj_step feedback."""
        import numpy as np
        from sensor_msgs.msg import JointState
        q=np.asarray(targets,float)
        with self.lock:
            admitted=self.admitted_command
            expected,words=self.quantize_command(admitted[0]) if admitted is not None else (None,None)
            if (not self.external_command_commit or admitted is None or admitted[1]!=stamp_ns
                    or not np.array_equal(q,expected) or next_real_step<=self.last_command_step
                    or (self.last_committed_stamp is not None and stamp_ns<=self.last_committed_stamp)):
                raise ValueError('actuator commit lacks exact fresh original admission')
            self.lib.virtual_contract_commit(self.handle,(ctypes.c_double*6)(*q[:6]),stamp_ns/1e9,int(bool(motion)))
            command=JointState();command.header.stamp=self.bus.rospy.Time(stamp_ns//10**9,stamp_ns%10**9)
            command.header.frame_id='sdk_transmitted';command.name=['Joint%d'%i for i in range(1,7)]
            command.position=q[:6].tolist();self.command_pub.publish(command)
            command.header.frame_id='sdk_tracking';command.name+=['right_finger'];command.position+=[float(q[7]-q[6])]
            self.reference_pub.publish(command)
            self.last_command_step=int(next_real_step);self.last_committed_stamp=int(stamp_ns)
            self.admitted_command=None;self.held=True
            self.events.write(json.dumps(dict(event='actual_actuator_write_committed',stamp_ns=stamp_ns,
                next_real_step=next_real_step,positions=q.tolist(),motion_intent=bool(motion),
                requested_positions=admitted[0].tolist(),sdk_position_words=words.tolist(),
                quantization_applied_before_actual_actuator_write=True,
                acknowledged_scope='local bounded ctrl write; later physical motion requires measured response',
                hardware_connected=False))+'\n')

    def observe(self,positions,velocities,stamp_ns,real_steps,held_command,command_stamp_ns=None,
                *,physical_aperture_m=None):
        import numpy as np
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        q=np.asarray(positions,float);v=np.asarray(velocities,float)
        if q.shape!=(8,) or v.shape!=(8,) or not np.isfinite(q).all() or not np.isfinite(v).all():
            raise ValueError('invalid virtual joint measurement')
        if real_steps<=0 or stamp_ns<=self.epoch:raise ValueError('feedback must follow actual physics progression')
        if self.last_stamp is not None and stamp_ns<=self.last_stamp:raise ValueError('virtual feedback source clock reversal')
        gap=float(q[7]-q[6]);gap_velocity=float(v[7]-v[6])
        if not 0<=gap<=.05 and (self.measurement_model!='sdk_encoder' or physical_aperture_m is None):
            raise ValueError('measured A aperture outside 50mm')
        public=np.r_[q[:6],gap];words=None
        if self.measurement_model=='sdk_encoder':
            if (isinstance(real_steps,bool) or not isinstance(real_steps,(int,np.integer))
                    or real_steps<=self.last_real_steps):
                raise ValueError('encoder sample requires a new actual physics step')
            public,words=self.quantize_measurement(q,physical_aperture_m=physical_aperture_m)
            if np.all(words[:6]==0) or np.all(words[:6]==4095):
                raise ValueError('original SDK encoder-not-ready sentinel; recovery unsupported')
        values=(ctypes.c_double*6)(*public[:6]);stamp=stamp_ns/1e9
        accepted=True;reason='measured_continuous'
        if self.measurement_model=='sdk_encoder':reason='measured_sdk_encoder'
        if not self.acquired:
            accepted=bool(self.lib.virtual_contract_acquire(self.handle,values,stamp))
            reason='initial_acquisition_ready' if accepted else 'initial_acquisition_pending'
        elif max(abs(public[:6]-self.previous))>self.base_tolerance+self.max_velocity*min((stamp_ns-self.last_stamp)/1e9,2./self.poll_hz):
            accepted=False;reason='measured_jump_rejected'
        self.last_stamp=stamp_ns;self.last_real_steps=int(real_steps)
        if accepted:
            self.acquired=True;self.previous=public[:6].copy();self.accepted+=1
            self.lib.virtual_contract_feedback(self.handle,values,stamp)
            # This is the target already held by the simulated actuators. The
            # original pure contract accepts/rejects it, and a constant hold
            # cannot count as evidence of a directional actuation response.
            if not self.held and not self.external_command_commit:
                target=(ctypes.c_double*6)(*held_command[:6])
                committed=command_stamp_ns/1e9 if command_stamp_ns is not None else stamp
                self.held=bool(self.lib.virtual_contract_command(self.handle,target,committed,0))
        else:self.rejected+=1
        state=JointState();state.header.stamp=self.bus.rospy.Time(stamp_ns//10**9,stamp_ns%10**9)
        state.header.frame_id='sdk_measured'
        state.name=['Joint%d'%i for i in range(1,7)]+['right_finger']
        state.position=public.tolist()
        if self.measurement_model=='continuous':state.velocity=v[:6].tolist()+[gap_velocity]
        if accepted:
            if self.measurement_model=='sdk_encoder':
                with self.lock:
                    self.physical_samples[int(stamp_ns)]=dict(sdk_positions=public.copy(),
                        velocities=np.r_[v[:6],gap_velocity],real_steps=int(real_steps))
                    while len(self.physical_samples)>128:self.physical_samples.pop(next(iter(self.physical_samples)))
            self.joint_pub.publish(state)
            self.accepted_pub.publish(state)
            if command_stamp_ns is not None and not self.external_command_commit:
                if not self.epoch<=command_stamp_ns<stamp_ns or real_steps<=self.last_command_step:
                    raise ValueError('control reference must bind a new actual pre-step actuator write')
                target=(ctypes.c_double*6)(*held_command[:6])
                if not self.lib.virtual_contract_command(self.handle,target,command_stamp_ns/1e9,0):
                    raise ValueError('original virtual actuation contract rejected actual target')
                command=JointState();command.header.stamp=self.bus.rospy.Time(command_stamp_ns//10**9,command_stamp_ns%10**9)
                command.header.frame_id='sdk_transmitted';command.name=state.name[:6];command.position=list(held_command[:6])
                self.command_pub.publish(command)
                command.header.frame_id='sdk_tracking';command.name=state.name
                command.position=list(held_command[:6])+[float(held_command[7]-held_command[6])]
                self.reference_pub.publish(command);self.last_command_step=real_steps
        status=self.lib.virtual_contract_status(self.handle,stamp).decode();self.status_pub.publish(String(status))
        self.events.write(json.dumps(dict(stamp_ns=stamp_ns,real_mj_step_calls=real_steps,
            positions=q.tolist(),velocities=v.tolist(),accepted=accepted,reason=reason,
            measurement_model=self.measurement_model,raw_aperture_m=gap,
            physical_cad_aperture_m=physical_aperture_m,
            encoder_endpoint_cell_used=bool(gap<0. or gap>self.gripper_stroke_m),
            public_positions=public.tolist(),public_velocities=list(state.velocity),
            sdk_encoder_position_words=words.tolist() if words is not None else None,
            raw_positions_and_velocities_source='unchanged actual post-mj_step state',
            controller_velocity_observation='independent actual qvel; not SDK velocity',
            public_aperture_m=float(public[-1]),command_stamp_ns=command_stamp_ns,
            command_write_real_step=real_steps if command_stamp_ns is not None else None,
            actuation_status=status,hardware_connected=False))+'\n')
        return status

    def close(self):
        self.events.close();self.lib.virtual_contract_delete(self.handle)
