"""The original two production reference endpoints on local wire transport.

Both physical_reference_ros.hpp and its transaction kernel are compiled without
editing their bytes. Only NodeHandle/pub/sub/service/timer transport is replaced;
no roscpp, master, device, predictive service or world object is available here.
"""
import ctypes
import io
import json
from pathlib import Path
import subprocess
import threading
from copy import deepcopy

import numpy as np

from .evidence import reference, write_new
from .isolation import WORKSPACE


def serialized(message):
    stream=io.BytesIO();message.serialize(stream);return stream.getvalue()


class PhysicalReferenceEndpoints:
    def __init__(self,bus,parameters,output):
        from alicia_d_driver.msg import PhysicalReferenceState
        from alicia_d_driver.srv import SetPhysicalReference
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Header,String,Bool
        from control_msgs.msg import (JointTrajectoryControllerState,
            FollowJointTrajectoryActionGoal,FollowJointTrajectoryActionResult)
        from actionlib_msgs.msg import GoalStatusArray
        self.bus=bus;self.output=Path(output);self.output.mkdir()
        self.lock=threading.RLock();self.closed=False;self.last_hold_requests=0;self.states={}
        self.events=(self.output/'events.jsonl').open('x',buffering=1)
        source=Path(__file__).with_suffix('.cpp');binary=self.output/'reference_endpoints.so'
        directory=WORKSPACE/'src/real-arm/alicia_d_driver/include'
        clock_binding=getattr(bus,'task_clock_binding',None);clock_include=[]
        if clock_binding is not None:
            from .task_clock import cpp_reference_clock_header
            include=cpp_reference_clock_header(directory/'alicia_d_driver/physical_reference_ros.hpp',self.output)
            clock_include=['-I'+str(include)]
        command=['/usr/bin/g++','-std=c++14','-O2','-shared','-fPIC',
            *clock_include,
            '-I'+str(directory),'-I'+str(WORKSPACE/'devel/include'),'-I/opt/ros/noetic/include',str(source),
            '-L/opt/ros/noetic/lib','-Wl,-rpath,/opt/ros/noetic/lib','-Wl,-z,defs','-Wl,-Bsymbolic',
            '-lroscpp_serialization','-lrostime','-lcpp_common','-lcrypto','-o',str(binary)]
        compiled=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=60)
        (self.output/'build.log').write_text(compiled.stdout)
        if compiled.returncode:raise RuntimeError('local reference build failed: '+compiled.stdout)
        audit=subprocess.run(['/usr/bin/readelf','-d',str(binary)],stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,text=True,timeout=10)
        (self.output/'dynamic_link_audit.txt').write_text(audit.stdout)
        import re
        needed=re.findall(r'\(NEEDED\).*\[(.*?)\]',audit.stdout)
        if audit.returncode or any(name.startswith(('libroscpp.so','librosconsole','libxmlrpcpp','libros_transport')) for name in needed):
            raise RuntimeError('local reference shim linked an unauthorized ROS transport library')
        self.lib=ctypes.CDLL(str(binary));ptr=ctypes.c_void_p;u=ctypes.c_uint64
        bp=ctypes.POINTER(ctypes.c_uint8);dp=ctypes.POINTER(ctypes.c_double);size=ctypes.c_size_t
        signatures={
            'new':([u,ctypes.c_double,ctypes.c_double,u,u],ptr),'delete':([ptr],None),'error':([ptr],ctypes.c_char_p),
            'clock':([ptr,u,dp],ctypes.c_int),
            'inject':([ptr,ctypes.c_char_p,ctypes.c_char_p,bp,size,u],ctypes.c_int),
            'call':([ptr,ctypes.c_char_p,ctypes.c_char_p,bp,size,u],ctypes.c_int),
            'response':([ptr],bp),'response_size':([ptr],size),'tick':([ptr,u],ctypes.c_int),
            'environment':([ptr,ctypes.c_int,u,dp,dp,dp],ctypes.c_int),
            'map':([ptr,dp,dp,u],ctypes.c_int),'legacy':([ptr],ctypes.c_int),
            'hold_requests':([ptr],u),'has_publication':([ptr],ctypes.c_int),
            'publication_topic':([ptr],ctypes.c_char_p),'publication_caller':([ptr],ctypes.c_char_p),
            'publication_data':([ptr],bp),'publication_size':([ptr],size),'pop_publication':([ptr],None)}
        for name,(args,result) in signatures.items():
            fn=getattr(self.lib,'virtual_reference_'+name);fn.argtypes=args;fn.restype=result
        stroke=float(parameters.get('/alicia_d_driver_node/gripper_stroke_m',.05))
        self.handle=self.lib.virtual_reference_new(bus.now_ns,float(parameters['/alicia_controller/stop_trajectory_duration']),stroke,
            clock_binding['source_epoch_ns'] if clock_binding else 0,
            clock_binding['monotonic_origin_ns'] if clock_binding else 0)
        if not self.handle:raise RuntimeError('original reference endpoint construction failed')
        self.publishers={};self.registrations=[]
        for name,owner in (('/alicia_d/physical_reference','/alicia_d_driver_node'),
                           ('/bessica_d_hw_interface/physical_reference','/bessica_d_hw_interface')):
            with bus.node(owner):
                self.publishers[name+'_state']=bus.publisher(name+'_state',PhysicalReferenceState)
                self.registrations.append(bus.rospy.Service(name,SetPhysicalReference,
                    lambda request,name=name:self.call(name,request,SetPhysicalReference._response_class)))
        topics=[('/alicia_d/sdk_command',JointState),('/alicia_d/accepted_joint_states',JointState),
            ('/alicia_d/control_reference',JointState),('/alicia_d/control_reference_epoch',Header),
            ('/alicia_d/actuation_status',String),('/gui/joint_direct_mode',Bool),
            ('/alicia_controller/state',JointTrajectoryControllerState),
            ('/alicia_controller/follow_joint_trajectory/goal',FollowJointTrajectoryActionGoal),
            ('/alicia_controller/follow_joint_trajectory/result',FollowJointTrajectoryActionResult),
            ('/alicia_controller/follow_joint_trajectory/status',GoalStatusArray)]
        with bus.node('/isolated_reference_transport'):
            for topic,kind in topics:
                self.registrations.append(bus.subscriber(topic,kind,lambda message,topic=topic:self.inject(topic,message)))
        write_new(self.output/'configuration.json',dict(schema=1,hardware_connected=False,ros_master_connected=False,
            transport='socket-free local facade; original message bytes and caller identities',
            actual_device_protocol_emulated=False,
            task_clock_binding=clock_binding,
            source_clock=('actual physics ROS time and shared physical task monotonic' if clock_binding
                else 'actual physics ROS time; real C++ steady_clock deadlines'),
            gripper_stroke_m=stroke,gripper_pending_comparison='original SDK angle codec after meter-to-100deg mapping',
            source=[reference(directory/'alicia_d_driver'/name) for name in
                ('physical_reference_ros.hpp','physical_reference_contract.hpp','physical_reference_transport.hpp','sdk_position_codec.hpp')],
            adapter=[reference(source),reference(source.with_name('virtual_execution_ros_local.hpp')),reference(Path(__file__))],
            compile_command=command,binary=reference(binary),compiled_roscpp=False,
            dynamic_link_audit=reference(self.output/'dynamic_link_audit.txt'),needed_libraries=needed,
            environment='actual committed bounded actuator reference, its pending target/derivative and original actuation confirmation'))

    def _check(self,ok):
        if not ok:raise RuntimeError(self.lib.virtual_reference_error(self.handle).decode())

    def clock_sample(self):
        with self.lock:
            value=ctypes.c_double()
            self._check(self.lib.virtual_reference_clock(self.handle,self.bus.now_ns,ctypes.byref(value)))
            return value.value

    def _wire(self,message):
        raw=serialized(message);return raw,(ctypes.c_uint8*len(raw)).from_buffer_copy(raw)

    def _publications(self):
        from alicia_d_driver.msg import PhysicalReferenceState
        while self.lib.virtual_reference_has_publication(self.handle):
            topic=self.lib.virtual_reference_publication_topic(self.handle).decode()
            size=self.lib.virtual_reference_publication_size(self.handle)
            raw=ctypes.string_at(self.lib.virtual_reference_publication_data(self.handle),size)
            owner=self.lib.virtual_reference_publication_caller(self.handle).decode()
            self.lib.virtual_reference_pop_publication(self.handle)
            if topic not in self.publishers:raise RuntimeError('unexpected original reference publication: '+topic)
            state=PhysicalReferenceState().deserialize(raw);self.states[topic]=deepcopy(state)
            self.publishers[topic].publish(state)
            self.events.write(json.dumps(dict(event='original_reference_state',source_ns=self.bus.now_ns,
                topic=topic,owner=owner,phase=state.phase,code=state.code,binding_id=state.binding_id,
                goal_id=state.action_goal_id,goal_status=state.goal_status,goal_error=state.goal_error_code,
                gated=state.output_gated,evidence_valid=state.evidence_valid,stationary=state.stationary,
                pending_complete=state.pending_complete,sdk_stamp_ns=state.sdk_stamp_ns,
                encoder_stamp_ns=state.encoder_stamp_ns,controller_stamp_ns=state.controller_stamp_ns))+'\n')

    def inject(self,topic,message):
        with self.lock:
            raw,buf=self._wire(message)
            caller=getattr(message,'_connection_header',{}).get('callerid','')
            self._check(self.lib.virtual_reference_inject(self.handle,topic.encode(),caller.encode(),buf,len(raw),self.bus.now_ns))
            self._publications()

    def call(self,name,request,response_class):
        with self.lock:
            raw,buf=self._wire(request)
            # The bus sets this from the actual calling node after serialization.
            # A missing identity must reach the original caller rejection gate.
            caller=getattr(request,'_connection_header',{}).get('callerid','')
            self._check(self.lib.virtual_reference_call(self.handle,name.encode(),caller.encode(),buf,len(raw),self.bus.now_ns))
            reply=ctypes.string_at(self.lib.virtual_reference_response(self.handle),self.lib.virtual_reference_response_size(self.handle))
            response=response_class().deserialize(reply)
            self.events.write(json.dumps(dict(event='original_reference_service',source_ns=self.bus.now_ns,
                service=name,caller=caller,operation=request.operation,success=response.success,code=response.code))+'\n')
            self._publications();return response

    def environment(self,connected,stamp_ns,written,target,velocity):
        values=[np.asarray(v,dtype=np.float64) for v in (written,target,velocity)]
        if any(v.shape!=(8,) or not np.isfinite(v).all() for v in values):raise ValueError('invalid actual write evidence')
        with self.lock:
            self._check(self.lib.virtual_reference_environment(self.handle,int(connected),stamp_ns,
                *(v.ctypes.data_as(ctypes.POINTER(ctypes.c_double)) for v in values)))

    def tick(self):
        with self.lock:
            self._check(self.lib.virtual_reference_tick(self.handle,self.bus.now_ns));self._publications()
            count=self.lib.virtual_reference_hold_requests(self.handle)
            changed=count!=self.last_hold_requests;self.last_hold_requests=count;return changed

    def map(self,positions):
        q=np.asarray(positions,dtype=np.float64);wire=np.empty(6,dtype=np.float64)
        if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('invalid physical reference')
        with self.lock:
            result=self.lib.virtual_reference_map(self.handle,q.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                wire.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),self.bus.now_ns)
            if result<0:self._check(False)
            self._publications();return (wire if result else None),result

    def snapshot_states(self):
        """Read only the most recent actual original C++ publications."""
        with self.lock:
            return tuple(deepcopy(self.states[k]) for k in sorted(self.states))

    def legacy(self):
        with self.lock:return bool(self.lib.virtual_reference_legacy(self.handle))

    def close(self):
        with self.lock:
            if self.closed:return
            self.closed=True
            for registration in self.registrations:
                close=getattr(registration,'unregister',None) or getattr(registration,'shutdown',None)
                if close:close()
            self.lib.virtual_reference_delete(self.handle);self.events.close()
