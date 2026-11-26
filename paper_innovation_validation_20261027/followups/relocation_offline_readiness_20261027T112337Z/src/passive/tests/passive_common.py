"""SIMULATED borrowed owners. No SDK/ROS imports, initialization or connection."""
import ast
import copy
from collections import deque
import importlib
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import ModuleType, SimpleNamespace

import numpy as np
from common import Case
from fixtures import fixture
from passive_runtime import PassiveRuntime

HERE=Path(__file__).resolve().parents[1]
VISION=HERE/'candidate_ws/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision'
for name,path in [('alicia_flexible_grasp',VISION.parent),('alicia_flexible_grasp.vision',VISION)]:
    if name not in sys.modules:
        m=ModuleType(name);m.__path__=[str(path)];sys.modules[name]=m
import cv2
cv2.setNumThreads(1)
owner_module=importlib.import_module('alicia_flexible_grasp.vision.passive_owner')
base_module=importlib.import_module('alicia_flexible_grasp.vision.realsense_manager')
publication=importlib.import_module('alicia_flexible_grasp.vision.latest_rgbd_publication')
regional=importlib.import_module('alicia_flexible_grasp.vision.regional_stationary_depth')


class MemorySink:
    def __init__(self,output,kind):self.events=[];self.kind=kind;self.closed=False;self.counts={}
    def emit(self,event):self.events.append(copy.deepcopy(event));return True
    def close(self,phase,reason):self.closed=True;return dict(phase=phase,reason=reason,source_kind=self.kind,physical_accuracy_verified=False)


class FakeAdvanced:
    def __init__(self):self.calls=0;self.text=' {"parameters":{"fixture":"SIMULATED"},"fixture":true}\n';self.fail=False
    def serialize_json(self):
        self.calls+=1
        if self.fail:raise IOError('SIMULATED readback unavailable')
        return self.text


class Profile:
    def __init__(self,k,stream):self.k=k;self.stream=stream
    def fps(self):return 15
    def stream_type(self):return 'stream.'+self.stream
    def format(self):return 'format.bgr8' if self.stream=='color' else 'format.z16'
    def stream_index(self):return 0
    def unique_id(self):return 3 if self.stream=='color' else 0
    def as_video_stream_profile(self):return self
    def get_intrinsics(self):
        return SimpleNamespace(width=self.k['width'],height=self.k['height'],fx=self.k['fx'],fy=self.k['fy'],
            ppx=self.k['cx'],ppy=self.k['cy'],model=self.k['model'],coeffs=self.k['coeffs'])


class Frame:
    def __init__(self,a,k,stream,index=0):self.array=a;self.profile=Profile(k,stream);self.stream=stream;self.index=index
    def get_data(self):return self.array
    def get_profile(self):return self.profile
    def get_frame_number(self):return (100 if self.stream=='color' else 200)+self.index
    def get_timestamp(self):return 1000.+self.index*1000./15
    def get_frame_timestamp_domain(self):return 'timestamp_domain.hardware_clock'
    def supports_frame_metadata(self,name):return False


class Frames:
    def __init__(self,color,depth):self.color,self.depth=color,depth
    def get_color_frame(self):return self.color
    def get_depth_frame(self):return self.depth


class Pipeline:
    def __init__(self,e):self.e=e;self.index=0;self.fail=False
    def wait_for_frames(self):
        if self.fail:raise IOError('SIMULATED wait error')
        e=self.e;i=self.index;self.index+=1
        return Frames(Frame(e['arrays']['color_native'],e['upstream_metadata']['profile']['color_intrinsics'],'color',i),
                      Frame(e['arrays']['depth_native'],e['upstream_metadata']['profile']['native_depth_intrinsics'],'depth',i))


class Align:
    def process(self,frames):
        d=frames.depth;c=frames.color
        return Frames(c,Frame(np.roll(d.array,1,axis=1),c.profile.k,'depth',d.index))


class Rectifier:
    identity=False
    def __init__(self,shape):
        h,w=shape;self.height,self.width=h+1,w+2
        v,u=np.indices(shape);self.target_indices=((v+1)*self.width+u+1).ravel();self.fail=False
    def apply(self,color,depth):
        if self.fail:raise ValueError('SIMULATED rectifier failure after filtering')
        rgb=np.zeros((self.height,self.width,3),np.uint8);z=np.zeros((self.height,self.width),np.uint16)
        rgb.reshape(-1,3)[self.target_indices]=color.reshape(-1,3);z.ravel()[self.target_indices]=depth.ravel()
        return rgb,z


class Filter:
    def __init__(self,fail=False,fail_before=False):self.calls=0;self.history_updates=0;self.fail=fail;self.fail_before=fail_before;self.options={}
    def set_option(self,key,value):self.options[key]=value
    def process(self,frame):
        self.calls+=1
        if self.fail_before:raise ValueError('SIMULATED filter entered before update')
        self.history_updates+=1
        if self.fail:raise ValueError('SIMULATED filter changed history then failed')
        return frame


class Message:
    __slots__=('name','position','header','transforms','_connection_header')
    _type='SIMULATED/Context';_md5sum='SIMULATED';_full_text='SIMULATED fixture definition'
    def __init__(self,positions=(0.,0.),kind='accepted_feedback'):
        self.name=['j1','j2'];self.position=list(positions);self.header={'stamp_ns':10,'frame_id':'sdk_measured'}
        self.transforms=[{'parent':'base_link','child':'camera_link','source_kind':'synthetic_fixture'}]
        self._connection_header={'callerid':'/alicia_d_driver_node' if kind in ('sdk_command','accepted_feedback') else '/SIMULATED_tf'}
    def serialize(self,buffer):buffer.write(json.dumps({'name':self.name,'position':self.position,'header':self.header,'transforms':self.transforms}).encode())


class PassiveCase(Case):
    def runtime_owner(self,sink_factory=MemorySink,observed=True,regional_mode=False):
        e=fixture();profile=copy.deepcopy(e['upstream_metadata']['profile'])
        rt=PassiveRuntime(dict(enabled=True,control_directory=str(self.root/'control'),output_root=str(self.root),source_kind='synthetic_fixture',simulation_only=True,external_access_allowed=False),
            dict(async_publication_enabled=True,runtime_profile={'geometry_activation_stamp_ns':'123456'}),sink_factory=sink_factory)
        cls=owner_module.ObservedRealSenseManager if observed else base_module.RealSenseManager
        kwargs=dict(width=4,height=3,fps=15,mode_depth_preset_cfg=dict(stationary_temporal_enabled=True,regional_stationary_enabled=regional_mode))
        if observed:kwargs['passive_observer']=rt
        owner=cls(**kwargs);owner.runtime_profile=profile;owner.depth_scale=.00037;owner.depth_scale_source='sdk_depth_sensor'
        owner.pipeline=Pipeline(e);owner.align=Align();owner._sdk_color_alignment_owner=owner.align
        owner.pair_rectifier=Rectifier((3,4));owner.capture_upstream_enabled=True
        adv=FakeAdvanced();owner.mode_depth_preset=SimpleNamespace(mode='unknown',advanced=adv)
        owner.depth_filters=[Filter()];owner.applied_depth_filters=[{'name':'spatial','options':{}}]
        owner.rs=SimpleNamespace(frame_metadata_value=SimpleNamespace(),
            option=SimpleNamespace(filter_smooth_alpha='alpha',filter_smooth_delta='delta',holes_fill='persistence'),
            temporal_filter=lambda:Filter())
        owner.provider_calls=0
        def provider():owner.provider_calls+=1;return True
        owner.stationary_depth_provider=provider
        return rt,owner,e

    def start(self,rt,owner,n=1,**kwargs):
        request=dict(confirmation='confirmed',fixed_view_only=True,source_read_attempts=n,max_duration_sec=10,
            session_name='SIMULATED_session',expected_camera_owner_id=rt.camera_owner(owner)['camera_owner_id'],
            target_mode='unknown',target_preset='high_accuracy',require_advanced_readback=True,require_stationary_gate=True)
        request.update(kwargs);rt.start(owner,request);return request

    def finish(self,rt,owner):
        rt.poll(owner)
        if rt.finalizer:rt.finalizer.join(10)
        self.assertFalse(rt.finalizer and rt.finalizer.is_alive())
        return rt.final_result

    def complete_read(self,rt,owner,stamp=1792807897584093093):
        color,depth=owner.read()
        rt.complete_pair(owner,color,depth,stamp,time.monotonic(),rt.camera_config)
        rt.publication('publish_complete',read_id=owner._passive_read_id)
        return color,depth


def camera_class(ros):
    p=HERE/'candidate_ws/src/alicia_flexible_grasp_supervisor/scripts/camera_node.py'
    tree=ast.parse(p.read_text());definitions=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))]
    namespace=dict(copy=copy,deque=deque,json=json,math=math,threading=threading,time=time,cv2=cv2,np=np,
        rospy=ros,Image=Message,JointState=Message,String=Message,CvBridge=None,RealSenseManager=base_module.RealSenseManager)
    exec(compile(ast.Module(body=definitions,type_ignores=[]),str(p),'exec'),namespace)
    return namespace['CameraNode']
