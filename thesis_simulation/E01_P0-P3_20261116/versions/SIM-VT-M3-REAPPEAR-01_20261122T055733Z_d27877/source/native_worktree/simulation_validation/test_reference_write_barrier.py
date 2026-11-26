"""Constructed transport and original C++ kernel fixtures, never mj_step."""
from copy import deepcopy
import ctypes
import json
from pathlib import Path
import subprocess
from types import SimpleNamespace as NS

import numpy as np
import pytest

from .reference_write_barrier import optional_commit_barrier, validate_scope
from .test_gated_reference_coordinate import constructed
from .test_virtual_execution import parameters
from .virtual_execution import VirtualExecution, point
from .inprocess_transport import InProcessTransport
from .virtual_execution_reference import serialized


@pytest.fixture(scope='module')
def original_codec(tmp_path_factory):
    root=tmp_path_factory.mktemp('reference_barrier_codec')
    source=Path('simulation_validation/virtual_feedback_contract.cpp').resolve()
    include=Path('src/real-arm/alicia_d_driver/include/alicia_d_driver').resolve()
    library=root/'codec.so'
    result=subprocess.run(['/usr/bin/g++','-std=c++14','-O2','-shared','-fPIC',
        '-I'+str(include),str(source),'-o',str(library)],capture_output=True,text=True,timeout=30)
    assert result.returncode==0,result.stdout+result.stderr
    lib=ctypes.CDLL(str(library));dp=ctypes.POINTER(ctypes.c_double)
    lib.virtual_sdk_encode_decode.argtypes=[dp,ctypes.c_double,dp,ctypes.POINTER(ctypes.c_uint16)]
    lib.virtual_sdk_encode_decode.restype=ctypes.c_int
    def encode(q):
        q=np.ascontiguousarray(q,dtype=np.float64)
        written=np.empty(8,dtype=np.float64);words=np.empty(7,dtype=np.uint16)
        ok=lib.virtual_sdk_encode_decode(q.ctypes.data_as(dp),.05,written.ctypes.data_as(dp),
                                        words.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)))
        if not ok:raise ValueError('original SDK command codec rejected fixture')
        return written,words
    return encode


@pytest.fixture
def gate(constructed,original_codec):
    r=constructed;e=r.e
    e.driver=NS(acquired=True,last_committed_stamp=e.bus.now_ns-100000000,
                last_command_step=5,quantize_command=original_codec)
    e.write_stamp=e.driver.last_committed_stamp;e.last_transmit=e.write_stamp;e.write_step=5
    return r


@pytest.mark.parametrize('phase',['prepare','release'])
def test_paired_gate_keeps_full_original_words_and_does_not_edit_evidence(gate,phase):
    r=gate
    if phase=='release':
        r.c.lease.release_counts=tuple(r.c.lease.template.baseline_sdk_counts)
        for s in r.states:s.phase=r.c.lease.RELEASE_PENDING
    before=deepcopy(r.states)  # Explicit Mock namespaces, not ROS wire messages.
    proof=optional_commit_barrier(r.e,r.e.written.copy(),np.zeros(8))
    assert proof['sdk_position_words']==[2048]*6+[1000]
    assert proof['retained_write_stamp_ns']==r.e.write_stamp
    assert proof['source_cache_modified'] is False
    assert r.states==before


def test_pre_gate_inflight_same_word_commit_can_drain_without_forging_pending(gate):
    r=gate
    for s in r.states:s.pending_complete=False
    before=deepcopy(r.states)
    proof=optional_commit_barrier(r.e,r.e.written,np.zeros(8))
    assert proof['observed_pending_complete']==[False,False]
    assert r.states==before


@pytest.mark.parametrize('fault',['mixed_phase','fault','manual_phase','ungated','binding','epoch','manual_owner','missing_lease'])
def test_nonmatching_gate_never_acquires_barrier_authority(gate,fault):
    r=gate
    if fault=='mixed_phase':r.states[0].phase=r.c.lease.LEGACY
    elif fault=='fault':r.states[0].phase=r.states[1].phase=r.c.lease.FAULT
    elif fault=='manual_phase':r.states[0].phase=r.states[1].phase=r.c.lease.MANUAL
    elif fault=='ungated':r.states[0].output_gated=False
    elif fault=='binding':r.states[0].binding_id+='different'
    elif fault=='epoch':r.states[0].epoch_ns+=1
    elif fault=='manual_owner':r.e.manual=True
    else:r.gateway._physical_reference_lease=None
    assert optional_commit_barrier(r.e,r.e.written,np.zeros(8)) is None


@pytest.mark.parametrize('fault',['unwritten','unacquired','different_commit','arm_change','gripper_change',
                                  'arm_velocity','gripper_velocity','sdk_words','stale','future','expired'])
def test_matching_gate_cannot_hide_new_motion_or_unqualified_evidence(gate,fault):
    r=gate;target=r.e.written.copy();velocity=np.zeros(8)
    if fault=='unwritten':r.e.write_stamp=0;r.e.driver.last_committed_stamp=None;r.e.last_transmit=-1
    elif fault=='unacquired':r.e.driver.acquired=False
    elif fault=='different_commit':r.e.driver.last_committed_stamp+=1
    elif fault=='arm_change':target[0]+=.003
    elif fault=='gripper_change':target[-2:]=[-.0245,.0245]
    elif fault=='arm_velocity':velocity[0]=.001
    elif fault=='gripper_velocity':velocity[-2:]=[-.0001,.0001]
    elif fault=='sdk_words':r.states[0].sdk_counts[0]+=1
    elif fault=='stale':r.states[0].header.stamp=r.e.bus.rospy.Time.from_sec(9.)
    elif fault=='future':r.states[0].header.stamp=r.e.bus.rospy.Time.from_sec(11.)
    else:r.c.clock.mono=r.c.lease.local_deadline
    with pytest.raises(ValueError):optional_commit_barrier(r.e,target,velocity)


@pytest.mark.parametrize('enabled,phase,execute,clock',[(1,True,True,'physics'),(True,False,True,'physics'),
    (True,True,False,'physics'),(True,True,True,'wall')])
def test_candidate_cannot_enter_ordinary_execution(enabled,phase,execute,clock):
    with pytest.raises(ValueError):validate_scope(enabled,qualified_phase=phase,virtual_execution=execute,task_clock=clock)


def test_explicit_scope_and_original_default():
    validate_scope(False,qualified_phase=False,virtual_execution=False,task_clock='wall')
    validate_scope(True,qualified_phase=True,virtual_execution=True,task_clock='physics')


@pytest.mark.parametrize('candidate',[False,True])
def test_mock_next_commit_keeps_ctrl_and_resumes_original_keepalive(gate,original_codec,tmp_path,candidate):
    """Only constructed commit boundaries: no physical sample is generated."""
    r=gate;params=parameters();bus=InProcessTransport(params,r.c.clock.ros).install();commits=[]
    driver=NS(acquired=True,last_committed_stamp=bus.now_ns-100000000,last_command_step=5,
              quantize_command=original_codec,admit_command=lambda *a:True)
    def commit(target,stamp,step,**fields):
        commits.append(dict(target=target.copy(),stamp=stamp,step=step,fields=fields))
        driver.last_committed_stamp=stamp;driver.last_command_step=step
    driver.commit_command=commit
    e=VirtualExecution(bus,params,tmp_path/'mock_execution',driver,r.e.written,.002,
                       reference_write_barrier_candidate=candidate)
    try:
        bus.drain();e.speed_profiles=r.e.speed_profiles
        e.write_stamp=driver.last_committed_stamp;e.last_transmit=e.write_stamp;e.write_step=5
        e.reference.snapshot_states=lambda:deepcopy(r.states)
        e.reference.map=lambda q:(None,0)
        first=e.next_command(0.,5)
        assert np.array_equal(first,r.e.written)
        assert bool(e.pending['transmit']) is not candidate
        e.commit_written(first,0.,5)
        if candidate:
            assert not commits and e.write_stamp==bus.now_ns-100000000
            assert e.reference_write_barrier_suppressed==1
        else:
            assert len(commits)==1 and e.write_stamp==bus.now_ns
        # The legitimate two-RPC transition itself gets no new authority or
        # new throw: once both endpoints are legacy the original keepalive is
        # due, without refreshing an old timestamp to manufacture readiness.
        for state in r.states:state.phase=r.c.lease.LEGACY;state.output_gated=False
        e.reference.map=lambda q:(e.written[:6].copy(),2)
        bus.advance(e.epoch+100000000,run_timers=False);r.c.clock.ros=bus.now_ns
        second=e.next_command(.1,5)
        assert e.pending['transmit'] and np.array_equal(second,first)
        e.commit_written(second,.1,5)
        assert commits[-1]['stamp']==bus.now_ns and np.array_equal(commits[-1]['target'],first)
        assert e.last_observed_step==0 and not hasattr(e,'data') and not hasattr(e,'model')
    finally:e.close(restore=True);bus.close()


def test_original_cpp_release_requires_coherent_actual_write_observation(tmp_path):
    """Only SDK-write/cache ordering changes; original release stays exact."""
    include=Path('src/real-arm/alicia_d_driver/include').resolve()
    source=tmp_path/'release_order.cpp';binary=tmp_path/'release_order'
    source.write_text(r'''
#include "alicia_d_driver/physical_reference_contract.hpp"
#include <iostream>
using namespace alicia_d_driver;
int main(){
 const uint64_t now_ns=1794454325457262926ULL, observed=1794454325357262926ULL;
 for(const std::string name:{"write_before_cache","no_optional_write","real_cache_caught_up","different_sdk_word","different_controller_word","unwritten","stale","old_controller","expired","moving"}){
  ReferenceClock now{now_ns,100.};PhysicalReferenceContract c;ReferenceEvidence e;
  c.phase=ReferencePhase::RELEASE_PENDING;c.binding.id="binding";c.binding.owner="owner";
  c.binding.epoch=now_ns-1000000000ULL;c.binding.issued=c.binding.epoch;c.binding.deadline=now_ns+1000000000ULL;
  c.binding.episode_deadline=c.binding.deadline;c.monotonic_deadline=101.;c.outer_monotonic_deadline=101.;
  c.prepared_ns=now_ns-400000000ULL;c.goal_terminal=true;c.goal_status=3;c.goal_error=0;
  c.binding.baseline={{2047,1793,2523,2057,1420,1028}};
  e.sdk=c.binding.baseline;e.epoch=c.binding.epoch;e.connected=e.confirmed=e.action_idle=true;e.manual=false;
  e.sdk_stamp=observed;e.encoder_stamp=observed+2000000ULL;e.controller_stamp=now_ns-10000000ULL;
  e.stable_since=observed-400000000ULL;e.sdk_samples=5;e.encoder_samples=5;
  e.encoder=e.controller=PhysicalReferenceContract::decoded(e.sdk);e.velocity.fill(0.);e.acceleration.fill(0.);
  uint64_t actual_written=observed;
  if(name=="write_before_cache")actual_written=now_ns;
  if(name=="real_cache_caught_up")actual_written=e.sdk_stamp=now_ns;
  if(name=="different_sdk_word")++e.sdk[0];
  if(name=="different_controller_word")e.controller[0]=sdk_joint_position_decode(e.sdk[0]+1);
  if(name=="unwritten")actual_written=e.sdk_stamp=0;
  if(name=="stale")actual_written=e.sdk_stamp=now_ns-500000001ULL;
  if(name=="old_controller")e.controller_stamp=c.prepared_ns;
  if(name=="expired")c.binding.deadline=now_ns;
  if(name=="moving")e.velocity[0]=.001;
  e.pending_complete=actual_written>0 && e.sdk_stamp==actual_written;
  const bool same_controller=PhysicalReferenceContract::words(e.controller)==e.sdk;
  const auto result=c.release_commit(1,"binding","owner",now,e);
  std::cout<<name<<" "<<result.ok<<" "<<result.code<<" "<<e.pending_complete<<" "<<same_controller<<"\n";
 }
}
''')
    build=subprocess.run(['/usr/bin/g++','-std=c++14','-O2','-I'+str(include),str(source),'-o',str(binary)],
                         capture_output=True,text=True,timeout=30)
    assert build.returncode==0,build.stdout+build.stderr
    process=subprocess.run([str(binary)],capture_output=True,text=True,check=True,timeout=5)
    rows={}
    for line in process.stdout.splitlines():
        name,ok,code,pending,same=line.split()
        rows[name]=dict(ok=bool(int(ok)),code=code,pending_complete=bool(int(pending)),same_controller_words=bool(int(same)))
    (tmp_path/'release_order_results.json').write_text(json.dumps(rows,indent=2))
    assert rows['write_before_cache']==dict(ok=False,code='REFERENCE_RELEASE_NOT_SAME_WIRE',pending_complete=False,same_controller_words=True)
    for name in ['no_optional_write','real_cache_caught_up']:
        assert rows[name]['ok'] and rows[name]['code']=='REFERENCE_RELEASED_SAME_WIRE'
    for name in ['different_sdk_word','different_controller_word','unwritten','stale','old_controller','expired','moving']:
        assert not rows[name]['ok'],(name,rows[name])
