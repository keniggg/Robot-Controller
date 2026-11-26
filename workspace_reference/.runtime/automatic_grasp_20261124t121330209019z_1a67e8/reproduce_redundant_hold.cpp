#include "alicia_d_driver/physical_reference_contract.hpp"
#include <trajectory_interface/quintic_spline_segment.h>
#include <iostream>
using namespace alicia_d_driver;
using Segment=trajectory_interface::QuinticSplineSegment<double>;
static ReferenceVector initial={-1.9220779272207063,0.23469906054650247,-0.20862138715244738,-0.032213596545598494,-0.4003689856381525,0.04448544284868361};
static ReferenceVector target={-1.9220779272207085,0.2346990605465031,-0.2086213871524472,-0.032213596545598466,-0.4003689856381523,0.044485442848683596};
PhysicalReferenceContract prepared(ReferenceEvidence &e,ReferenceClock &now) {
 PhysicalReferenceContract c; e.connected=e.confirmed=e.pending_complete=e.action_idle=true;e.manual=false;
 e.epoch=1000000000ULL; e.sdk={795,2201,1912,2027,1787,2077};
 e.controller=initial; e.encoder=PhysicalReferenceContract::decoded(e.sdk);
 e.sdk_stamp=e.encoder_stamp=e.controller_stamp=now.ros_ns-10000000;
 e.stable_since=now.ros_ns-400000000;e.sdk_samples=e.encoder_samples=5;
 ReferenceBinding b;b.id="isolated";b.owner="owner";b.epoch=e.epoch;b.generation=1;
 b.plan=std::string(64,'a');b.model=std::string(64,'b');b.baseline=e.sdk;
 b.sdk_stamp=e.sdk_stamp;b.encoder_stamp=e.encoder_stamp;b.issued=now.ros_ns;
 b.deadline=now.ros_ns+60000000000ULL;b.duration=60;b.episode="test";
 b.episode_deadline=b.deadline;b.episode_duration=60;
 if(!c.prepare(b,1,now,e).ok)throw std::runtime_error("prepare fixture rejected");
 c.fault("fixture_original_failed_episode");e.manual=e.manual_reference=true;
 if(!c.release_prepare(2,b.id,b.owner,now,e).ok)throw std::runtime_error("release fixture rejected");
 now.ros_ns+=20000000ULL;now.monotonic+=.02;
 e.sdk_stamp=e.encoder_stamp=e.controller_stamp=now.ros_ns;
 return c;
}
int main(){
 ReferenceClock n{10000000000ULL,100};ReferenceEvidence e;auto c=prepared(e,n);
 Segment::State start(6),end(6),sample(6);
 for(size_t i=0;i<6;++i){start.position[i]=initial[i];end.position[i]=target[i];
 start.velocity[i]=start.acceleration[i]=end.velocity[i]=end.acceleration[i]=0;}
 Segment segment(0.,start,.30,end);segment.sample(.00001,sample);
 for(size_t i=0;i<6;++i){e.controller[i]=sample.position[i];e.velocity[i]=sample.velocity[i];e.acceleration[i]=sample.acceleration[i];}
 auto fail=c.check(n,e);bool rejects=!fail.ok&&c.phase==ReferencePhase::FAULT&&fail.code=="REFERENCE_MANUAL_CLEANUP_SOURCE_CHANGED";
 std::cout<<"{\"case\":\"real_quintic_redundant_hold_reproduces_fault\",\"passed\":"<<(rejects?"true":"false")<<",\"code\":\""<<fail.code<<"\"}\n";
 ReferenceClock n2{10000000000ULL,100};ReferenceEvidence e2;auto c2=prepared(e2,n2);
 auto live=c2.check(n2,e2);auto commit=c2.release_commit(3,c2.binding.id,c2.binding.owner,n2,e2);
 bool no_op=live.ok&&commit.ok&&c2.legacy_allowed()&&c2.words(e2.controller)==e2.sdk;
 std::cout<<"{\"case\":\"unchanged_stationary_reference_passes_original_release_checks\",\"passed\":"<<(no_op?"true":"false")<<",\"code\":\""<<commit.code<<"\"}\n";
 return rejects&&no_op?0:1;
}
