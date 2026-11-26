// Compile the real production reference endpoints over a process-local ROS
// facade. No ROS master, ros::init, serial driver or roscpp library is used.
#include "virtual_execution_ros_local.hpp"
#include "alicia_d_driver/physical_reference_ros.hpp"
#include <exception>
#include <cstring>

namespace {
using namespace alicia_d_driver;
using isolated_reference_transport::Bytes;
struct EndpointPair {
    isolated_reference_transport::Context transport;
    ros::NodeHandle driver_node,hardware_node;
    std::unique_ptr<PhysicalReferenceRos> driver,hardware;
    Bytes response;
    std::string error;
    bool connected=false,has_written=false;
    uint64_t written_stamp=0;
    std::array<double,8> written{},target{},velocity{};
    uint64_t hold_requests=0;
    double gripper_stroke=0.;
    EndpointPair(uint64_t epoch,double stop,double stroke,uint64_t source_epoch,uint64_t monotonic_origin):
      driver_node(transport,reference_driver_node),hardware_node(transport,reference_hardware_node) {
        if(!std::isfinite(stroke)||stroke<=0.||stroke>.05)throw std::runtime_error("invalid original gripper stroke");
        gripper_stroke=stroke;
        ros::Time::init();ros::Time stamp;stamp.fromNSec(epoch);ros::Time::setNow(stamp);
        transport.stop_duration=stop;
        transport.task_source_epoch_ns=source_epoch;
        transport.task_monotonic_origin_ns=monotonic_origin;
        isolated_reference_transport::parameter_context()=&transport;
        const auto guard=[](const std::function<void()>& fn){fn();};
        driver.reset(new PhysicalReferenceRos(driver_node,true,guard,[this](ReferenceEvidence& e){
            e.connected=connected;
            // This is the local actuator transport's actual committed output,
            // never a desired trajectory alone or a simulated successful ACK.
            bool complete=has_written && e.sdk_stamp==written_stamp;
            for(size_t i=0;i<6;++i)complete=complete && std::isfinite(written[i])
                && std::isfinite(target[i]) && velocity[i]==0.
                && sdk_joint_position_encode(written[i])==sdk_joint_position_encode(target[i])
                && e.sdk[i]==sdk_joint_position_encode(written[i]);
            const double written_gap=written[7]-written[6],target_gap=target[7]-target[6];
            const auto radians=[this](double gap){const double pct=gap/gripper_stroke;const double deg=pct*100.;return deg*M_PI/180.;};
            const double written_radians=sdk_gripper_position_decode(sdk_gripper_position_encode(radians(written_gap)));
            complete=complete && reference_gripper_hold_complete(written_radians,radians(target_gap),
                written_radians,(velocity[7]-velocity[6])/gripper_stroke*100.*M_PI/180.);
            e.pending_complete=complete;
        },[this](){++hold_requests;}));
        hardware.reset(new PhysicalReferenceRos(hardware_node,false,guard,[](ReferenceEvidence&){},[](){}));
    }
    void at(uint64_t now) {
        isolated_reference_transport::parameter_context()=&transport;
        ros::Time stamp;stamp.fromNSec(now);ros::Time::setNow(stamp);
    }
};
template<class F> int guarded(EndpointPair* pair,F operation) {
    try{pair->error.clear();operation();return 1;}
    catch(const std::exception& e){pair->error=e.what();return 0;}
    catch(...){pair->error="unknown local reference exception";return 0;}
}
}
extern "C" {
void* virtual_reference_new(uint64_t epoch,double stop,double stroke,uint64_t source_epoch,uint64_t monotonic_origin) {
    try{return new EndpointPair(epoch,stop,stroke,source_epoch,monotonic_origin);}catch(...){return nullptr;}
}
int virtual_reference_clock(void* handle,uint64_t now,double* result) {
    auto* p=static_cast<EndpointPair*>(handle);return guarded(p,[&]{
        p->at(now);*result=PhysicalReferenceRos::clock().monotonic;
    });
}
void virtual_reference_delete(void* handle){delete static_cast<EndpointPair*>(handle);}
const char* virtual_reference_error(void* handle){return static_cast<EndpointPair*>(handle)->error.c_str();}
int virtual_reference_inject(void* handle,const char* topic,const char* caller,
                             const uint8_t* data,size_t size,uint64_t now) {
    auto* p=static_cast<EndpointPair*>(handle);return guarded(p,[&]{
        p->at(now);p->transport.inject({topic,caller,Bytes(data,data+size)});p->transport.drain();
    });
}
int virtual_reference_call(void* handle,const char* name,const char* caller,
                           const uint8_t* data,size_t size,uint64_t now) {
    auto* p=static_cast<EndpointPair*>(handle);return guarded(p,[&]{
        p->at(now);auto found=p->transport.services.find(name);
        if(found==p->transport.services.end())throw std::runtime_error("unimplemented local reference service");
        p->response=found->second(Bytes(data,data+size),caller);p->transport.drain();
    });
}
const uint8_t* virtual_reference_response(void* handle){return static_cast<EndpointPair*>(handle)->response.data();}
size_t virtual_reference_response_size(void* handle){return static_cast<EndpointPair*>(handle)->response.size();}
int virtual_reference_tick(void* handle,uint64_t now) {
    auto* p=static_cast<EndpointPair*>(handle);return guarded(p,[&]{p->at(now);p->transport.tick(now);});
}
int virtual_reference_environment(void* handle,int connected,uint64_t stamp,
                                  const double* written,const double* target,const double* velocity) {
    auto* p=static_cast<EndpointPair*>(handle);return guarded(p,[&]{
        p->connected=connected!=0;p->has_written=stamp>0;p->written_stamp=stamp;
        for(size_t i=0;i<8;++i){
            if(!std::isfinite(written[i])||!std::isfinite(target[i])||!std::isfinite(velocity[i]))
                throw std::runtime_error("nonfinite actual actuator evidence");
            p->written[i]=written[i];p->target[i]=target[i];p->velocity[i]=velocity[i];
        }
    });
}
// Return 1 for a bound admitted output, 2 for the genuine legacy phase, 0 for
// the original gate, -1 for a transport exception. Gated is never success.
int virtual_reference_map(void* handle,const double* physical,double* wire,uint64_t now) {
    auto* p=static_cast<EndpointPair*>(handle);int result=0;
    if(!guarded(p,[&]{
        p->at(now);p->transport.drain();
        if(p->driver->legacy_allowed_locked()&&p->hardware->legacy_allowed_locked()) {
            std::copy(physical,physical+6,wire);result=2;return;
        }
        p->hardware->healthy_locked();ReferenceVector q{};std::copy(physical,physical+6,q.begin());
        PhysicalReferenceCommand command;
        if(!p->hardware->encode_locked(q,command))return;
        if(!p->driver->admit_locked(command))return;
        std::copy(command.wire_positions_rad.begin(),command.wire_positions_rad.end(),wire);
        result=1;
    }))return -1;
    return result;
}
int virtual_reference_legacy(void* handle) {
    auto* p=static_cast<EndpointPair*>(handle);
    return p->driver->legacy_allowed_locked()&&p->hardware->legacy_allowed_locked();
}
uint64_t virtual_reference_hold_requests(void* handle){return static_cast<EndpointPair*>(handle)->hold_requests;}
int virtual_reference_has_publication(void* handle){return !static_cast<EndpointPair*>(handle)->transport.outgoing.empty();}
const char* virtual_reference_publication_topic(void* handle){return static_cast<EndpointPair*>(handle)->transport.outgoing.front().topic.c_str();}
const char* virtual_reference_publication_caller(void* handle){return static_cast<EndpointPair*>(handle)->transport.outgoing.front().caller.c_str();}
const uint8_t* virtual_reference_publication_data(void* handle){return static_cast<EndpointPair*>(handle)->transport.outgoing.front().data.data();}
size_t virtual_reference_publication_size(void* handle){return static_cast<EndpointPair*>(handle)->transport.outgoing.front().data.size();}
void virtual_reference_pop_publication(void* handle){static_cast<EndpointPair*>(handle)->transport.outgoing.pop_front();}
}
