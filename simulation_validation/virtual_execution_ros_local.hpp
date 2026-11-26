#pragma once
// A deliberately tiny, socket-free transport for the unchanged production
// PhysicalReferenceRos. This translation unit MUST NOT link librocpp or include
// ros/node_handle.h. Message serialization and rostime are the real ROS types.
#include <ros/serialization.h>
#include <ros/message_event.h>
#include <ros/service_callback_helper.h>
#include <boost/make_shared.hpp>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace isolated_reference_transport {
using Bytes=std::vector<uint8_t>;
struct Publication {std::string topic,caller;Bytes data;};
template<class T> Bytes encode(const T& message) {
    Bytes bytes(ros::serialization::serializationLength(message));
    ros::serialization::OStream stream(bytes.data(),bytes.size());
    ros::serialization::serialize(stream,message);return bytes;
}
template<class T> boost::shared_ptr<T> decode(const Bytes& bytes) {
    auto message=boost::make_shared<T>();
    ros::serialization::IStream stream(const_cast<uint8_t*>(bytes.data()),bytes.size());
    ros::serialization::deserialize(stream,*message);
    if(stream.getLength()!=0)throw std::runtime_error("trailing local ROS wire data");
    return message;
}
struct Context {
    using Callback=std::function<void(const Publication&)>;
    using Service=std::function<Bytes(const Bytes&,const std::string&)>;
    struct Timed {uint64_t next,period;std::function<void()> callback;};
    std::map<std::string,std::vector<Callback>> subscribers;
    std::map<std::string,Service> services;
    std::deque<Publication> pending,outgoing;
    std::vector<Timed> timers;
    double stop_duration=0.;
    uint64_t task_source_epoch_ns=0,task_monotonic_origin_ns=0;
    void publish(const Publication& item) {
        if(pending.size()>=4096||outgoing.size()>=4096)
            throw std::runtime_error("local reference publication overflow");
        pending.push_back(item);outgoing.push_back(item);
    }
    void inject(const Publication& item) {
        if(pending.size()>=4096)throw std::runtime_error("local reference injection overflow");
        pending.push_back(item);
    }
    void drain() {
        size_t count=0;
        while(!pending.empty()) {
            if(++count>4096)throw std::runtime_error("local reference delivery overflow");
            const auto item=pending.front();pending.pop_front();
            const auto found=subscribers.find(item.topic);
            if(found!=subscribers.end())for(const auto& callback:found->second)callback(item);
        }
    }
    void tick(uint64_t now) {
        // Source time is owned by the actual physics thread. C++ steady_clock
        // inside the original reference implementation remains a wall clock.
        ros::Time stamp;stamp.fromNSec(now);ros::Time::setNow(stamp);
        drain();
        for(auto& timer:timers)if(now>=timer.next){timer.next=now+timer.period;timer.callback();drain();}
    }
};
inline Context*& parameter_context(){static Context* value=nullptr;return value;}
inline double task_monotonic() {
    const auto* context=parameter_context();const uint64_t now=ros::Time::now().toNSec();
    if(!context || !context->task_source_epoch_ns || !context->task_monotonic_origin_ns
       || now<context->task_source_epoch_ns)throw std::runtime_error("unbound physical task clock");
    return double(context->task_monotonic_origin_ns+now-context->task_source_epoch_ns)*1e-9;
}
inline boost::shared_ptr<ros::M_string> header(const std::string& caller) {
    auto result=boost::make_shared<ros::M_string>();(*result)["callerid"]=caller;return result;
}
}

namespace ros {
// No roscpp transport classes are constructed. These types are local facade
// definitions, solely to compile the original reference callbacks unchanged.
class Subscriber {};
class ServiceServer {};
class Timer {};
class Publisher {
    isolated_reference_transport::Context* context_=nullptr;
    std::string topic_,caller_;
public:
    Publisher()=default;
    Publisher(isolated_reference_transport::Context* context,std::string topic,std::string caller)
      :context_(context),topic_(std::move(topic)),caller_(std::move(caller)){}
    template<class M> void publish(const M& message)const {
        if(!context_)throw std::runtime_error("unbound local publisher");
        context_->publish({topic_,caller_,isolated_reference_transport::encode(message)});
    }
};
class NodeHandle {
    isolated_reference_transport::Context* context_;
    std::string caller_;
public:
    NodeHandle(isolated_reference_transport::Context& context,const std::string& caller)
      :context_(&context),caller_(caller){}
    template<class M> Publisher advertise(const std::string& topic,uint32_t,bool=false) {
        return Publisher(context_,topic,caller_);
    }
    template<class M,class T> Subscriber subscribe(const std::string& topic,uint32_t,
        void(T::*callback)(const MessageEvent<M const>&),T* object) {
        context_->subscribers[topic].push_back([callback,object](const isolated_reference_transport::Publication& item){
            auto message=isolated_reference_transport::decode<M>(item.data);
            MessageEvent<M const> event(message,isolated_reference_transport::header(item.caller),Time::now());
            (object->*callback)(event);
        });return {};
    }
    template<class M,class T> Subscriber subscribe(const std::string& topic,uint32_t,
        void(T::*callback)(const boost::shared_ptr<M const>&),T* object) {
        context_->subscribers[topic].push_back([callback,object](const isolated_reference_transport::Publication& item){
            boost::shared_ptr<M const> message=isolated_reference_transport::decode<M>(item.data);
            (object->*callback)(message);
        });return {};
    }
    template<class Request,class Response,class T> ServiceServer advertiseService(const std::string& name,
        bool(T::*callback)(ServiceEvent<Request,Response>&),T* object) {
        if(context_->services.count(name))throw std::runtime_error("duplicate local reference service");
        context_->services[name]=[callback,object](const isolated_reference_transport::Bytes& bytes,const std::string& caller){
            boost::shared_ptr<Request const> request=isolated_reference_transport::decode<Request>(bytes);
            auto response=boost::make_shared<Response>();
            ServiceEvent<Request,Response> event(request,response,isolated_reference_transport::header(caller));
            if(!(object->*callback)(event))throw std::runtime_error("local reference service failed");
            return isolated_reference_transport::encode(*response);
        };return {};
    }
    template<class T> Timer createTimer(const Duration& period,void(T::*callback)(const TimerEvent&),T* object) {
        if(period.toNSec()<=0)throw std::runtime_error("invalid local reference timer");
        context_->timers.push_back({Time::now().toNSec()+uint64_t(period.toNSec()),
            uint64_t(period.toNSec()),[callback,object](){(object->*callback)(TimerEvent());}});return {};
    }
};
namespace param {
inline bool get(const std::string& name,double& value) {
    auto* context=isolated_reference_transport::parameter_context();
    if(!context||name!="/alicia_controller/stop_trajectory_duration")return false;
    value=context->stop_duration;return true;
}
}
}
