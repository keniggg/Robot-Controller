#include <alicia_d_driver/physical_reference_ros.hpp>
#include <cstdlib>
#include <iostream>
using namespace alicia_d_driver;
int main(int argc,char** argv) {
    if(argc!=2 || !std::getenv("ROS_MASTER_URI") ||
        std::string(std::getenv("ROS_MASTER_URI"))!="http://127.0.0.1:21873") return 3;
    const bool driver=std::string(argv[1])=="driver";
    ros::init(argc,argv,driver?"alicia_d_driver_node":"bessica_d_hw_interface");
    ros::NodeHandle nh;
    uint64_t committed=0,encoder_stamp=0;
    ReferenceVector words_as_q{};
    PhysicalReferenceRos endpoint(nh,driver,[](const std::function<void()>& f){f();},
        [&](ReferenceEvidence& e){if(driver)e.pending_complete=committed && e.sdk_stamp==committed && e.sdk==PhysicalReferenceContract::words(words_as_q);},[]{});
    auto feedback=nh.advertise<sensor_msgs::JointState>("/alicia_d/accepted_joint_states",10);
    auto ack=nh.advertise<std_msgs::String>("/alicia_d/actuation_status",10);
    auto sub=nh.subscribe<CommittedSdkReference>("/fixture/confirmed_write",10,
        [&](const CommittedSdkReference::ConstPtr& msg) {
            if(!driver)return;
            committed=msg->sdk.header.stamp.toNSec();
            if(msg->sdk.position.size()==6)std::copy(msg->sdk.position.begin(),msg->sdk.position.end(),words_as_q.begin());
            endpoint.record_committed_write_locked(msg->sdk,msg->reference);
            auto measured=msg->reference;measured.header.frame_id="sdk_measured";
            measured.header.stamp=ros::Time::now();
            if(measured.header.stamp.toNSec()>encoder_stamp){
                encoder_stamp=measured.header.stamp.toNSec();feedback.publish(measured);
            }
            std_msgs::String state;state.data="CONFIRMED:OFFLINE_FIXTURE";ack.publish(state);
        });
    ros::spin();
}
