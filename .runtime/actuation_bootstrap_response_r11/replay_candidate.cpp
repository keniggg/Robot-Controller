#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#include <iostream>
#include <iomanip>
#define private public
#include "alicia_d_driver/actuation_confirmation.hpp"
#undef private
int main() {
 ActuationConfirmationConfig cfg; cfg.position_quantization_rad=2*M_PI/4096.; ActuationConfirmation c(cfg); c.reset_for_positive_enable(0.);
 char kind; double t; std::vector<double> q(6);
 std::cout<<std::setprecision(17);
 while(std::cin>>kind>>t>>q[0]>>q[1]>>q[2]>>q[3]>>q[4]>>q[5]) {
  auto status=c.status_text(); auto start=c.stream_start_sec_; bool probe=c.probe_active_;
  if(kind=='T' && c.stream_baseline_.size()==6 && c.stream_target_.size()==6) {
   for(size_t i=0;i<6;++i) if((q[i]-c.stream_command_baseline_[i])*(c.latest_feedback_[i]-c.stream_baseline_[i])>0 &&
       std::abs(c.latest_feedback_[i]-c.stream_baseline_[i])>std::abs(c.stream_target_[i]-c.stream_command_baseline_[i])+c.config_.measured_response_min_delta_rad)
    std::cout<<"AHEAD "<<t<<" joint="<<i+1<<" measured="<<c.latest_feedback_[i]-c.stream_baseline_[i]<<" command="<<c.stream_target_[i]-c.stream_command_baseline_[i]<<"\n";
  }
  if(kind=='F') c.note_feedback(q,t);
  else {std::string why;if(!c.admit_command(q,t,&why)) std::cout<<"ADMIT_FAIL "<<why<<"\n";c.update(t);c.note_streamed_target(q,t);}
  if(start!=c.stream_start_sec_ || status!=c.status_text() || probe!=c.probe_active_) {
   std::cout<<t<<" "<<kind<<" "<<c.status_text()<<" stream_age="<<t-c.stream_start_sec_<<" probe="<<c.probe_active_;
   std::cout<<" command_delta=";for(size_t i=0;i<c.stream_target_.size();++i)std::cout<<c.stream_target_[i]-c.stream_command_baseline_[i]<<",";
   std::cout<<" measured_delta=";for(size_t i=0;i<c.stream_baseline_.size();++i)std::cout<<c.latest_feedback_[i]-c.stream_baseline_[i]<<",";
   std::cout<<"\n";
  }
 }
 std::cout<<"FINAL "<<c.status_text()<<"\n";
}

