// Process-local C ABI over original pure contracts. No hardware/ROS includes.
#include "actuation_confirmation.hpp"
#include "joint_feedback_recovery.hpp"
#include "sdk_position_codec.hpp"
#include <memory>

struct VirtualContract {
  ActuationConfirmation actuation;
  alicia_d_driver::InitialJointFeedbackWindow acquisition;
  alicia_d_driver::InitialJointFeedbackConfig config;
  std::string status;
  VirtualContract(const double* c, double period, int count):
    actuation(ActuationConfirmationConfig{c[0],c[1],c[2],c[3],c[4]}),
    config{2.0*(2.0*M_PI/4096.0),2.0*period,2.0*period,count} {}
};
extern "C" {
int virtual_sdk_encode_decode(const double* requested,double stroke,double* written,uint16_t* words) {
  if(!std::isfinite(stroke)||stroke<=0.||stroke>.05)return 0;
  for(size_t i=0;i<8;++i)if(!std::isfinite(requested[i]))return 0;
  if(requested[6]<-stroke/2.||requested[6]>0.||requested[7]<0.||requested[7]>stroke/2.
     ||std::abs(requested[6]+requested[7])>1e-12)return 0;
  for(size_t i=0;i<6;++i) {
    if(requested[i]<-M_PI||requested[i]>M_PI)return 0;
    words[i]=sdk_joint_position_encode(requested[i]);
    written[i]=sdk_joint_position_decode(words[i]);
  }
  // Identical operation order to the production meter-input conversion.
  const double meters=requested[7]-requested[6];
  const double pct=meters/stroke;
  const double deg=pct*100.;
  const double radians=deg*M_PI/180.;
  words[6]=sdk_gripper_position_encode(radians);
  const double gap=static_cast<double>(words[6])/1000.*stroke;
  written[6]=-gap/2.;written[7]=gap/2.;return 1;
}
int virtual_sdk_observe_decode(const double* actual,double stroke,double* measured,uint16_t* words,
                               double physical_aperture,int aperture_available) {
  if(!std::isfinite(stroke)||stroke<=0.||stroke>.05)return 0;
  for(size_t i=0;i<8;++i)if(!std::isfinite(actual[i]))return 0;
  // A has two physical finger joints but the SDK reports one full opening.
  // Their physical common-mode displacement is not an encoder command.
  const double gap=actual[7]-actual[6];
  if(aperture_available!=0 && aperture_available!=1)return 0;
  if(aperture_available && (!std::isfinite(physical_aperture)
      ||physical_aperture<0.||physical_aperture>stroke))return 0;
  if(gap<0.||gap>stroke) {
    // Sensor digitization is distinct from a command or physical clearance.
    // Only the nearest endpoint cell of the original 1001-level encoder is
    // representable here, and only with independently checked, same-step
    // physical finger clearance. No position, limit or actuator is changed.
    const double endpoint=gap<0.?0.:stroke;
    if(!aperture_available || std::abs(gap-endpoint)>=stroke/2000.)return 0;
  }
  for(size_t i=0;i<6;++i) {
    if(actual[i]<-M_PI||actual[i]>M_PI)return 0;
    words[i]=sdk_joint_position_encode(actual[i]);
    measured[i]=sdk_joint_position_decode(words[i]);
  }
  // Explicit ideal nearest-count sensor assumption: the original command
  // codec generates words from real physical positions, not held targets.
  const double pct=gap/stroke;
  const double radians=(pct*100.)*M_PI/180.;
  words[6]=sdk_gripper_position_encode(radians);
  // Preserve the exact operation order of parse_sdk_joint_state_frame and
  // publish_joint_state; SDK feedback has no velocity fields.
  const double internal=(static_cast<double>(words[6])/1000.)*100.*M_PI/180.;
  const double degrees=std::max(0.,std::min(100.,internal*180./M_PI));
  measured[6]=(degrees/100.)*stroke;
  return 1;
}
void* virtual_contract_new(const double* config,double period,int count) {
  return new VirtualContract(config,period,count);
}
void virtual_contract_delete(void* p) {delete static_cast<VirtualContract*>(p);}
void virtual_contract_enable(void* p,double stamp) {
  static_cast<VirtualContract*>(p)->actuation.reset_for_positive_enable(stamp);
}
int virtual_contract_acquire(void* p,const double* q,double stamp) {
  auto& c=*static_cast<VirtualContract*>(p);
  return c.acquisition.observe(std::vector<double>(q,q+6),stamp,false,c.config);
}
void virtual_contract_feedback(void* p,const double* q,double stamp) {
  static_cast<VirtualContract*>(p)->actuation.note_feedback(std::vector<double>(q,q+6),stamp);
}
int virtual_contract_command(void* p,const double* q,double stamp,int motion) {
  auto& a=static_cast<VirtualContract*>(p)->actuation;
  std::string reason;std::vector<double> target(q,q+6);
  if(!a.admit_command(target,stamp,&reason))return 0;
  if(motion)a.note_streamed_target(target,stamp);
  else a.note_committed_reference(target,stamp);
  return 1;
}
int virtual_contract_admit(void* p,const double* q,double stamp) {
  auto& a=static_cast<VirtualContract*>(p)->actuation;
  std::string reason;return a.admit_command(std::vector<double>(q,q+6),stamp,&reason);
}
void virtual_contract_commit(void* p,const double* q,double stamp,int motion) {
  auto& a=static_cast<VirtualContract*>(p)->actuation;
  if(motion)a.note_streamed_target(std::vector<double>(q,q+6),stamp);
  else a.note_committed_reference(std::vector<double>(q,q+6),stamp);
}
const char* virtual_contract_status(void* p,double stamp) {
  auto& c=*static_cast<VirtualContract*>(p);c.actuation.update(stamp);
  c.status=c.actuation.status_text();return c.status.c_str();
}
}
