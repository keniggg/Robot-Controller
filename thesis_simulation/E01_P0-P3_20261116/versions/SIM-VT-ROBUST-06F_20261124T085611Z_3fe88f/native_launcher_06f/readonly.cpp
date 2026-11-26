// Process-private MuJoCo 3.2.3 readback. The exported API has no integration or actuator operation.
#include <mujoco/mujoco.h>
#include <cfenv>
#include <cmath>
#include <cfloat>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <xmmintrin.h>
struct State {
  mjModel* model=nullptr;
  mjData* data=nullptr;
  mjData* evaluation=nullptr;
  ~State() { if(evaluation) mj_deleteData(evaluation); if(data) mj_deleteData(data); if(model) mj_deleteModel(model); }
};
static_assert(sizeof(mjtNum)==8 && std::numeric_limits<mjtNum>::is_iec559 && FLT_EVAL_METHOD==0);
#define PUBLIC extern "C" __attribute__((visibility("default")))
PUBLIC int r06f_abi(int* out) {
  out[0]=mj_version(); out[1]=mjVERSION_HEADER; out[2]=sizeof(mjtNum); out[3]=sizeof(void*);
  out[4]=std::fegetround(); out[5]=FE_TONEAREST; out[6]=_mm_getcsr();
  return out[0]==323 && out[1]==323 && out[4]==FE_TONEAREST && !(out[6] & ((1<<15)|(1<<6)|(3<<13)));
}
PUBLIC void* r06f_open(const char* xml,const double* source,unsigned int count,double* saved,double* post,double* evaluation_state,double* channels,int* stats) {
  int abi[7];
  if(!r06f_abi(abi)||count!=108||mjcb_control||mjcb_passive||mjcb_act_dyn||mjcb_act_gain||mjcb_act_bias||mjcb_contactfilter||mjcb_sensor)return nullptr;
  for(unsigned int i=0;i<count;i++)if(!std::isfinite(source[i]))return nullptr;
  auto s=std::make_unique<State>();
  char err[2048]={};
  s->model=mj_loadXML(xml,nullptr,err,sizeof(err)); if(!s->model)return nullptr;
  auto* m=s->model;
  if(m->nq!=8||m->nv!=8||m->nu!=8||m->nplugin!=0||m->opt.timestep!=0.002||mj_stateSize(m,mjSTATE_INTEGRATION)!=108)return nullptr;
  s->data=mj_makeData(m); if(!s->data)return nullptr; auto* d=s->data;
  mj_setState(m,d,source,mjSTATE_INTEGRATION);
  mj_getState(m,d,saved,mjSTATE_INTEGRATION);
  if(std::memcmp(source,saved,count*sizeof(double))!=0)return nullptr;
  std::memcpy(channels,d->qpos,64);std::memcpy(channels+8,d->qvel,64);
  std::memcpy(channels+16,d->ctrl,64);std::memcpy(channels+24,d->qacc_warmstart,64);
  const double original_time=d->time;
  s->evaluation=mj_makeData(m); if(!s->evaluation)return nullptr;
  mj_copyData(s->evaluation,m,d);
  mj_forward(m,s->evaluation);
  mj_getState(m,s->evaluation,evaluation_state,mjSTATE_INTEGRATION);
  const int ws=mj_stateSize(m,mjSTATE_TIME | mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT);
  for(unsigned int i=0;i<count;++i) {
    if(!std::isfinite(evaluation_state[i]))return nullptr;
    if((int(i)<ws || int(i)>=ws+m->nv) && std::memcmp(source+i,evaluation_state+i,8)!=0)return nullptr;
  }
  mj_getState(m,d,post,mjSTATE_INTEGRATION);
  if(d->time!=original_time || std::memcmp(source,post,count*sizeof(double))!=0)return nullptr;
  stats[0]=m->ngeom;stats[1]=s->evaluation->ncon;stats[2]=s->evaluation->nefc;stats[3]=mjSTATE_INTEGRATION;
  return s.release();
}
PUBLIC int r06f_tf(void* handle,int geom,double* result) {
  auto* s=static_cast<State*>(handle);
  if(!s||geom<0||geom>=s->model->ngeom)return -1;
  int active=s->model->geom_contype[geom]||s->model->geom_conaffinity[geom];
  if(!active)return 0;
  std::memcpy(result,s->evaluation->geom_xmat+9*geom,72);std::memcpy(result+9,s->evaluation->geom_xpos+3*geom,24);return 1;
}
PUBLIC int r06f_feedback(void* handle,double* v) {
  auto* s=static_cast<State*>(handle);if(!s)return 0;
  auto* d=s->data;v[0]=d->time;std::memcpy(v+1,d->qpos,64);std::memcpy(v+9,d->qvel,64);std::memcpy(v+17,d->ctrl,64);return 1;
}
PUBLIC void r06f_close(void* handle) {delete static_cast<State*>(handle);}
