// MJB-only, private-data observer. The caller runs this in an isolated process.
#include "basis/same_state.cpp"
#include <jsoncpp/json/json.h>
#include <json-c/json.h>
#include <dlfcn.h>
#include <xmmintrin.h>
#include <unistd.h>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cfenv>
#include <iostream>
#include <map>
#include <filesystem>
extern "C" json_object* k06_inspect_compiled_model(const mjModel*);
namespace fs=std::filesystem;
using J=Json::Value;
template<class T> J arr(const T*p,int n){J a(Json::arrayValue);for(int i=0;i<n;i++)a.append(static_cast<double>(p[i]));return a;}
template<class T> J mat(const T*p,int n,int w){J a(Json::arrayValue);for(int i=0;i<n;i++)a.append(arr(p+i*w,w));return a;}
template<class T> void bytes(const fs::path&p,const T*a,size_t n){std::ofstream f(p,std::ios::binary);f.exceptions(std::ios::badbit|std::ios::failbit);f.write(reinterpret_cast<const char*>(a),sizeof(T)*n);}
void save(const fs::path&p,const J&v){Json::StreamWriterBuilder w;w["precision"]=17;std::ofstream f(p);f.exceptions(std::ios::badbit|std::ios::failbit);f<<Json::writeString(w,v)<<"\n";}
std::string fmtptr(const void*p){std::ostringstream s;s<<p;return s.str();}
std::string name(const mjModel*m,int type,int i){const auto*v=mj_id2name(m,type,i);return v?v:"";}
J optvals(const mjModel*m){
 J a;
#define OPT(x) a[#x]=m->opt.x
 OPT(timestep);OPT(integrator);OPT(solver);OPT(iterations);OPT(ls_iterations);OPT(tolerance);OPT(ls_tolerance);OPT(impratio);OPT(jacobian);OPT(cone);OPT(disableflags);OPT(enableflags);
#undef OPT
 a["gravity"]=arr(m->opt.gravity,3);return a;
}
J dynamics(const mjModel*m){
 J a;
#define N(x) a[#x]=m->x
 N(nq);N(nv);N(na);N(nu);N(nbody);N(njnt);N(ngeom);N(nmesh);N(neq);N(nexclude);N(ncam);N(npair);N(nlight);N(nplugin);N(nmocap);N(nuserdata);N(nsensor);N(ntendon);
#undef N
#define V(x,n) a[#x]=arr(m->x,n)
#define M(x,n,w) a[#x]=mat(m->x,n,w)
 int nb=m->nbody,nj=m->njnt,nv=m->nv,nu=m->nu,ng=m->ngeom,ne=m->neq;
 V(body_parentid,nb); V(body_rootid,nb); V(body_sameframe,nb);V(body_weldid,nb);V(body_dofnum,nb);V(body_jntadr,nb);V(body_mass,nb);V(body_gravcomp,nb);
 M(body_pos,nb,3);M(body_quat,nb,4);M(body_ipos,nb,3);M(body_iquat,nb,4);M(body_inertia,nb,3);
 M(jnt_pos,nj,3);M(jnt_axis,nj,3);V(jnt_bodyid,nj);V(qpos0,m->nq);V(dof_armature,nv);V(dof_simplenum,nv);V(dof_damping,nv);V(dof_frictionloss,nv);V(jnt_stiffness,nj);V(jnt_actfrclimited,nj);V(dof_invweight0,nv);
 V(actuator_dyntype,nu);V(actuator_gaintype,nu);V(actuator_biastype,nu);V(actuator_trntype,nu);M(actuator_trnid,nu,2);M(actuator_gainprm,nu,mjNGAIN);M(actuator_biasprm,nu,mjNBIAS);M(actuator_gear,nu,6);V(actuator_ctrllimited,nu);V(actuator_forcelimited,nu);M(actuator_ctrlrange,nu,2);M(actuator_forcerange,nu,2);M(eq_data,ne,mjNEQDATA);M(eq_solref,ne,mjNREF);M(eq_solimp,ne,mjNIMP);V(eq_obj1id,ne);V(eq_obj2id,ne);
 V(geom_dataid,ng);V(geom_bodyid,ng);V(geom_type,ng);V(geom_contype,ng);V(geom_conaffinity,ng);V(geom_group,ng);V(exclude_signature,m->nexclude);
 V(mesh_vertadr,m->nmesh);V(mesh_vertnum,m->nmesh);V(mesh_faceadr,m->nmesh);V(mesh_facenum,m->nmesh);
 M(cam_pos,m->ncam,3);M(cam_quat,m->ncam,4);M(cam_intrinsic,m->ncam,4);
#undef M
#undef V
 a["option"]=optvals(m);a["meaninertia"]=m->stat.meaninertia;
 return a;
}
J fenv_live(){
 J a;a["fegetround"]=std::fegetround();a["mxcsr"]=_mm_getcsr();unsigned short cw;asm volatile("fnstcw %0":"=m"(cw));a["x87_control"]=cw;
 for(auto n:{"sin","cos"}){void*p=dlsym(RTLD_DEFAULT,n);Dl_info info{};if(!p||!dladdr(p,&info))throw std::runtime_error("libm address");
 a[n]["mapped_path"]=info.dli_fname;a[n]["offset"]=Json::UInt64(reinterpret_cast<uintptr_t>(p)-reinterpret_cast<uintptr_t>(info.dli_fbase));}
 return a;
}
int main(int argc,char**argv) try{
 if(argc!=4)throw std::runtime_error("expected MJB, state, output");
 fs::path out=argv[3],mjb=argv[1];if(mjb.extension()!=".mjb"||mjb.filename()!="new_stop_bench.mjb")throw std::runtime_error("MJB identity path");
 J runtime;runtime["pid"]=getpid();runtime["SDK"]=mj_version();runtime["fp"]=fenv_live();runtime["callbacks_absent"]=!(mjcb_control||mjcb_passive||mjcb_act_dyn||mjcb_act_gain||mjcb_act_bias||mjcb_contactfilter||mjcb_sensor||mjcb_time);
 if(mj_version()!=323||!runtime["callbacks_absent"].asBool())throw std::runtime_error("SDK or callbacks");
 {std::ifstream a("/proc/self/maps");std::ofstream f(out/"process.maps");f<<a.rdbuf();}
 std::array<double,108> expected{};std::ifstream state(argv[2],std::ios::binary|std::ios::ate);if(state.tellg()!=864)throw std::runtime_error("state size");
 state.seekg(0);state.read(reinterpret_cast<char*>(expected.data()),864);if(!state)throw std::runtime_error("state read");
 std::unique_ptr<mjModel,void(*)(mjModel*)> model(mj_loadModel(argv[1],nullptr),mj_deleteModel);auto m=model.get();if(!m||m->nplugin||mj_stateSize(m,mjSTATE_INTEGRATION)!=108)throw std::runtime_error("unrecognized model/state");
 auto raw=dynamics(m);raw["fpu"]=runtime["fp"];
 json_object*fields=k06_inspect_compiled_model(m);if(!fields)throw std::runtime_error("field extractor");
 std::ofstream(out/"compiled_fields.json")<<json_object_to_json_string_ext(fields,JSON_C_TO_STRING_PLAIN)<<"\n";json_object_put(fields);
 J doc;
 for(int i=0;i<m->nbody;i++){auto nm=name(m,mjOBJ_BODY,i);doc["body_names"].append(nm);if(i){J b;b["name"]=nm;b["parent"]=name(m,mjOBJ_BODY,m->body_parentid[i]);b["pos"]=arr(m->body_pos+3*i,3);b["quat"]=arr(m->body_quat+4*i,4);doc["body_frames"].append(b);}}
 if(m->ncam!=1)throw std::runtime_error("camera count");
 J&cam=doc["fixed_camera"];cam["name"]=name(m,mjOBJ_CAMERA,0);cam["mode"]=m->cam_mode[0];cam["body"]=name(m,mjOBJ_BODY,m->cam_bodyid[0]);cam["resolution"]=arr(m->cam_resolution,2);cam["pos"]=arr(m->cam_pos,3);cam["quat"]=arr(m->cam_quat,4);
 for(int i=0;i<m->nexclude;i++){int sig=m->exclude_signature[i];J pair(Json::arrayValue);pair.append(name(m,mjOBJ_BODY,sig>>16));pair.append(name(m,mjOBJ_BODY,sig&65535));doc["excluded_bodies"].append(pair);}
 save(out/"structure_frames.json",doc);
 for(int i=0;i<m->nmesh;i++){auto nm=name(m,mjOBJ_MESH,i);if(nm.find('/')!=std::string::npos)throw std::runtime_error("mesh name");
 bytes(out/("mesh_v_"+nm+".bin"),m->mesh_vert+3*m->mesh_vertadr[i],3*m->mesh_vertnum[i]);bytes(out/("mesh_f_"+nm+".bin"),m->mesh_face+3*m->mesh_faceadr[i],3*m->mesh_facenum[i]);}
 std::unique_ptr<mjData,void(*)(mjData*)> main_data(mj_makeData(m),mj_deleteData),eval_data(mj_makeData(m),mj_deleteData);
 mjData*d=main_data.get(),*q=eval_data.get();if(!d||!q)throw std::runtime_error("data allocation");
 runtime["model_object"]=fmtptr(m);runtime["data_object"]=fmtptr(d);runtime["evaluation_object"]=fmtptr(q);
 mj_setState(m,d,expected.data(),mjSTATE_INTEGRATION);
 std::array<double,108>a{},b{};mj_getState(m,d,a.data(),mjSTATE_INTEGRATION);bytes(out/"restored.bin",a.data(),108);
 if(std::memcmp(a.data(),expected.data(),864))throw std::runtime_error("restore mismatch");
 mj_copyData(q,m,d);mj_forward(m,q);mj_getState(m,q,b.data(),mjSTATE_INTEGRATION);bytes(out/"evaluation_after_forward.bin",b.data(),108);
 raw["eval"]["qacc"]=arr(q->qacc,m->nv);raw["eval"]["efc_diagApprox"]=arr(q->efc_diagApprox,q->nefc);raw["eval"]["efc_type"]=arr(q->efc_type,q->nefc);raw["eval"]["efc_id"]=arr(q->efc_id,q->nefc);
 raw["eval"]["eq_active"]=arr(q->eq_active,m->neq);raw["eval"]["efc_R"]=arr(q->efc_R,q->nefc);raw["eval"]["nefc"]=q->nefc;raw["eval"]["ncon"]=q->ncon;raw["eval"]["qM"]=arr(q->qM,m->nM);std::vector<double>M(m->nv*m->nv);mj_fullM(m,M.data(),q->qM);raw["eval"]["fullM"]=mat(M.data(),m->nv,m->nv);
 raw["eval"]["time"]=q->time;raw["eval"]["geom_xpos"]=mat(q->geom_xpos,m->ngeom,3);raw["eval"]["geom_xmat"]=mat(q->geom_xmat,m->ngeom,9);
 double peak=0;for(int k=0;k<8;k++)peak=std::max(peak,std::abs(q->qacc[k]));if(!(peak<1e-8)||q->ncon!=0||q->nefc!=1||!q->eq_active[0]||q->time!=0)throw std::runtime_error("equilibrium/constraint mismatch");
 save(out/"raw_model.json",raw);
 auto result=bench06k::observe(*m,*d,expected);
 bytes(out/"state_before.bin",result.before.data(),108);bytes(out/"state_after.bin",result.after.data(),108);
 std::ofstream f(out/"fcl_native.csv");f<<"i,j,collision,clearance_m\n"<<std::setprecision(17);for(const auto&p:result.pairs)f<<p.i<<","<<p.j<<","<<int(p.collision)<<","<<p.clearance_m<<"\n";
 runtime["all_clear"]=result.all_clear;runtime["actual_time_after"]=d->time;runtime["actual_qpos"]=arr(d->qpos,8);runtime["actual_qvel"]=arr(d->qvel,8);runtime["restored_ctrl"]=arr(d->ctrl,8);runtime["mj_state_spec"]=int(mjSTATE_INTEGRATION);
 save(out/"native_runtime.json",runtime);return result.all_clear?0:7;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 2;}
