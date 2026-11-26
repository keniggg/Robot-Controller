// Single-process, single-primary-state bench. The default binary has no mj_step import.
#include "common.hpp"
#include "edge_lock.hpp"
#include "receipt.hpp"
#include "cpu.hpp"
#include "release.hpp"
#include "generated_pins.hpp"
#include <mujoco/mujoco.h>
#include <cfenv>
#include <cfloat>
#include <limits>
#include <xmmintrin.h>
#include <dlfcn.h>
#include <signal.h>
#include <sys/prctl.h>
#include <algorithm>

static_assert(sizeof(mjtNum)==8 && std::numeric_limits<mjtNum>::is_iec559 &&
              std::numeric_limits<mjtNum>::digits==53 && FLT_EVAL_METHOD==0);
namespace {
std::mutex transaction_mutex;
bool ever_opened=false,permanent_fault=false;
OneEdgeLock edge;
enum class EntryRace {open, stopped, entered};
std::atomic<EntryRace> entry_race{EntryRace::open};
void request_stop() noexcept {
    EntryRace initial=EntryRace::open;
    entry_race.compare_exchange_strong(initial,EntryRace::stopped);
}

Prepared locked;
Times times;
pid_t owner_pid=0,owner_tid=0,owner_parent=0;
std::array<char,256> last_error{};
using ModelPtr=std::unique_ptr<mjModel,decltype(&mj_deleteModel)>;
using DataPtr=std::unique_ptr<mjData,decltype(&mj_deleteData)>;
struct Master {
    ModelPtr model{nullptr,mj_deleteModel};DataPtr data{nullptr,mj_deleteData};
    std::unique_ptr<Geometry> geometry;State108 fcl_input{};
    bool positive_pre_fcl=false;std::array<int,17> geom_ids;
};
std::unique_ptr<Master> primary;
bool callbacks_empty(){
    return !mjcb_control && !mjcb_passive && !mjcb_act_dyn && !mjcb_act_gain && !mjcb_act_bias &&
        !mjcb_contactfilter && !mjcb_sensor && !mjcb_time;
}
void check_owner(){
    require(primary && getpid()==owner_pid && current_thread()==owner_tid &&
            getppid()==owner_parent && !permanent_fault && callbacks_empty(),"PRIVATE_OWNER_OR_PARENT");
}
template<class F> int guarded(F call) noexcept {
    std::lock_guard<std::mutex> lock(transaction_mutex);
    try {call();return 1;}
    catch(const std::exception& e){
        std::snprintf(last_error.data(),last_error.size(),"%s",e.what());
        permanent_fault=true;edge.stop();return 0;
    } catch(...) {permanent_fault=true;edge.stop();return 0;}
}
void fp(int* stats){
    verify_cpu();
    require(mj_version()==323 && mjVERSION_HEADER==323 && fegetround()==FE_TONEAREST,"FP_ABI");
    const unsigned mxcsr=_mm_getcsr();
    require((mxcsr & ((3u<<13)|(1u<<15)|(1u<<6)))==0,"MXCSR");
    Dl_info mj{},sn{},cs{};
    require(dladdr(reinterpret_cast<void*>(&mj_version),&mj)&&mj.dli_fbase&&mj.dli_fname,"ACTUAL_MUJOCO");
    pinned(mj.dli_fname,pins::mujoco_sha);
    auto base=reinterpret_cast<uintptr_t>(mj.dli_fbase);
    void* sin_ptr=nullptr;void* cos_ptr=nullptr;
    std::memcpy(&sin_ptr,reinterpret_cast<void*>(base+0x405d90),sizeof(sin_ptr));
    std::memcpy(&cos_ptr,reinterpret_cast<void*>(base+0x405d88),sizeof(cos_ptr));
    require(dladdr(sin_ptr,&sn)&&sn.dli_fbase&&sn.dli_fname&&dladdr(cos_ptr,&cs)&&cs.dli_fbase==sn.dli_fbase,"LIBM_BINDING");
    pinned(sn.dli_fname,pins::libm_sha);
    auto sin_offset=reinterpret_cast<uintptr_t>(sin_ptr)-reinterpret_cast<uintptr_t>(sn.dli_fbase);
    auto cos_offset=reinterpret_cast<uintptr_t>(cos_ptr)-reinterpret_cast<uintptr_t>(cs.dli_fbase);
    require(sin_offset==554336 && cos_offset==556432,"TRIG_KERNEL");
    stats[0]=mj_version();stats[1]=sizeof(mjtNum);stats[2]=std::numeric_limits<mjtNum>::digits;
    stats[3]=fegetround();stats[4]=mxcsr;stats[5]=static_cast<int>(sin_offset);stats[6]=static_cast<int>(cos_offset);
}
void state(State108& s){
    mj_getState(primary->model.get(),primary->data.get(),s.data(),mjSTATE_INTEGRATION);
    require(std::all_of(s.begin(),s.end(),[](double x){return std::isfinite(x);}),"STATE_NONFINITE");
}
bool eq(const State108& a,const State108& b){return !std::memcmp(a.data(),b.data(),sizeof a);}
bool row0(){return !std::memcmp(primary->data->ctrl,pins::row0.data(),8*sizeof(double));}
struct Vfs { mjVFS v; Vfs(){mj_defaultVFS(&v);} ~Vfs(){mj_deleteVFS(&v);} };
void add(Vfs& v,const char* name,const Bytes& b){
    require(b.size()<static_cast<size_t>(std::numeric_limits<int>::max())&&
            mj_addBufferVFS(&v.v,name,b.data(),static_cast<int>(b.size()))==0,"MODEL_VFS");
}
void restore(const double* source){
    require(!ever_opened && !permanent_fault,"ONE_RESTORE_PER_PROCESS");ever_opened=true;
    require(hex_sha(source,sizeof(State108))==pins::state_sha && callbacks_empty(),"INITIAL_STATE_OR_CALLBACK");
    owner_pid=getpid();owner_tid=current_thread();owner_parent=getppid();
    require(owner_parent>1 && prctl(PR_SET_PDEATHSIG,SIGKILL)==0 && getppid()==owner_parent,"PARENT_WATCH");
    int stats[7];fp(stats);
    auto s=std::make_unique<Master>();Vfs v;
    // Loading XML calls an internal validation integration. Only deserialize byte-verified archived MJB.
    pinned(pins::model_path,pins::model_sha);
    for(const auto& asset:pins::assets)
        pinned(std::filesystem::path(pins::model_path).parent_path()/"assets"/asset.name,asset.sha);
    const auto model_file=std::filesystem::path(pins::bundle_root)/"inputs"/"frozen_stop_bench.mjb";
    require(std::filesystem::is_regular_file(model_file),"FROZEN_MJB_MISSING");
    const auto bytes=pinned(model_file,pins::mjb_sha);
    add(v,"bench.mjb",bytes);
    s->model.reset(mj_loadModel("bench.mjb",&v.v));
    require(bool(s->model),"MJB_DESERIALIZATION");
    const int binary_size=mj_sizeModel(s->model.get());
    require(binary_size>0 && size_t(binary_size)==bytes.size(),"MJB_SERIALIZED_SIZE");
    std::vector<char> serialized(binary_size);
    mj_saveModel(s->model.get(),nullptr,serialized.data(),binary_size);
    require(hex_sha(serialized.data(),serialized.size())==pins::mjb_sha,"MJB_ROUNDTRIP_IDENTITY");
    const auto* m=s->model.get();
    require(m->nq==8&&m->nv==8&&m->nu==8&&m->na==0&&m->nbody==11&&m->neq==1&&m->nplugin==0&&m->opt.timestep==0.002&&
            mj_stateSize(m,mjSTATE_INTEGRATION)==108,"MODEL_LAYOUT");
    require(mj_name2id(m,mjOBJ_EQUALITY,"A_urdf_finger_mimic")==0,"EQUALITY_ID");
    s->data.reset(mj_makeData(m));require(bool(s->data),"ALLOC_PRIMARY");
    mj_setState(m,s->data.get(),source,mjSTATE_INTEGRATION);
    size_t ng=0;
    for(int i=0;i<m->ngeom;++i){
        if(!m->geom_contype[i]&&!m->geom_conaffinity[i])continue;
        require(ng<s->geom_ids.size(),"GEOM_COUNT");
        const char* id=m->geom_type[i]==mjGEOM_MESH ? mj_id2name(m,mjOBJ_MESH,m->geom_dataid[i]) : mj_id2name(m,mjOBJ_GEOM,i);
        require(id && pins::geometry_names[ng]==std::string(id),"GEOM_ID_ORDER");
        s->geom_ids[ng++]=i;
    }
    require(ng==17,"GEOM_INCOMPLETE");s->geometry=std::make_unique<Geometry>(pinned(pins::shape_path,pins::shape_hash));
    primary=std::move(s);State108 stored{};state(stored);
    require(!std::memcmp(stored.data(),source,sizeof stored)&&row0()&&primary->data->time==0,"RESTORE_VERIFY");
}
void distances(PairResult* out){
    check_owner();State108 before{},after{};state(before);
    const auto* m=primary->model.get();auto* d=primary->data.get();
    mj_kinematics(m,d); // Frozen source lines 164-169 compute all geom transforms from qpos.
    std::array<Transform,17> tf{};
    for(size_t i=0;i<tf.size();++i){
        auto g=primary->geom_ids[i];
        std::memcpy(tf[i].r,d->geom_xmat+9*g,sizeof tf[i].r);
        std::memcpy(tf[i].p,d->geom_xpos+3*g,sizeof tf[i].p);
    }
    primary->geometry->query(tf,out);state(after);
    require(eq(before,after),"FCL_CHANGED_108_BITS");
    bool clear=std::all_of(out,out+85,[](const auto& p){return !p.collision && p.distance>0 && std::isfinite(p.distance);});
    if(edge.entries()==0){
        for(size_t i=0;i<85;++i) clear&=!std::memcmp(&out[i].distance,&pins::pre_fcl_m[i],sizeof(double));
        primary->positive_pre_fcl=clear;primary->fcl_input=before;
    }
}

std::string verify_primary(const std::string& pre,const std::string& fcl){
    check_owner();
    require(!edge.latched() && !edge.entries() && !edge.returns() && entry_race.load()==EntryRace::open,"NO_REENTRY_OR_STOP");
    State108 now{};state(now);
    require(primary->positive_pre_fcl && eq(now,primary->fcl_input) && row0() &&
            primary->data->time==0 && primary->model->opt.timestep==0.002,"PRIMARY_MEMBERSHIP");
    const auto state_sha=hex_sha(now.data(),sizeof now);
    require(state_sha==pre && state_sha==pins::state_sha,"PRIMARY_BITS");
    // FCL on the same private MjData compares the complete ordered vector against frozen binary64s.
    require(fcl==hex_sha(pins::pre_fcl_m.data(),85*sizeof(double)),"ROSTER_DISTANCES");
    return state_sha;
}
void commit(const Bytes& claims,const Bytes& signature,const Bytes& ticket,const Bytes& pre,
            int fd,const Bytes& prepared_hash,const Bytes& fcl){

    require(release06h::native_budget==1,"CURRENT_NATIVE_BUDGET_ZERO");
    require(!locked.sha.empty() && prepared_hash==locked.sha && locked.ticket==ticket &&
            locked.state==pre && locked.fcl==fcl,"PREPARED_BINDINGS");
    verify_primary(pre,fcl);
    // Sole owner; same mutex across the second parent exchange, FCL validation, durable spending and entry.
    final_ack(locked,fd,owner_parent,times);
    int stats[7];fp(stats);
    std::array<PairResult,85> actual{};
    distances(actual.data());
    verify_primary(pre,fcl);
    consume_native_edge(claims,signature,locked,times);  // irreversible marker fsync before final clocks
    final_peer(fd,owner_parent);
    verify_primary(pre,fcl);
    require(fegetround()==FE_TONEAREST && !(_mm_getcsr() & 0xe040u),"FINAL_FLOAT");
    // No filesystem work, socket reads, model updates or callbacks after these final clock samples.
    times.final_gate_ns=nanoseconds(CLOCK_MONOTONIC);
    require(times.final_gate_ns<locked.deadline_ns,"FINAL_MONOTONIC_DEADLINE");
    primary->positive_pre_fcl=false;
    times.final_utc_ns=nanoseconds(CLOCK_REALTIME);
    const auto entry=nanoseconds(CLOCK_MONOTONIC);
    require(times.final_utc_ns<locked.expires_ns && entry<locked.deadline_ns,"ENTRY_EXPIRED");
    EntryRace expected=EntryRace::open;
    require(entry_race.compare_exchange_strong(expected,EntryRace::entered),"STOP_PREEMPTED_ENTRY");
    edge.invoke(release06h::native_budget,[entry]{
        times.step_enter_ns=entry;
        mj_step(primary->model.get(),primary->data.get());
        times.step_return_ns=nanoseconds(CLOCK_MONOTONIC);
    });
    edge.stop();
    times.stop_latched_ns=nanoseconds(CLOCK_MONOTONIC);
    require(getppid()==owner_parent && primary->data->time==0.002&&row0(),"POST_CLOCK_OR_REF");
    require(primary->data->ncon==0 && primary->data->nefc==1 && primary->data->eq_active[0],"SOURCE_EDGE_SOLVER_ASSUMPTIONS");
    for(int i=0;i<mjNWARNING;++i) require(primary->data->warning[i].number==0,"NATIVE_SOLVER_WARNING");
}
}
#define API extern "C" __attribute__((visibility("default")))
API const char* ng_error(){return last_error.data();}
API int ng_restore(const double* initial){return guarded([&]{require(initial,"NULL_STATE");restore(initial);});}
API int ng_read(double* out){
    return guarded([&]{check_owner();require(out,"NULL_STATE");State108 s;state(s);std::memcpy(out,s.data(),sizeof s);});
}
API int ng_distances(PairResult* out){return guarded([&]{require(out,"NULL_RESULTS");distances(out);});}
API int ng_environment(int* out){return guarded([&]{check_owner();require(out,"NULL_ENV");fp(out);});}
API unsigned ng_budget(){return release06h::native_budget;}
API int ng_bind_prepared(const char* json,size_t size){
    return guarded([&]{
        check_owner();require(locked.sha.empty() && json && size>0 && size<65536,"PREPARED_ONCE");
        auto record=parse_prepared(Bytes(json,size),owner_parent);
        verify_primary(record.state,record.fcl);
        require(nanoseconds(CLOCK_MONOTONIC)<record.deadline_ns,"PREPARED_LATE");
        locked=std::move(record);times.prepared_ns=locked.prepared_ns;
    });
}
API int ng_commit(const char* claims,size_t size,const char* sig,const char* ticket,const char* pre,
                  int fd,const char* prepared_hash,const char* fcl){
    return guarded([&]{
        require(claims&&size>0&&size<65536&&sig&&ticket&&pre&&prepared_hash&&fcl,"NULL_TICKET");
        commit(Bytes(claims,size),sig,ticket,pre,fd,prepared_hash,fcl);
    });
}
API int ng_times(int64_t* out){
    std::lock_guard<std::mutex> lock(transaction_mutex);
    if(!out||!primary||getpid()!=owner_pid||current_thread()!=owner_tid)return 0;
    const int64_t v[]={times.prepared_ns,times.parent_ack_ns,times.ticket_verified_ns,times.budget_reserved_ns,
       times.final_gate_ns,times.step_enter_ns,times.step_return_ns,times.stop_latched_ns,times.final_utc_ns};
    std::copy(v,v+9,out);return 1;
}
API int ng_stop(){request_stop();return guarded([]{check_owner();edge.stop();primary->positive_pre_fcl=false;});}
API int ng_status(int* a){
    return guarded([&]{check_owner();require(a,"NULL_STATUS");a[0]=edge.entries();a[1]=edge.returns();a[2]=edge.latched();a[3]=0;});
}
// Read-only postmortem evidence. Outside the admission guard so an earlier failure cannot erase its diagnostics.
API int ng_diagnostics(double* out,int* info,int* warnings){
    std::lock_guard<std::mutex> lock(transaction_mutex);
    if(!primary||getpid()!=owner_pid||current_thread()!=owner_tid||!out||!info||!warnings)return 0;
    const auto* m=primary->model.get();const auto* d=primary->data.get();
    mj_getState(m,d,out,mjSTATE_INTEGRATION);
    info[0]=m->nbody;info[1]=d->ncon;info[2]=d->nefc;info[3]=m->neq;info[4]=d->eq_active[0];
    info[5]=edge.entries();info[6]=edge.returns();info[7]=edge.latched();info[8]=permanent_fault;info[9]=mjNWARNING;
    static_assert(mjNWARNING<=16);
    for(int i=0;i<mjNWARNING;++i){warnings[2*i]=d->warning[i].number;warnings[2*i+1]=d->warning[i].lastinfo;}
    return 1;
}
API void ng_close(){
    request_stop();
    std::lock_guard<std::mutex> lock(transaction_mutex);
    edge.stop();primary.reset(); // ever_opened remains set for the process lifetime.
}
