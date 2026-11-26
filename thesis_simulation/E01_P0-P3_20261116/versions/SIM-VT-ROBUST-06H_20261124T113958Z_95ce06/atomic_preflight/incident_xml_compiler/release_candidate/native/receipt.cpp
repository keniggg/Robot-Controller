#include "receipt.hpp"
#include "release.hpp"
#include "generated_pins.hpp"
#include <json-c/json.h>
#include <openssl/evp.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sstream>
#include <algorithm>
#include <memory>
#include <cctype>
#include <dlfcn.h>
namespace {
namespace fs=std::filesystem;
constexpr int dflags=O_DIRECTORY|O_NOFOLLOW|O_RDONLY|O_CLOEXEC;
constexpr char candidate_key_sha[]="2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08";
constexpr char test_witness_sha[]="d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6";
struct FD{
    int v;
    explicit FD(int n):v(n){require(n>=0,"PROVISION_OR_LEDGER_OPEN");}
    ~FD(){close(v);}
    FD(const FD&)=delete;
};
using JSON=std::unique_ptr<json_object,decltype(&json_object_put)>;
JSON decode(const Bytes& b){
    require(b.find('\0')==Bytes::npos,"JSON_NUL");
    std::unique_ptr<json_tokener,decltype(&json_tokener_free)> t(json_tokener_new(),json_tokener_free);
    require(bool(t),"JSON_TOKENER");
    json_tokener_set_flags(t.get(),JSON_TOKENER_STRICT);
    auto p=json_tokener_parse_ex(t.get(),b.c_str(),int(b.size()));
    JSON j(p,json_object_put);
    require(p && json_tokener_get_error(t.get())==json_tokener_success && json_object_is_type(p,json_type_object),"JSON_OBJECT");
    for(size_t k=t->char_offset;k<b.size();++k) require(bool(isspace(static_cast<unsigned char>(b[k]))),"JSON_TRAILING");
    return j;
}
json_object* field(json_object* obj,const char* k,json_type t){
    json_object* r=nullptr;
    require(json_object_object_get_ex(obj,k,&r) && json_object_is_type(r,t),"FIELD_SCHEMA");
    return r;
}
Bytes str(json_object* o,const char* k){return json_object_get_string(field(o,k,json_type_string));}
int64_t integral(json_object* o,const char* k){return json_object_get_int64(field(o,k,json_type_int));}
bool flag(json_object* o,const char* k){return json_object_get_boolean(field(o,k,json_type_boolean));}
Bytes fd_read(int at,const char* name,bool secure=false){
    FD fd(openat(at,name,O_RDONLY|O_CLOEXEC|O_NOFOLLOW));
    struct stat st{};
    require(fstat(fd.v,&st)==0 && S_ISREG(st.st_mode) && st.st_size>0 && st.st_size<65536,"RECORD_SIZE");
    if(secure) require(st.st_uid==0 && !(st.st_mode&0022),"EXTERNAL_AUTHORITY_FILE_OWNER");
    Bytes raw(size_t(st.st_size),'\0');
    for(size_t pos=0;pos<raw.size();){
        ssize_t n=read(fd.v,&raw[pos],raw.size()-pos);
        require(n>0,"RECORD_READ");pos+=size_t(n);
    }
    return raw;
}
Bytes strip_lf(Bytes x){if(!x.empty() && x.back()=='\n')x.pop_back();return x;}
Bytes hex(const Bytes& s,size_t count){
    require(s.size()==count*2,"HEX_LENGTH");
    Bytes out;out.reserve(count);
    const auto val=[](char c)->int{
        if(c>='0'&&c<='9')return c-'0';
        if(c>='a'&&c<='f')return c-'a'+10;
        throw std::runtime_error("NONCANONICAL_HEX");
    };
    for(size_t i=0;i<s.size();i+=2)out+=static_cast<char>((val(s[i])<<4)|val(s[i+1]));
    return out;
}
void verify_sig(const Bytes& key,const Bytes& bytes,const Bytes& hexsig){
    require(key.size()==32,"ED25519_KEY_SIZE");auto sig=hex(hexsig,64);
    std::unique_ptr<EVP_PKEY,decltype(&EVP_PKEY_free)> pk(EVP_PKEY_new_raw_public_key(EVP_PKEY_ED25519,nullptr,
          reinterpret_cast<const unsigned char*>(key.data()),key.size()),EVP_PKEY_free);
    std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
    require(pk&&ctx&&EVP_DigestVerifyInit(ctx.get(),nullptr,nullptr,nullptr,pk.get())==1 && EVP_DigestVerify(ctx.get(),
        reinterpret_cast<const unsigned char*>(sig.data()),sig.size(),reinterpret_cast<const unsigned char*>(bytes.data()),bytes.size())==1,"ED25519_VERIFY");
}
Bytes prod_key(int dir,const Bytes& stem){
    const auto key=fd_read(dir,(stem+".pub").c_str(),true);
    const auto pin=strip_lf(fd_read(dir,(stem+".sha256").c_str(),true));
    require(key.size()==32 && digest(key)==pin && pin!=candidate_key_sha && pin!=test_witness_sha,"AUTHORITY_KEY_DOMAIN");
    return key;
}
Bytes compact(json_object* j){return json_object_to_json_string_ext(j,JSON_C_TO_STRING_PLAIN|JSON_C_TO_STRING_NOSLASHESCAPE);}
void identities(json_object* ids){
    require(json_object_object_length(ids)==pins::identities.size(),"IDENTITIES_COUNT");
    for(const auto& item:pins::identities)require(str(ids,item.name)==item.sha,"FROZEN_IDENTITY");
}
void verify_bundle(const Bytes& expected){
    const auto root=fs::canonical(pins::bundle_root);
    const auto b=pinned(root/"release_candidate/RELEASE_CANDIDATE_MANIFEST.json",expected.c_str());
    auto m=decode(b);
    require(str(m.get(),"schema")=="SIM-VT-ROBUST-06H/release-manifest/v1","MANIFEST_SCHEMA");
    identities(field(m.get(),"identities",json_type_object));
    const auto pk=pinned(root/"trust_anchor/release_candidate.pub",candidate_key_sha);
    auto signature=decode(file_bytes(root/"trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json"));
    auto* claim=field(signature.get(),"claim",json_type_object);
    require(json_object_object_length(claim)==3 && str(claim,"domain")=="SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1" &&
      str(claim,"purpose")=="RELEASE_EVIDENCE_ONLY" && str(claim,"manifest_sha256")==expected,"RELEASE_SIGNING_SCOPE");
    verify_sig(pk,"{\"domain\":\"SIM-VT-ROBUST-06H/RELEASE_CANDIDATE/v1\",\"manifest_sha256\":\""+expected+
              "\",\"purpose\":\"RELEASE_EVIDENCE_ONLY\"}",str(signature.get(),"signature_hex"));
    auto* members=field(m.get(),"members",json_type_object);
    for(const auto* required:{"release_candidate/native/native.cpp","one_shot_build/native_one.so","zero_budget_build/native_zero.so",
        "one_shot_build/build_receipt.json","trust_anchor/release_candidate.pub","inputs/freeze.json","inputs/initial.bin"}){
        field(members,required,json_type_string);
    }
    Dl_info info{};require(dladdr(reinterpret_cast<void*>(&verify_bundle),&info) && info.dli_fname,"LIBRARY_ID");
    const auto loaded=fs::canonical(info.dli_fname);
    require(loaded==root/"one_shot_build/native_one.so","WRONG_LOADED_ELF");
    json_object_object_foreach(members,name,item){
        fs::path rel(name);
        require(!rel.empty() && !rel.is_absolute() && rel.lexically_normal()==rel && *rel.begin()!=".." &&
                fs::canonical(root/rel)==root/rel && json_object_is_type(item,json_type_string),"MANIFEST_MEMBER_ID");
        pinned(root/rel,json_object_get_string(item));
    }
    auto* dependencies=field(m.get(),"dependencies",json_type_object);
    require(json_object_object_length(dependencies)>0,"DEPENDENCY_LIST");
    json_object_object_foreach(dependencies,path,hash){
        require(fs::path(path).is_absolute() && json_object_is_type(hash,json_type_string),"DEPENDENCY_SCHEMA");
        pinned(path,json_object_get_string(hash));
    }
}
int64_t start_ticks(){
    auto raw=file_bytes("/proc/self/stat");auto end=raw.rfind(')');
    require(end!=Bytes::npos,"PROCESS_START_TICKS");
    std::istringstream s(raw.substr(end+1));Bytes v;
    for(int k=3;k<=22;++k)require(bool(s>>v),"PROCESS_STAT_FIELD");
    return std::stoll(v);
}
void witness(int dir,const Bytes& key,const Prepared& p,const Bytes& bundle,const Bytes& boot){
    auto e=decode(fd_read(dir,"WITNESS_RESERVED.json"));
    auto* c=field(e.get(),"claim",json_type_object);
    require(json_object_object_length(c)==13 && str(c,"domain")==release06h::witness_domain &&
        str(c,"trial_id")==p.trial && str(c,"nonce")==p.nonce && str(c,"ticket_sha256")==p.ticket &&
        str(c,"freeze_sha256")==release06h::freeze_sha && str(c,"state_sha256")==p.state &&
        str(c,"release_manifest_sha256")==bundle && str(c,"edge_id")=="SIM-VT-ROBUST-06H/FIRST_2MS" &&
        str(c,"boot_id")==boot && integral(c,"parent_pid")==getppid() && integral(c,"worker_pid")==getpid() &&
        integral(c,"reservation_seq")>0 && str(c,"status")=="PERMANENTLY_RESERVED","WITNESS_RESERVATION_BINDING");
    // The signer emits canonical sorted field order. Other serializations fail closed.
    verify_sig(key,compact(c),str(e.get(),"signature_hex"));
}
}
Prepared parse_prepared(const Bytes& bytes,pid_t parent){
    auto j=decode(bytes);auto* p=j.get();Prepared out{};
    require(str(p,"type")=="PREPARED" && str(p,"protocol")=="06H-v1" &&
            integral(p,"child_pid")==getpid() && integral(p,"parent_pid")==parent && integral(p,"budget")==1,"PREPARED_ID");
    out.prepared_ns=integral(p,"prepared_ns");out.deadline_ns=integral(p,"deadline_mono_ns");
    out.expires_ns=integral(p,"expires_at_ns");
    const auto now=nanoseconds(CLOCK_MONOTONIC);
    require(out.prepared_ns>0 && out.prepared_ns<=now && out.deadline_ns>now &&
        out.deadline_ns-out.prepared_ns==release06h::handshake_ns && nanoseconds(CLOCK_REALTIME)<out.expires_ns,"PREPARED_CLOCKS");
    out.trial=str(p,"trial_id");out.nonce=str(p,"nonce");out.ticket=str(p,"ticket_sha256");
    out.state=str(p,"state_sha256");out.fcl=str(p,"fcl_sha256");out.sha=digest(bytes);
    require(!out.trial.empty()&&out.trial.size()<=96 && std::isalnum(static_cast<unsigned char>(out.trial.front())) &&
        std::all_of(out.trial.begin(),out.trial.end(),[](unsigned char c){return std::isalnum(c)||c=='_'||c=='-';}),"TRIAL_CHARS");
    (void)hex(out.nonce,16);(void)hex(out.ticket,32);(void)hex(out.fcl,32);
    identities(field(p,"identities",json_type_object));
    auto* executor=field(p,"executor",json_type_object);
    require(flag(executor,"owner") && !flag(executor,"stop") && !integral(executor,"queue") &&
            !integral(executor,"entries") && !integral(executor,"returns"),"PREPARED_EXECUTOR");
    return out;
}
void consume_native_edge(const Bytes& claims,const Bytes& sig,const Prepared& p,Times& t){
    using namespace release06h;
    require(native_budget==1,"COMPILED_ZERO");
    FD config(open(provisioned,dflags));struct stat st{};
    require(fs::canonical(provisioned)==fs::path(provisioned) && fstat(config.v,&st)==0 && st.st_uid==0 && !(st.st_mode&0022),"AUTHORITY_DIRECTORY_OWNER");
    const auto issuer=prod_key(config.v,"production-authority");const auto observer=prod_key(config.v,"production-witness");
    require(issuer!=observer && strip_lf(fd_read(config.v,"approved-trial-id",true))==p.trial,"INDEPENDENT_KEYS_OR_TRIAL");
    verify_sig(issuer,claims,sig);
    const auto wire="{\"claims\":"+claims+",\"signature_hex\":\""+sig+"\"}";
    require(digest(wire)==p.ticket,"TICKET_DIGEST");
    auto c=decode(claims);auto* v=c.get();
    require(json_object_object_length(v)==10 && str(v,"domain")==issuer_domain && str(v,"trial_id")==p.trial &&
            str(v,"nonce")==p.nonce && integral(v,"step_count")==1 && integral(v,"reference_index")==0 &&
            json_object_get_double(field(v,"step_size",json_type_double))==0.002,"TICKET_SCOPE");
    auto utc=nanoseconds(CLOCK_REALTIME);
    require(integral(v,"issued_at_ns")>0 && integral(v,"issued_at_ns")<=utc && utc<p.expires_ns &&
            p.expires_ns==integral(v,"expires_at_ns"),"TICKET_WINDOW");
    identities(field(v,"identities",json_type_object));
    const auto bundle=str(v,"bundle_hash");(void)hex(bundle,32);verify_bundle(bundle);
    t.ticket_verified_ns=nanoseconds(CLOCK_MONOTONIC);
    require(t.ticket_verified_ns<p.deadline_ns,"LATE_VERIFICATION");
    FD root(open(ledger,dflags));
    require(fs::canonical(ledger)==fs::path(ledger) && fstat(root.v,&st)==0 && st.st_uid==geteuid() && !(st.st_mode&0077),"LEDGER_OWNER");
    FD by_trial(openat(root.v,"by_trial",dflags));FD trial(openat(by_trial.v,p.trial.c_str(),dflags));
    auto attempt=decode(fd_read(root.v,"EDGE_ATTEMPTED.json"));
    require(str(attempt.get(),"trial_id")==p.trial && str(attempt.get(),"mode")=="NATIVE" && !flag(attempt.get(),"automatic_retry"),"EDGE_ATTEMPT");
    FD by_nonce(openat(root.v,"by_nonce",dflags));auto nonce=decode(fd_read(by_nonce.v,p.nonce.c_str()));
    require(str(nonce.get(),"trial_id")==p.trial && str(nonce.get(),"ticket_sha256")==p.ticket,"NONCE_RECEIPT");
    auto spent=decode(fd_read(trial.v,"CONSUMED.json"));auto* r=spent.get();
    const auto boot=strip_lf(file_bytes("/proc/sys/kernel/random/boot_id"));
    require(str(r,"trial_id")==p.trial && str(r,"ticket_sha256")==p.ticket && str(r,"receipt_nonce")==p.nonce &&
            str(r,"pre_state_sha256")==p.state && str(r,"mode")=="NATIVE" && str(r,"bundle_hash")==bundle &&
            integral(r,"pid")==getpid() && integral(r,"process_start_ticks")==start_ticks() && str(r,"boot_id")==boot &&
            str(r,"ledger_abspath")==ledger && integral(r,"step_count")==1 && integral(r,"reference_index")==0 &&
            json_object_get_double(field(r,"step_size",json_type_double))==0.002 && flag(r,"spent"),"CONSUMED_BINDING");
    identities(field(r,"identities",json_type_object));witness(trial.v,observer,p,bundle,boot);
    FD mark(openat(root.v,"NATIVE_EDGE_RESERVED",O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0400));
    const auto marker=p.ticket+"\n"+p.sha+"\n"+p.state+"\n"+p.fcl+"\n"+std::to_string(getpid())+"\n";
    require(write(mark.v,marker.data(),marker.size())==ssize_t(marker.size()) && fsync(mark.v)==0 && fsync(root.v)==0,"NATIVE_RESERVATION_FSYNC");
    t.budget_reserved_ns=nanoseconds(CLOCK_MONOTONIC);
}
