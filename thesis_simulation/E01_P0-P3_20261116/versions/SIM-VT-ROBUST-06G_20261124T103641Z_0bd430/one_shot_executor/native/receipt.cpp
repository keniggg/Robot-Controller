#include "receipt.hpp"
#include "release.hpp"
#include "generated_pins.hpp"
#include <json-c/json.h>
#include <openssl/evp.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <chrono>
#include <sstream>
#include <cctype>
#include <dlfcn.h>
namespace {
struct FD{
    int v;
    explicit FD(int n):v(n){require(n>=0,"LEDGER_OPEN");}
    ~FD(){close(v);}
    FD(const FD&)=delete;
};
using JSON=std::unique_ptr<json_object,decltype(&json_object_put)>;
JSON decode(const Bytes& b) {
    auto p=json_tokener_parse(b.c_str());require(p && json_object_is_type(p,json_type_object),"JSON_OBJECT");return {p,json_object_put};
}
json_object* field(json_object* obj,const char* k,json_type t){
    json_object* result=nullptr;
    require(json_object_object_get_ex(obj,k,&result)&&json_object_is_type(result,t),"RECEIPT_FIELD");return result;
}
auto str(json_object* o,const char* k){return std::string(json_object_get_string(field(o,k,json_type_string)));}
auto integer(json_object* o,const char* k){return json_object_get_int64(field(o,k,json_type_int));}
Bytes fd_read(int d,const char* n) {
    FD fd(openat(d,n,O_RDONLY|O_CLOEXEC|O_NOFOLLOW));struct stat st{};
    require(fstat(fd.v,&st)==0&&S_ISREG(st.st_mode)&&st.st_size>0&&st.st_size<65536,"LEDGER_RECORD_SIZE");
    Bytes b(st.st_size,'\0');size_t at=0;
    while(at<b.size()){ssize_t k=read(fd.v,&b[at],b.size()-at);require(k>0,"LEDGER_READ");at+=size_t(k);}
    return b;
}
constexpr int dflags=O_DIRECTORY|O_NOFOLLOW|O_RDONLY|O_CLOEXEC;
Bytes hex(const Bytes& s,size_t count) {
    require(s.size()==2*count,"KEY_OR_SIGNATURE_LENGTH");Bytes out;
    for(size_t i=0;i<s.size();i+=2){
        auto val=[](char c)->int{if(c>='0'&&c<='9')return c-'0';if(c>='a'&&c<='f')return 10+c-'a';throw std::runtime_error("NONCANONICAL_HEX");};
        out+=static_cast<char>((val(s[i])<<4)|val(s[i+1]));
    }return out;
}
void ed25519(const Bytes& claims,const Bytes& sig) {
    auto key=hex(release06g::approval_key_hex,32);
    std::unique_ptr<EVP_PKEY,decltype(&EVP_PKEY_free)> pk(EVP_PKEY_new_raw_public_key(EVP_PKEY_ED25519,nullptr,
        reinterpret_cast<const unsigned char*>(key.data()),key.size()),EVP_PKEY_free);
    std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),EVP_MD_CTX_free);
    require(pk&&ctx&&EVP_DigestVerifyInit(ctx.get(),nullptr,nullptr,nullptr,pk.get())==1,"SIGNATURE_INIT");
    auto b=hex(sig,64);
    require(EVP_DigestVerify(ctx.get(),reinterpret_cast<const unsigned char*>(b.data()),b.size(),
        reinterpret_cast<const unsigned char*>(claims.data()),claims.size())==1,"SIGNATURE_INVALID");
}
void verify_bundle(const std::string& signed_hash){
    const auto bytes=file_bytes(release06g::bundle_manifest);
    require(digest(bytes)==signed_hash,"SIGNED_RELEASE_MANIFEST");
    auto manifest=decode(bytes);
    for(const char* required : {"one_shot_executor/transaction.py","one_shot_executor/release.py","authorization/ticket.py",
        "crash_protection/ledger.py","post_step_audit/check.py","source_inputs/freeze.json","source_inputs/initial.bin",
        "one_shot_executor/native/backend.py","one_shot_executor/native/native_zero.so","one_shot_executor/native/build_receipt.json"})
        field(manifest.get(),required,json_type_string);
    const auto root=std::filesystem::canonical(pins::bundle_root);
    Dl_info symbol{};require(dladdr(reinterpret_cast<void*>(&verify_bundle),&symbol)&&symbol.dli_fname,"LOADED_BACKEND_ID");
    const auto loaded=std::filesystem::canonical(symbol.dli_fname);bool own=false;
    json_object_object_foreach(manifest.get(),name,item){
        const std::filesystem::path rel(name);
        require(!rel.empty()&&!rel.is_absolute()&&rel.lexically_normal()==rel&&*rel.begin()!="..","UNSAFE_BUNDLE_PATH");
        auto absolute=std::filesystem::canonical(root/rel);
        require(absolute==root/rel&&json_object_is_type(item,json_type_string),"REDIRECTED_BUNDLE_FILE");
        pinned(absolute,json_object_get_string(item));
        own|=(absolute==loaded);
    }
    require(own,"BUNDLE_MISSING_ACTUAL_LIBRARY");
}
long long start_ticks() {
    auto b=file_bytes("/proc/self/stat");auto p=b.rfind(')');require(p!=Bytes::npos,"PROC_STAT");
    std::istringstream s(b.substr(p+1));std::string w;
    for(int number=3;number<=22;++number)require(bool(s>>w),"PROC_STAT_INCOMPLETE");
    return std::stoll(w);
}
}
void consume_native_edge(const Bytes& claims,const Bytes& sig,const Bytes& wire,const std::string& pre){
    using namespace release06g;
    require(native_budget==1 && std::strlen(trial_id)>0,"NATIVE_RELEASE_NOT_SIGNED");
    ed25519(claims,sig);
    require(wire=="{\"claims\":"+claims+",\"signature_hex\":\""+sig+"\"}","CANONICAL_TICKET");
    auto c=decode(claims);auto* cj=c.get();
    require(str(cj,"trial_id")==trial_id&&str(cj,"domain")=="SIM-VT-ROBUST-06G/NATIVE/v1","TICKET_DOMAIN_OR_TRIAL");
    require(integer(cj,"step_count")==1 && integer(cj,"reference_index")==0 &&
            json_object_get_double(field(cj,"step_size",json_type_double))==0.002,"TICKET_SCOPE");
    auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    require(integer(cj,"issued_at_ns")<=now&&now<integer(cj,"expires_at_ns"),"TICKET_TIME");
    verify_bundle(str(cj,"bundle_hash"));
    const auto nonce=str(cj,"nonce");(void)hex(nonce,16);
    require(str(field(cj,"identities",json_type_object),"initial_state_hash")==pre,"SIGNED_STATE");
    FD root(open(ledger,dflags));FD by_trial(openat(root.v,"by_trial",dflags));FD trial(openat(by_trial.v,trial_id,dflags));
    auto attempt=decode(fd_read(root.v,"EDGE_ATTEMPTED.json"));
    require(str(attempt.get(),"trial_id")==trial_id && str(attempt.get(),"mode")=="NATIVE" &&
        !json_object_get_boolean(field(attempt.get(),"automatic_retry",json_type_boolean)),"GLOBAL_EDGE_NOT_RESERVED");
    FD by_nonce(openat(root.v,"by_nonce",dflags));auto cw=decode(fd_read(by_nonce.v,nonce.c_str()));
    const auto wire_hash=digest(wire);require(str(cw.get(),"trial_id")==trial_id&&str(cw.get(),"ticket_sha256")==wire_hash,"NONCE_NOT_CONSUMED");
    auto spent=decode(fd_read(trial.v,"CONSUMED.json"));auto* r=spent.get();
    auto boot=file_bytes("/proc/sys/kernel/random/boot_id");if(!boot.empty()&&boot.back()=='\n')boot.pop_back();
    require(str(r,"trial_id")==trial_id && integer(r,"step_count")==1 && integer(r,"reference_index")==0 &&
        json_object_get_double(field(r,"step_size",json_type_double))==0.002 && str(r,"ledger_abspath")==ledger && str(r,"ticket_sha256")==wire_hash && str(r,"receipt_nonce")==nonce &&
        str(r,"pre_state_sha256")==pre && str(r,"mode")=="NATIVE" && str(r,"bundle_hash")==str(cj,"bundle_hash") &&
        integer(r,"pid")==getpid() && integer(r,"process_start_ticks")==start_ticks() && str(r,"boot_id")==boot &&
        json_object_get_boolean(field(r,"spent",json_type_boolean)),"UNBOUND_DURABLE_RECEIPT");
    auto* si=field(cj,"identities",json_type_object);auto* ri=field(r,"identities",json_type_object);
    for(const auto& item:pins::identities)require(str(si,item.name)==item.sha && str(ri,item.name)==item.sha,"IDENTITY");
    FD mark(openat(root.v,"NATIVE_EDGE_RESERVED",O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0400));
    const auto marker=wire_hash+"\n"+pre+"\n"+std::to_string(getpid())+"\n";
    require(write(mark.v,marker.data(),marker.size())==static_cast<ssize_t>(marker.size()) &&
            fsync(mark.v)==0 && fsync(root.v)==0,"PERMANENT_NATIVE_RESERVATION_FAILED");
}
