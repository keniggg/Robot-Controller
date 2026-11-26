#pragma once
#include "common.hpp"
#include <sys/utsname.h>
#include <sched.h>
#include <sstream>
#include <map>
#include <algorithm>
inline void verify_cpu(){
    utsname sys{};require(uname(&sys)==0 && std::string(sys.machine)=="x86_64","CPU_ARCH");
    cpu_set_t affinity;CPU_ZERO(&affinity);
    require(sched_getaffinity(0,sizeof affinity,&affinity)==0,"CPU_AFFINITY");
    std::ifstream src("/proc/cpuinfo");require(bool(src),"CPU_INFO");
    std::map<Bytes,Bytes> fields;int matched=0;
    auto trim=[](Bytes x){
        const auto a=x.find_first_not_of(" \t\r\n"),b=x.find_last_not_of(" \t\r\n");
        return a==Bytes::npos?Bytes{}:x.substr(a,b-a+1);
    };
    auto verify=[&]{
        if(fields.empty())return;
        int id=std::stoi(fields.at("processor"));
        if(id>=0 && id<CPU_SETSIZE && CPU_ISSET(id,&affinity)){
            require(fields.at("vendor_id")=="GenuineIntel" && fields.at("cpu family")=="6" &&
               fields.at("model")=="191" && fields.at("stepping")=="2" &&
               fields.at("model name")=="13th Gen Intel(R) Core(TM) i7-13700HX","CPU_IDENTITY");
            std::istringstream words(fields.at("flags"));std::vector<Bytes> flags;
            for(Bytes flag;words>>flag;)flags.push_back(flag);
            std::sort(flags.begin(),flags.end());Bytes joined;
            for(const auto& flag:flags){if(!joined.empty())joined+=' ';joined+=flag;}
            require(digest(joined)=="c87e98a63c47f0364c93e1be871b7f2e4a08a1cacf5830738ad863a30cfdb3a8","CPU_FLAGS");
            ++matched;
        }
        fields.clear();
    };
    for(Bytes line;std::getline(src,line);){
        if(line.empty()){verify();continue;}
        auto sep=line.find(':');if(sep!=Bytes::npos)fields[trim(line.substr(0,sep))]=trim(line.substr(sep+1));
    }
    verify();require(matched>0 && matched==CPU_COUNT(&affinity),"CPU_SET_INCOMPLETE");
}
