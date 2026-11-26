#include "receipt.hpp"
#include "release.hpp"
#include <algorithm>
#include <cerrno>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>
#include <limits>
int64_t nanoseconds(clockid_t id){
    timespec now{};
    require(clock_gettime(id,&now)==0,"CLOCK_READ");
    return int64_t(now.tv_sec)*1000000000+now.tv_nsec;
}
void final_peer(int fd,pid_t parent){
    ucred peer{};
    socklen_t n=sizeof(peer);int type{};
    require(fd>=0 && getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&peer,&n)==0 &&
            n==sizeof(peer) && peer.pid==parent && peer.uid==getuid() && parent==getppid(),"PARENT_PEER_ID");
    n=sizeof(type);
    require(getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&n)==0 && type==SOCK_SEQPACKET,"PARENT_CHANNEL_TYPE");
    pollfd p{fd,short(POLLIN|POLLRDHUP),0};
    require(poll(&p,1,0)>=0 && !(p.revents&(POLLHUP|POLLRDHUP|POLLNVAL|POLLERR)),"PARENT_DISCONNECTED");
}
void final_ack(const Prepared& p,int fd,pid_t parent,Times& t){
    final_peer(fd,parent);
    const auto now=nanoseconds(CLOCK_MONOTONIC);
    require(now>=p.prepared_ns && now<p.deadline_ns && nanoseconds(CLOCK_REALTIME)<p.expires_ns,"EXPIRED_BEFORE_PARENT_FINAL");
    const auto suffix=p.sha+" "+p.ticket+" "+std::to_string(getpid())+" "+std::to_string(parent);
    const auto request="FINAL1 "+suffix;
    require(send(fd,request.data(),request.size(),MSG_NOSIGNAL|MSG_DONTWAIT)==ssize_t(request.size()),"FINAL_SEND");
    pollfd event{fd,short(POLLIN|POLLRDHUP),0};
    auto ns=p.deadline_ns-nanoseconds(CLOCK_MONOTONIC);
    require(ns>0,"ACK_DEADLINE");
    timespec remain{ns/1000000000,ns%1000000000};
    require(ppoll(&event,1,&remain,nullptr)==1 && (event.revents&POLLIN) &&
            !(event.revents&(POLLNVAL|POLLHUP|POLLRDHUP|POLLERR)),"NO_FINAL_ACK");
    char wire[512];
    auto n=recv(fd,wire,sizeof wire,MSG_TRUNC|MSG_DONTWAIT);
    require(n>0 && n<ssize_t(sizeof wire),"GRANT_LENGTH");
    std::string raw(wire,size_t(n));
    const auto prefix="GRANT1 "+suffix+" ";
    require(raw.compare(0,prefix.size(),prefix)==0,"GRANT_BINDINGS");
    std::istringstream words(raw.substr(prefix.size()));
    int64_t ack=0,deadline=0,expiry=0;
    require(bool(words>>ack>>deadline>>expiry) &&
            raw==prefix+std::to_string(ack)+" "+std::to_string(deadline)+" "+std::to_string(expiry),"GRANT_FIELDS");
    const auto received=nanoseconds(CLOCK_MONOTONIC);
    require(ack>=p.prepared_ns && ack<=received && received<deadline && deadline==p.deadline_ns &&
            expiry==p.expires_ns && nanoseconds(CLOCK_REALTIME)<expiry,"GRANT_DEADLINE_OR_EXPIRY");
    t.parent_ack_ns=ack;
}
