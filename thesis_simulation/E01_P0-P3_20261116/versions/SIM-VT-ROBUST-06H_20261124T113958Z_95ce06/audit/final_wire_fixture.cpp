// Exercise the production wire parser in isolation. This binary has no simulation dependency.
#include "receipt.hpp"
#include <cstddef>
#include <cstring>
#include <iostream>
#include <sys/socket.h>
#include <sys/un.h>
int main(int argc,char** argv) {
    try {
        require(argc==2,"ADDRESS_ARGUMENT");
        const auto len=std::strlen(argv[1]);
        sockaddr_un addr{};
        require(len+1<=sizeof addr.sun_path,"ADDRESS_LENGTH");
        addr.sun_family=AF_UNIX;
        std::memcpy(addr.sun_path+1,argv[1],len);
        const int sock=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0);
        require(sock>=0 && connect(sock,reinterpret_cast<sockaddr*>(&addr),
            offsetof(sockaddr_un,sun_path)+len+1)==0,"CONNECT");
        Prepared p;Times times;
        require(bool(std::cin>>p.prepared_ns>>p.deadline_ns>>p.expires_ns>>p.sha>>p.ticket),"FIXTURE_INPUT");
        final_ack(p,sock,getppid(),times);
        std::cout<<"ACK "<<times.parent_ack_ns<<std::endl;
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<std::endl;
        return 4;
    }
}
