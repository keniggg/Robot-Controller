#pragma once
#include "common.hpp"
#include <time.h>
struct Prepared {
    int64_t prepared_ns{},deadline_ns{},expires_ns{};
    std::string sha,trial,nonce,ticket,state,fcl;
};
struct Times {
    int64_t prepared_ns{}, parent_ack_ns{}, ticket_verified_ns{}, budget_reserved_ns{},
            final_gate_ns{}, step_enter_ns{}, step_return_ns{}, stop_latched_ns{}, final_utc_ns{};
};
int64_t nanoseconds(clockid_t id);
Prepared parse_prepared(const Bytes& bytes,pid_t parent);
void final_ack(const Prepared& p,int channel,pid_t parent,Times& t);
void final_peer(int channel,pid_t parent);
void consume_native_edge(const Bytes& claims,const Bytes& sig,const Prepared& prep,Times& t);
