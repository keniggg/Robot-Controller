#pragma once
#include "common.hpp"
// Revalidates exact approved signed claims and the already durable transaction.
// Creates a second, independent non-replay marker before the sole future edge.
void consume_native_edge(const Bytes& claims,const Bytes& signature_hex,const Bytes& canonical_ticket,
                         const std::string& pre_state_hash);
