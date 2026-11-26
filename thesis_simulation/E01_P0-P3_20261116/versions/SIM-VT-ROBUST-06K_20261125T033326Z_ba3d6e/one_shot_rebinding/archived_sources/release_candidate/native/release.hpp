#pragma once
#ifndef ROBUST06H_BUDGET
#error ROBUST06H_BUDGET_must_be_explicit
#endif
namespace release06h {
inline constexpr unsigned native_budget=ROBUST06H_BUDGET;
static_assert(native_budget==0 || native_budget==1);
inline constexpr char provisioned[]="/etc/robot-controller/sim-vt-robust-06h";
inline constexpr char ledger[]="/var/lib/robot-controller/sim-vt-robust-06h/ledger";
inline constexpr char issuer_domain[]="SIM-VT-ROBUST-06H/PRODUCTION_AUTHORIZATION/v1";
inline constexpr char witness_domain[]="SIM-VT-ROBUST-06H/PRODUCTION_WITNESS_RESERVATION/v1";
inline constexpr char freeze_sha[]="5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833";
inline constexpr long long handshake_ns=350000000;
}
